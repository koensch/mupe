#include "nmea2000.h"
#include "app_state.h"
#include "logger.h"
#include "bgnetio.h"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
//#include <net/if.h>
#include <linux/if.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <limits.h>

#define DEBUG

/* notes on NMEA 2000 interfaces
    if you use a CANable interface (like i do), you will observe the phenomenon that when your CANable experiense a short power-down (<5sec, like
    what happens with a reboot!) that your device goes into the DFU mode ("bootloader mode"), just the red 'power' LED on.
    For normal operations you what to have your device in the "normal mode" (LED red 'power' ON and blue 'state' flashing).
    If you have some other CAN interface, this might be irrelevant for you (or might have other phenomenons)

    You could solve this:
    1 - power-off the USB device at shutdown time (custom script in .etc/rc6.d) and after bootup (with a delay of 10sec)  run a startup script to
        power it back-on.
        You can use the utility 'uhubctl', it's great. But your USB controller (in your computer) must support the feature to enable/disable power of
        individual ports. My computer does not have that (or my older VMWare hypervisor does not support it)
        Running uhubctl returns: "No compatible devices detected!"
    2 - Some USB contrtollers have the capability to powerdown the whole hub (all USB devices). Be careful you your computer boots from a USB boot drive.
        You don't want to lock yourself out.
    3 - On the CANable USB device, "disable the pin BOOT0" via the flash utility.
    4 - Manually #1:
        - CAN adapter is running fine (RED/power on, BLUE/state blinking), candump command returns data
        - reboot computer (sudo shutdown now -r), after reboot CANable adapter shows all 3 LED on (RED, BLUE, GREEN). command 'ip link ls' shows can adapter
          absent.
        - unplug the USB adapter from the computer (all LED are off)
        - wait at least 5 seconds
        - plugin USB adapter, RED/power ON, GREEN/work on (BLUE/state is off)
        - observe that canbus does not appear in "sudo ip link ls"
        - reinitialise can adapter with commands:
            - ip link set down can0
            - ip link set can0 type can bitrate 250000
            - ip link set up can0
        - CAN adapter is running fine (RED/power on, BLUE/state blinking), candump command returns data
    5 - Manually #2:
        - CAN adapter is running fine (RED/power on, BLUE/state blinking), candump command returns data
        - in VMWare remove USB device from virtual machine
        - all LED on, RED/power, BLUE/state, GREEN/work
        - reboot computer (sudo shutdown now -r)
        - in VMWare, add USB device to virtual machine
        - all LED on, RED/power, BLUE/state, GREEN/work
        - observe that canbus appears in "sudo ip link ls", but is "down"
        - reinitialise can adapter with commands:
            - ip link set down can0
            - ip link set can0 type can bitrate 250000
            - ip link set up can0
        - CAN adapter is running fine (RED/power on, BLUE/state blinking), candump command returns data
    
    If you are running on a Raspberry Pi with some HAT providing you with a 'real' CANbus, like the OpenMarine 'MacArthur HAT' you'll save yourself a lot
    of troubles.
*/
/* Helpers for N2K “not available” values */
static int16_t n2k_i16(uint8_t lo, uint8_t hi) {
    return (int16_t)(lo | (hi << 8));
}
static uint16_t n2k_u16(uint8_t lo, uint8_t hi) {
    return (uint16_t)(lo | (hi << 8));
}
static uint32_t n2k_u32(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
    return (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
}
static uint64_t n2k_u64(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3, uint8_t b4, uint8_t b5, uint8_t b6, uint8_t b7) {
    return (uint64_t)b0 | ((uint64_t)b1 << 8) | ((uint64_t)b2 << 16) | ((uint64_t)b3 << 24) | ((uint64_t)b4 << 32) | ((uint64_t)b5 << 40) | ((uint64_t)b6 << 48) | ((uint64_t)b7 << 56);
}

// her we put some routines to create a circular buffer

// note: we do not use struc (define at compile time) because we want the CB o be able to handle
// any struct we might encounter. We manually handle the definitions by byte size. Realize that
// the compiler does it's own alignment and migh insert some bytes extra. Be consistent!

// The CBR->data buffer might contain any data structure you might come up with, as long as the
// byte size was specified correctly.
typedef struct {
    size_t  size;           // number of bytes used in data
    time_t  timestamp;      // timestamp of data written
    uint8_t *data;          // stored data (variable length)
} CBR;
// The CB struct contains everything we need to manage the queue
typedef struct {
    size_t sizeofmem;      // number of bytes in mem allocated
    size_t sizeofrec;      // number of bytes in record
    size_t offsetrec;      // offset of records
    size_t defcount;       // number of records in CB (max 255 records)
    size_t defsize;        // record size  (max 255 bytes per record)
    size_t head;           // index to head of CB (0-255)
    size_t tail;           // index to tail of CB (0-255)
    size_t count;          // number of records stored (0-255)
    uint8_t *cbr;          // structure holding record data (variable length)
} CB;
// dump CB (for diagnostic purposes)
char *CB_dump(char *asciibuffer, size_t a, CB *cb, int bType) {
    CBR *pCBR;
    char szWork[2048], szData[128];
    size_t k;

    snprintf(szWork, sizeof(szWork), "**** CB start\n");
    strcpy(asciibuffer, szWork);

    snprintf(szWork, sizeof(szWork), "CB: %p, CB Header: %lu bytes, CBR: %p\n", (void *)cb, cb->offsetrec, (void *)((unsigned long int)(cb) + cb->offsetrec));
    strcat(asciibuffer, szWork);
    snprintf(szWork, sizeof(szWork), "Bytes in CB: %lu, Bytes in CBR: %lu, Max records: %lu, Max data in each record: %lu\n", cb->sizeofmem, cb->sizeofrec, cb->defcount, cb->defsize);
    strcat(asciibuffer, szWork);
    snprintf(szWork, sizeof(szWork), "Number of records: %lu (Head Index: %lu, Tail Index: %lu)\n", cb->count, cb->head, cb->tail);
    strcat(asciibuffer, szWork);

    // print records optionally
    if (bType > 0) {
        snprintf(szWork, sizeof(szWork), "Index   Bytes    Timestamp    Data\n");
        strcat(asciibuffer, szWork);
        for (k=0; k<cb->defcount; k++) {
            pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (k * cb->sizeofrec));
            byte2ascii(szData, sizeof(szData), (unsigned char *)&pCBR->data, pCBR->size, BYTE2ASCII_SPACED);
            snprintf(szWork, sizeof(szWork), "%lu    %lu    %lu    %s\n", k, pCBR->size, pCBR->timestamp, szData);
            strcat(asciibuffer, szWork);
        }
    }
    snprintf(szWork, sizeof(szWork), "**** CB end\n");

    if (strlen(asciibuffer) < a) {
        // must be ok
    } else {
        // sorry, i screwed up
        snprintf(asciibuffer, sizeof(szWork), "Written more text than fit into the asciibuffer, increase size to atleast %lu bytes", strlen(asciibuffer));
    }
    return(asciibuffer);
}
// allocate memory for the CB
CB *CB_alloc(size_t rz, size_t rc) {
    CB *cb;

    // calculate the sizes we need to allocate memory for
    size_t cbh = 8 * sizeof(size_t);                                        // CB header size
    size_t rec = sizeof(size_t) + sizeof(time_t) + (rz * sizeof(uint8_t));  // CBR size
    size_t mem = cbh + (rc * rec);                                          // total size

    cb = malloc(mem);                                                       // allocate memory
    cb->sizeofmem = mem;                                                    // number of bytes in whole CB
    cb->sizeofrec = rec;                                                    // number of bytes in each record (header + payload)
    cb->offsetrec = cbh;                                                    // offset where the records start                             
    cb->defsize = rz;                                                       // maximum number of data bytes in each record (payload)
    cb->defcount = rc;                                                      // maximum number of records in CB
    return(cb);
}
// release the CB memory
void CB_free(CB *cb) {
    free(cb);
}
// initialize the CB
// we do not use predefined structures, because we want to be able to use this CB for any datatype or structure,
// so we work everything out from bytes.
void CB_init(CB *cb) {
    CBR *pCBR;
    size_t k;
    // do not erase the 5 size definitions in the header!
    cb->head = 0;
    cb->tail = 0;
    cb->count = 0;
    memset(&cb->cbr, 0, (cb->defcount * cb->sizeofrec)); // clear record structure (any string data gets nulled)
    for (k=0; k<cb->defcount; k++) {
        pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (k * cb->sizeofrec));
        pCBR->size = 0;
        pCBR->timestamp = 0;
    }
}
// store a single record in the CB
#define BGNET_CB_QUEUE       0
size_t CB_push(CB *cb, uint8_t *rec, size_t s, size_t Type, time_t t) {
    CBR *pCBR;
    size_t r;
    switch (Type) {
        case BGNET_CB_QUEUE:
            if (cb->count == cb->defcount) {
                r = 0; // CB full, no data bytes stored
            } else {
                cb->head = (cb->head + 1) % cb->defcount;    // increment head index (prior write)
                r = BGNET_MIN(cb->defsize, s);               // only store what fits
                pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (cb->head * cb->sizeofrec));
                pCBR->size = r;
                pCBR->timestamp = t;
                memcpy(&pCBR->data, rec, r);                // store data into CB record
                cb->count++;                                // increment use count
            }
            break;
        default: // specific write, do not update counters or indexes
            if ((Type > 0) & (Type <= cb->count)) {
                r = BGNET_MIN(cb->defsize, s);               // only store what fits
                pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (cb->head * cb->sizeofrec));
                pCBR->size = r;
                pCBR->timestamp = t;
                memcpy(&pCBR->data, rec, r);                // store data into CB record
            } else {
                r = 0; // not withing record range
            }
    }
    return(r); // bytes pushed - It is the user's reponsibility to check if all the bytes were actually stored
}
// retrieve the oldest record from CB (skip empty/deleted records with size 0)
size_t CB_pop(uint8_t *rec, size_t s, CB *cb, size_t Type) {
    CBR *pCBR;
    size_t i, r, p;
    switch (Type) {
        case BGNET_CB_QUEUE:
            if (cb->count == 0) {
                r = 0; // CB empty, no bytes retrieved
            } else {
                while (cb->count != 0) {                            // skip empty records
                    i = cb->tail * cb->sizeofrec;                   // index in data
                    pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (i * cb->sizeofrec));
                    p = pCBR->size;                                 // bytes pushed into this record
                    if (p == 0) {
                        // skip this record (it was cleared after expiration)
                        r = 0;
                        cb->count--;                                // decrement use count
                        cb->tail = (cb->tail + 1) % cb->defcount;   // increment tail index (after read)
                    } else {
                        // this one holds data; pop it
                        r = BGNET_MIN(p, s);                        // only retrieve what fits and what was pushed
                        pCBR->size = 0;                             // clear 'bytes stored' (mark as empty)
                        memcpy(rec, pCBR->data, r);                 // copy data from CB record into user's buffer
                        cb->count--;                                // decrement use count
                        cb->tail = (cb->tail + 1) % cb->defcount;   // increment tail index (after read)
                        break;                                      // exit the skipping of empty records
                    }
                }
            }
            break;
        default: // specific read, do not update counters or indexes
            if ((Type > 0) & (Type <= cb->count)) {
                // realise this could still be an empty record
                pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (Type * cb->sizeofrec));
                p = pCBR->size;                             // bytes pushed into this record
                r = BGNET_MIN(p, s);                        // only retrieve what fits and what was pushed
                pCBR->size = 0;                             // clear 'bytes stored' (mark as empty)
                memcpy(rec, pCBR->data, r);                 // copy data from CB record into user's buffer
            } else {
                r = 0; // not withing record range
            }
            break;
    }
    return(r); // bytes popped - It is the user's responsibility to check if the received bytes is correct
}
// check is the data pushed or popped is complete (data not truncated)
size_t CB_check(CB *cb, size_t s) {
    size_t r = 0;
    // i realize that the 'edge' case is lost where the data stored is exactly the same size of what we
    // allow. But because we also truncate the size to the maximum, i can not distingish between a 'just ok'
    // maximum or a 'truncated' maximum. I take this edge case for granted.
    // If you don't like that, make your maximum size just 1 byte bigger than you originally came up with.
    if (s < cb->defsize) {
        r = s;
    }
    return(r);
}
// erase 'stale' records - realise that CB is used in different threads you migh screw things up.
size_t CB_stale(CB *cb, time_t t) {
    CBR *pCBR;
    size_t k, n;
    n = 0;  // number of records cleared
    //  we scan all records for expiration, might not be in the same sequence records were pushed
    for (k=0; k<cb->defcount; k++) {
        pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (k * cb->sizeofrec));
        if (pCBR->size == 0) {
            // empty record, skip it
        } else {
            if (pCBR->timestamp > t) {
                // record not expired, skip it 
            } else {
                // record expired, erase it
                pCBR->size = 0;
                n++;
            }
        }
    }
    return(n);
}

char *n2k_candump(char *asciibuffer, size_t a, const struct can_frame *f, size_t n) {
    return(byte2ascii(asciibuffer, a, (unsigned char *)f, n, BYTE2ASCII_SPACED));
}

/* NMEA2000 frames are send of the CAN bus. Some are short and fit in a single CAN frame. That is easy.
 * Other frames are big and are send in multiple packets, not nessecerily in the right order, also other frames might be received
 * in between. This is nore complex.
 * Other frames are not supported by us and are ignored.
 * Single frame NMEA2000 messages are not flagged as such. we need to check the PGN to see if they are 'short/single' or
 * 'non-short/muliple'.
 * For the time being we forget about the non-short/multiple messages and only support the short ones.
 */
#define N2K_PACKETTYPE_UNDEFINED            0
#define N2K_PACKETTYPE_CAN_MULTIFRAME       1
#define N2K_PACKETTYPE_CAN_SINGLEFRAME      2
static uint32_t n2k_fastpackettype(uint32_t pgn) {
    switch (pgn) {
        case 129029:
        case 129284:
            return(N2K_PACKETTYPE_CAN_MULTIFRAME);
            break;
        case 126992:
        case 126993:
        case 127245:
        case 127250:
        case 128259:
        case 128267:
        case 129025:
        case 129026:
        case 129283:
        case 130306:
        case 130316:
            return(N2K_PACKETTYPE_CAN_SINGLEFRAME);
            break;
        default:
            return(N2K_PACKETTYPE_UNDEFINED);
            break;
    }
}

//============================== PGN handling

/* 126992 - System Time UTC
 * byte 0       uint8   Sequence ID     to sync with other fast data (0xFF= not used)
 * byte 1       uint8   Reserved        usually 0xFF
 * byte 2-3     uint16  Date            days since 1970-01-01, 0xFFFF= unavailable
 * byte 4-7     uint32  Time            seconds past midnight (0.0001)
 */
static void parse_pgn_126992(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t days    = ntohs(n2k_u16(f->data[3], f->data[2])); // days since 1970-01-01
    uint32_t seconds = ntohl(n2k_u32(f->data[7], f->data[6],f->data[5], f->data[4])); // seconds since midnight * 1000

    pthread_mutex_lock(&g_data_mutex);
    g_n2kdata.boat.datetime.value.tTime = (time_t)(days * 86400 + seconds * 1e-4);
    g_n2kdata.boat.datetime.source = BGN_SOURCE_NMEA;
    CounterUp(&g_n2kdata.boat.datetime.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
    pthread_mutex_unlock(&g_data_mutex);

#ifdef DEBUG
    struct tm *ptmInfo;
    char asciibuffer[BGNET_DATETIME_FMT_SIZE];
    ptmInfo = gmtime(&g_n2kdata.boat.datetime.value.tTime);
    strftime(asciibuffer, BGNET_DATETIME_FMT_SIZE, BGNET_DATETIME_FMT, ptmInfo);
    log_debug("N2K 126992: received time= %s [UTC]", asciibuffer);
#endif
}

/* 126993 - Heartbeat
 * byte 0-1     uint16  update rate     0.001s, default: 6000 (-60 sec), oxFFFF not available
 * byte 2       uint8   heartbeat seq   increments 1 every update (0-252), 0xFF= not available)
 * byte 3       uint8   bit 0-1         Class 1 CAN controller state (0=Error Active, 1=Error Passive, 2= bus off, 3= not available)
 *                      bit 2-3         Class 2 CAN controller state (0=Error Active, 1=Error Passive, 2= bus off, 3= not available)
 *                      bit 4-5         Equipment Status (0=Operational, 1=Fault, 2=Reserved, 3=not available)
 *                      bit 6-7         NMEA reserved, usually set to 0x03
 * byte 4-7     uint32  reserved        usually set to 0xFFFFFFFF 
 */
static void parse_pgn_126993(BGNET_CTRL *pCtrl)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    CounterUp(&g_n2kdata.sys.heartbeat, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
#ifdef DEBUG
    log_debug("N2K 126993: Heartbeat");
#endif
}

/* 127245 - Rudder Angle
 * Angle: -PI (-180) to +Pi (+180) degrees, range 0-30000, mechanical limits are usually restricted between +/-45
 * byte 0       uint8   instance        in case you have multiple rudders (0x00= Main/Single, 0xFC=Port, 0xFD=Starboard)
 * byte 1       uint8   bit 1-2         direction ordered (0x00=No Order, 0x01= Move to Port, 0x02= Move to Starboard
 *              uint8   bit 3-7         reserved, usually set to 0xFF
 * byte 2-3     int16   order position  angle order, 0.0001 rad/bit, 0x7FFF= unavailable
 * byte 4-5     int16   position        measured position, 0.0001 rad/bit, += starboard, -=port, 0x7FFF= unavailable
 * byte 6-7     uint8   reserved        usually set to 0xFFFF
 */
static void parse_pgn_127245(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    int16_t order_raw = (int16_t)ntohs(n2k_u16(f->data[3], f->data[2]));
    double order_rad  = order_raw * 1e-4;  /* devide by 1000 to get rads */

    int16_t rudder_raw = (int16_t)ntohs(n2k_u16(f->data[5], f->data[4]));
    double rudder_rad  = rudder_raw * 1e-4;  /* devide by 1000 to get rads */

    if (order_raw == 0x7FFF) {
        // no data do not update
    } else {
        switch(pCtrl->BGNET.ACP.RRU_Cmd.source) {
            case BGN_SOURCE_NONE:
            case BGN_SOURCE_ACP:
            case BGN_SOURCE_NMEA:
                pCtrl->BGNET.ACP.RRU_Cmd.value.nLong = BGNET_DTOIROUND0(BGNET_RAD2DEG(order_rad));
                pCtrl->BGNET.ACP.RRU_Cmd.source = BGN_SOURCE_NMEA;
                CounterUp(&pCtrl->BGNET.ACP.RRU_Cmd.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                break;
        }
    }

    if (rudder_raw == 0x7FFF) {
        // no data do not update
    } else {
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.boat.rudderpos.value.dValue = rudder_rad;
        g_n2kdata.boat.rudderpos.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.boat.rudderpos.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);

        switch(pCtrl->BGNET.ACP.RRU_Pos.source) {
            case BGN_SOURCE_NONE:
            case BGN_SOURCE_ACP:
            case BGN_SOURCE_NMEA:
                pCtrl->BGNET.ACP.RRU_Pos.value.nLong = BGNET_DTOIROUND0(BGNET_RAD2DEG(rudder_rad));
                pCtrl->BGNET.ACP.RRU_Pos.source = BGN_SOURCE_NMEA;
                CounterUp(&pCtrl->BGNET.ACP.RRU_Pos.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                break;
        }
    }
#ifdef DEBUG
    log_debug("N2K 127245: instance %d, Order/Dir= %x, Order/Pos= %d, Actual/Pos %d [deg]", f->data[0], (f->data[1] & 0x03), (int)BGNET_RAD2DEG(order_rad), (int)BGNET_RAD2DEG(rudder_rad));
#endif
}

/* 127250 - Compass
 * byte 0               Sequence ID (to sync with other fast data)
 * byte 1-2     uint16  Heading sensor   reading
 * byte 3-4     int16   Deviation       Vessel magnetic deviation, radians 0.0001
 * byte 5-6     int16   Variation       Local magnetic variation, radians 0.0001
 * byte 7       uint8   bits 0-1        Heading Sensor Reference (True, Magnetic or Dead Reckoning)
 *                      bits 2-7        Reserved (usually set to 0x1F)
 */
static void parse_pgn_127250(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    u_int16_t compass_raw = ntohs(n2k_i16(f->data[2], f->data[1])); // heading, magnetic, range 0-2PI rad, 0-359 Deg
    int16_t deviation_raw = (int16_t)ntohs(n2k_i16(f->data[4], f->data[3])); // deviation, range -PI-+PI, -180/+180 Deg
    int16_t variation_raw = (int16_t)ntohs(n2k_i16(f->data[6], f->data[5])); // deviation, range -PI-+PI, -180/+180 Deg

    double compass = 0.0;
    double deviation = 0.0;
    double variation = 0.0;

    if (compass_raw == 0xFFFF) {
        // no data do not update
    } else {
        compass = compass_raw * 1e-4;  /* devide by 1000 to get rads */
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.boat.compass.value.dValue = compass; // Magnetic (no compensation)
        g_n2kdata.boat.compass.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.boat.compass.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);

        // compass (corrected)
        switch(pCtrl->BGNET.ACP.CompassM.source) {
            case BGN_SOURCE_NONE:
            case BGN_SOURCE_ACP:
            case BGN_SOURCE_NMEA:
                pCtrl->BGNET.ACP.CompassM.value.nLong = BGNET_DTOIROUND0(BGNET_RAD2DEG(compass));
                pCtrl->BGNET.ACP.CompassM.source = BGN_SOURCE_NMEA;
                CounterUp(&pCtrl->BGNET.ACP.CompassM.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                break;
        }
        // compass (raw)
        switch(pCtrl->BGNET.ACP.CompassRaw.source) {
            case BGN_SOURCE_NONE:
            case BGN_SOURCE_ACP:
            case BGN_SOURCE_NMEA:
                pCtrl->BGNET.ACP.CompassRaw.value.nLong = (pCtrl->BGNET.ACP.CompassM.value.nLong * USHRT_MAX)/360;
                pCtrl->BGNET.ACP.CompassRaw.source = BGN_SOURCE_NMEA;
                CounterUp(&pCtrl->BGNET.ACP.CompassRaw.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                break;
        }

        if ((deviation_raw == 0x7FFF) | (variation_raw == 0x7FFF)) {
            // no data do not update
        } else {
            deviation = deviation_raw * 1e-4; /* devide by 1000 to get rads */
            variation = variation_raw * 1e-4; /* devide by 1000 to get rads */

            switch(pCtrl->BGNET.ACP.CompassT.source) {
                case BGN_SOURCE_NONE:
                case BGN_SOURCE_ACP:
                case BGN_SOURCE_NMEA:
                    pCtrl->BGNET.ACP.CompassT.value.nLong = BGNET_DTOIROUND0(BGNET_RAD2DEG(compass + deviation + variation));
                    pCtrl->BGNET.ACP.CompassT.source = BGN_SOURCE_NMEA;
                    CounterUp(&pCtrl->BGNET.ACP.CompassT.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                    break;
            }
        }
#ifdef DEBUG
        log_debug("N2K 127250: Compass= %d, Deviation= %d, Variation= %d", BGNET_DTOIROUND0(BGNET_RAD2DEG(compass)), BGNET_DTOIROUND0(BGNET_RAD2DEG(deviation)), BGNET_DTOIROUND0(BGNET_RAD2DEG(variation)));
#endif
    }
}

/* 128259 - Speed, Water Referenced (Speed Through Water)
 * byte 0       uint8   Sequence ID (to sync with other fast data)
 * byte 1-2     uint16  STW             Water speed, 0.01 m/s
 * byte 3-4     uint16  SOG             Speed over Ground, 0.01 m/s (depreciated for new design)
 * byte 5       uint8   STW reference   Reference type (0x00= water referenced)
 * byte 6-7     uint16  bit 0-4         direction indicator
 *                      bit 5-15        reserved (usually set to 0x0FFF)
 */
static void parse_pgn_128259(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t stw_raw = ntohs(n2k_u16(f->data[2], f->data[1]));

    if (stw_raw == 0xFFFF) {
        // no data do not update
    } else {

        double stw_kt = BGNET_MS2KT(stw_raw * 1e-2);

        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.boat.stw.value.dValue = stw_kt;
        g_n2kdata.boat.stw.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.boat.stw.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);

        switch(pCtrl->BGNET.SPEED.STW.source) {
            case BGN_SOURCE_NONE:
            case BGN_SOURCE_ACP:
            case BGN_SOURCE_NMEA:
                pCtrl->BGNET.SPEED.STW.value.dValue = stw_kt;
                pCtrl->BGNET.SPEED.STW.source = BGN_SOURCE_NMEA;
                CounterUp(&pCtrl->BGNET.SPEED.STW.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        }
#ifdef DEBUG
        log_debug("N2K 128259: STW=%.2f KT", stw_kt);
#endif
    }
}

/* 128267 - Water Depth
 * byte 0       uint8   Sequence ID (to sync with other fast data)
 * byte 1-4     uint32  Depth           Depth measured relatiev to transducer (0.01 m)
 * byte 5-6     int16   Offset          Positive= transducer to waterline, Negative= trancducer to keel (0.01 m)
 * byte 7       uint8   Max Range       Maximum detectable range (10.0 m, 0xFF= Unavailable)
 */
static void parse_pgn_128267(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint32_t depth_raw  = ntohl(n2k_u32(f->data[4], f->data[3], f->data[2], f->data[1]));
    uint16_t offset_raw = ntohs(n2k_u16(f->data[6], f->data[5]));

    if ((depth_raw == 0xFFFFFFFF) | (offset_raw == 0x7FFF)) {
        // no data do not update
    } else {
        double depth  = depth_raw * 1e-2;  /* 0.01 m */
        double offset = (int16_t)(offset_raw * 1e-2); /* 0.01 m */

        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.boat.depth.value.dValue = (depth + offset);
        g_n2kdata.boat.depth.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.boat.depth.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);

#ifdef DEBUG
        log_debug("N2K 128267: depth= %.2f [M]", (depth + offset));
#endif
    }
}

/* 129025 - Position, Rapid Update (only included lat/lon, no other parameters)
 * LAT/LON in 1e-7 degrees, signed 32-bit
 */
/* 129025 - Position, Rapid Update (only included lat/lon, no other parameters)
 * byte 0-3     int32   LAT             Latitude (0.0000001 degrees)
 * byte 4-7     int32   LON             Longitude (0.0000001 degrees)
 */
static void parse_pgn_129025(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    int32_t lat_raw = (int32_t)ntohl(n2k_u32(f->data[3], f->data[2], f->data[1], f->data[0]));
    int32_t lon_raw = (int32_t)ntohl(n2k_u32(f->data[7], f->data[6], f->data[5], f->data[4]));

    if (lat_raw == 0x7FFFFFFF || lon_raw == 0x7FFFFFFF) {
        // no data do not update
    } else {

        double lat = lat_raw * 1e-7;
        double lon = lon_raw * 1e-7;

        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.lat.value.dValue = lat;
        g_n2kdata.pos.lat.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.lat.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

        g_n2kdata.pos.lon.value.dValue = lon;
        g_n2kdata.pos.lon.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.lon.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);

#ifdef DEBUG
        log_debug("N2K 129025: lat=%.7f lon=%.7f", lat, lon);
#endif
    }
}

/* 129026 - COG & SOG, Rapid Update
 * byte 0       uint8   Sequence ID (to sync with other fast data)
 * byte 1       uint8   0xD0            COG reference (0= True)
 *                      0x3F            Reserved, typically set to 0x3F
 * byte 2-3     uint16  COG             Course Over Ground (0.0001 radian)
 * byte 4-5     uint16  SOG             Speed Over Ground (0.01 m/s)
 * byte 6-7     uint16  Reserved        Usually set to 0xFFFF
 */
static void parse_pgn_129026(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t cog_raw = ntohs(n2k_u16(f->data[3], f->data[2])); /* 0.0001 radians */
    uint16_t sog_raw = ntohs(n2k_u16(f->data[5], f->data[4])); /* 0.01 m/s */

    if (cog_raw == 0xFFFF) {
        // no data do not update
    } else {
        // COG is not used in BGNET, we include it here for completeness
        double cog_DEG = BGNET_RAD2DEG(cog_raw * 1e-4); // convert radian to DEG
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.cog.value.dValue = cog_DEG;
        g_n2kdata.pos.cog.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.cog.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);
    }

    if (sog_raw == 0xFFFF) {
        // no data do not update
    } else {
        double sog_KT = BGNET_DTOIROUND1(BGNET_MS2KT(sog_raw * 1e-2)); // convert m/s to KT
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.sog.value.dValue = sog_KT;
        g_n2kdata.pos.sog.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.sog.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);

        switch(pCtrl->BGNET.PILOT.NMEA.VTG.SOG.source) {
            case BGN_SOURCE_NONE:
            case BGN_SOURCE_ACP:
            case BGN_SOURCE_NMEA:
                pCtrl->BGNET.PILOT.NMEA.VTG.SOG.value.dValue = sog_KT;
                pCtrl->BGNET.PILOT.NMEA.VTG.SOG.source = BGN_SOURCE_NMEA;
                CounterUp(&pCtrl->BGNET.PILOT.NMEA.VTG.SOG.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        }
    }
}
/* 129029 - GNSS position data
 * byte 0       uint8   SequenceID      Sequence ID to group 'fast packages'
 * byte 1-2     uint16  Position Date   days since 1970-01-01
 * byte 3-6     uint32  Position Time   seconds since midnight, 0.0001s/bit
 * byte 7-14    int64   Latitude        double precision float 1x10^-16 deg/bit
 * byte 15-22   int64   Longitude       double precision float 1x10^-16 deg/bit
 * byte 23-30   int64   Altitude        long integer, signed 1x10^-6 m/bit
 * byte 31      uint8   Type/Fixtype    0xF0 (0=GPS, 1=GLONASS, 2=GPS+GLONASS, 3=Galileo)
 *                                      0x0F (0=no fix, 1=GNSS, 2= DGNSS, 3=Precise GNSS, 4= RTK Fixed, 5=RTK Float, 6=Estimated DR, 7=Manual Input)
 * byte 32      uint8   Integrety       0xC0 (0= no check, 1= safe, 2= Caution, 3= Not Available)
 *                      Reserved        0x3F (all set)
 * byte 33      uint8   Number of SV's  number of used sattelites
 * byte 34,35           HDOP
 * byte 36,37           PDOP
 * byte 38-41           Geoidal Separation
 * byte 42      uint8   number of reference stations
 *   byte+1/2   uint16  station type    0xF000 (Type), 0x0FFF (station ID)
 *   byte+3/4   uint16  age correction  uint16, age of correction, 0.01sec
 */
static void parse_pgn_129029(BGNET_CTRL *pCtrl, const struct canfd_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t day_raw = ntohs(n2k_u16(f->data[2], f->data[1]));
    uint32_t sec_raw = ntohl(n2k_u32(f->data[6], f->data[5],f->data[4], f->data[3]));

    if ((day_raw == 0xFFFF) | (sec_raw == 0xFFFFFFFF)) {
        // no data do not update
    } else {
        g_n2kdata.pos.datetime.value.tTime = (time_t)(BGNET_D2S(day_raw) + (sec_raw * 1e-4));
        g_n2kdata.pos.datetime.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.datetime.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
#ifdef DEBUG
        log_debug("N2K 129029: DAY= 0x%04X (%d), SEC= 0x%08X (%d), time_t= %lu", day_raw, day_raw, sec_raw, sec_raw, g_n2kdata.pos.datetime.value.tTime);
#endif
    }

    int64_t alt_raw = (int64_t)n2k_u64(f->data[30], f->data[29], f->data[28], f->data[27], f->data[26], f->data[25], f->data[24], f->data[23]);

    if (alt_raw == 0x7FFFFFFFFFFFFFFF) {
        // no data do not update
    } else{
        double alt = alt_raw * 1e-6;
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.alt.value.dValue = alt;
        g_n2kdata.pos.alt.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.alt.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);
#ifdef DEBUG
        log_debug("N2K 129029: ALT=%.4f M (0x%X), Type= 0x%02X, Integrety= 0x%02X, SVs= 0x%02X, #= 0x%02X", alt, alt_raw, f->data[31], f->data[32], f->data[33], f->data[42]);
#endif
    }
}
/* 129283 - Cross Track Error
 * byte 0       SID   Sequence ID to group 'fast packages'
 * byte 1       0-3 = XTE Mode (0=Autonomous, 1= Differential, 2=Estimated, 3=Simulated, 4=Manual)
 *              4-5 = NMEA reserved (typically set to 0x03)
 *              6-7 = Navigation Terminated (0=No, 1=Yes, 2=Error, 3= Not)
 * byte 2-5     XTE (int32, 0.01m, <0= Steer RIGHT, >0= Steer LEFT)
 * byte 6-7     NMEA Reserved (uint16, typically 0xFFFF)
 */
static void parse_pgn_129283(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    int32_t xte_raw = (int32_t)n2k_u32(f->data[2], f->data[3], f->data[4], f->data[5]);

    if (xte_raw == 0x7FFF) {
        // no data do not update
    } else{
        double xte = xte_raw * 1e-2;
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.xte.value.dValue = xte;
        g_n2kdata.pos.xte.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.xte.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);
    }
}
/* 129284 - Navigation Data
 * byte 0       SID   Sequence ID to group 'fast packages'
 * byte 1-4     Distance to destination waypoint (0.01m per bit, 0xFFFFFFFF= Unavailable)
 * byte 5       References
 *                01-00 0x03 - Course Bearing Reference (0=True, 1=Magnetic, 2=Error, 3=Unavailable)
 *                03-02 0x0C - Perpendicular Crossed (0=No, 1=Yes, 2=Error, 3=Unavailable)
 *                05-04 0x30 - Arrival Circle Entered (0=No, 1=Yes, 2=Error, 3=Unavailable)
 *                07-06 0xC0 - Calculation Type (0=Great Circle, 1=Rhumb Line, 2=Error, 3=Unavailable)
 * byte 6-9     ETA time (0.0001s since midnight, 0xFFFFFFFF= Unavailable)
 * byte 10-11   ETA date (1 day since 01-01-1970, 0xFFFF= Unavailable)
 * byte 12-13   Bearing, Origin to Destination (0.0001 rad, 0xFFFF= Unavailable)
 * byte 14-15   Bearing, Position to Destination(0.0001 rad, 0xFFFF= Unavailable)
 * byte 16-19   Origin Waypoint number (0xFFFFFFFF= Unavailable)
 * byte 20-23   Destination Waypoint number (0xFFFFFFFF= Unavailable)
 * byte 24-27   Destination Waypoint Latitude (1e-7 deg (+=North, -=South, 0x7FFFFFFF= Unavailable)
 * byte 28-31   Destination Waypoint longiture (1e-7 deg (+=East, -=West, 0x7FFFFFFF= Unavailable)
 * byte 32-33   Waypoint Closing Velocity (0.01 m/s, +=approaching, -=moving away, 0x7FFF= Unavailable)
 */
static void parse_pgn_129284(BGNET_CTRL *pCtrl, const struct canfd_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint32_t wpd_raw = n2k_u32(f->data[1], f->data[2], f->data[3], f->data[4]);
    uint8_t ref_raw = f->data[5];
    uint16_t wpb_raw = n2k_u16(f->data[14], f->data[15]);
    uint32_t wpoid_raw = n2k_u32(f->data[16], f->data[17], f->data[18], f->data[19]);
    uint32_t wpdid_raw = n2k_u32(f->data[20], f->data[21], f->data[22], f->data[23]);

    // our navigation only works with TRUE courses & distances
    switch (ref_raw & 0x03) {
        case 0: // True
            pthread_mutex_lock(&g_data_mutex);
            if (wpd_raw == 0xFFFFFFFF) {
                // no data do not update
            } else{
                double wpd = BGNET_M2NM(wpd_raw * 1e-2);
                g_n2kdata.pos.wpd.value.dValue = wpd;
                g_n2kdata.pos.wpd.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.pos.wpd.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
            }
            if (wpb_raw == 0xFFFF) {
                // no data do not update
            } else{
                double wpb = BGNET_RAD2DEG(wpb_raw * 1e-4);
                g_n2kdata.pos.wpb.value.dValue = wpb;
                g_n2kdata.pos.wpb.source = BGN_SOURCE_NMEA;
            }
            if (wpoid_raw == 0xFFFFFFFF) {
                // no data do not update
            } else{
                // ORIGIN Waypoint is not used in BGNET, we include it here for completeness
                snprintf(g_n2kdata.pos.wpoid.value.cString, BGNET_SAFECOPY_MAX, "%011ld", (wpoid_raw%100000000000));
                g_n2kdata.pos.wpoid.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.pos.wpoid.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
            }
            if (wpdid_raw == 0xFFFFFFFF) {
                // no data do not update
            } else{
                // NMEA 2000 transmits a "Waypoint Number" (in range from 0x00000000-0xFFFFFFFF) that we need to convert to a ASCII string.
                // In the target we only have space for 12 characters (including the NULL byte)
                // We use the remainder, so we get a truncated value in range 00..00 to 99..99 (with leading 0's). When received by PILOT,
                // it will use the last 4 characters in the NETWORK system only.
                snprintf(g_n2kdata.pos.wpdid.value.cString, BGNET_SAFECOPY_MAX, "%011ld", (wpdid_raw%100000000000));
                g_n2kdata.pos.wpdid.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.pos.wpdid.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
            }
            pthread_mutex_unlock(&g_data_mutex);
            break;
        default: // all others do nothing
            break;
    }
}
/* 130306 - Wind Data
 * Wind speed: 0.01 m/s
 * Wind angle: 0.0001 rad
 * Reference:
 *   0 = True (ground)
 *   1 = Magnetic
 *   2 = Apparent
 *   3 = True (water)
 */
static void parse_pgn_130306(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint8_t ref      = f->data[0] & 0x07;
    uint16_t speed_r = n2k_u16(f->data[1], f->data[2]);
    uint16_t angle_r = n2k_u16(f->data[3], f->data[4]);

    if (speed_r == 0xFFFF || angle_r == 0xFFFF) {
        // no data do not update
    } else {
        double speed = speed_r * 0.01;   /* m/s */
        double angle = angle_r * 1e-4;   /* rad */

        pthread_mutex_lock(&g_data_mutex);
        switch (ref) {
            case 2: /* Apparent */
                g_n2kdata.wind.aws.value.dValue = speed;
                g_n2kdata.wind.aws.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.wind.aws.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                g_n2kdata.wind.awa.value.dValue = angle;
                g_n2kdata.wind.awa.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.wind.awa.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                break;
            case 0: /* True (ground) */
            case 3: /* True (water) */
                g_n2kdata.wind.tws.value.dValue = speed;
                g_n2kdata.wind.tws.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.wind.tws.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                g_n2kdata.wind.twa.value.dValue = angle;
                g_n2kdata.wind.twa.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.wind.twa.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                break;
            default:
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);

        log_debug("N2K 130306: ref=%u speed=%.2f m/s angle=%.4f rad", ref, speed, angle);
    }
}
/* 130316 - Temperature data (in Kelvin)
 * byte 0       SID             Sequence ID to group 'fast packages'
 * byte 1       Instance        Unique ID for sensor (if you have multiple sensors of the same source)
 * byte 2       Source          Source (0= Seawater, 1= Outside Air, 4= Engineroom, 5= Exhaustgas
 * byte 3-6     Measurement     long interger (1=0.001K)
 * byte 7       Setpoint        reseved (0xFF) or used by thermostat
 */
static void parse_pgn_130316(BGNET_CTRL *pCtrl, const struct can_frame *f)
{
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint8_t source           = f->data[2] & 0x07;
    uint32_t temperature_raw = ntohl(n2k_u32(f->data[6], f->data[5],f->data[4], f->data[3]));

    if (temperature_raw == 0xFFFFFFFF) {
        // no data do not update
    } else{
        double temperature = BGNET_K2C(temperature_raw * 1e-4);
        switch (source) {
            case 0: // seawater
                pthread_mutex_lock(&g_data_mutex);
                g_n2kdata.boat.seatemp.value.dValue = temperature;
                g_n2kdata.boat.seatemp.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.boat.seatemp.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                pthread_mutex_unlock(&g_data_mutex);
                log_debug("N2K 130316: Temperature: source= seawater, Measurement= %.1f DegC", temperature);
                break;
            case 1: // outside air
                pthread_mutex_lock(&g_data_mutex);
                g_n2kdata.wind.airtemp.value.dValue = temperature;
                g_n2kdata.wind.airtemp.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.wind.airtemp.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                pthread_mutex_unlock(&g_data_mutex);
                log_debug("N2K 130316: Temperature: source= outside air, Measurement= %.1f DegC", temperature);
                break;
            default:
                log_debug("N2K 130316: Temperature: source= 0x%02X, Measurement= %.1f DegC", source, temperature);
                break;
        }
    }
}

// ========================================== worker thread

void *nmea2000_thread(void *arg)
{
    BGNET_CTRL *pCtrl = (BGNET_CTRL *)arg;

    struct ifreq ifr;

    CB   *cb1;
    cb1 = CB_alloc(1024, 16);
    CB_init(cb1);
    char ascbuf[2028];
    //pCH = ascbuf;
    strcpy(ascbuf, "hello world");
    CB_push(cb1, (uint8_t *)(ascbuf), strlen(ascbuf), pCtrl->BGNET.tTimestamp, BGNET_CB_QUEUE);
    CB_dump(ascbuf, sizeof(ascbuf), cb1, 1);
    log_info("CB_dump: %s", &ascbuf);

    // we read the CAN bus non-blocking
    int s = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (s < 0) {
        log_error("CAN socket: %s", strerror(errno));
        return NULL;
    }

    // clear read buffer, initialize with configured device/interface and open it
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", &pCtrl->pCfg->nmea2000.can_interface[0]);
    if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
        log_error("CAN ioctl: %s", strerror(errno));
        close(s);
        return NULL;
    }

    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        log_error("CAN bind: %s", strerror(errno));
        close(s);
        return NULL;
    }

    log_info("CAN bus: listening on %s for NMEA2000 messages", &pCtrl->pCfg->nmea2000.can_interface[0]);

    // warning: there are different types of frames, the sort ones (can_frame) and the big ones (canfd_frame)
    // we might receive big ones, so do not use the small one
    struct can_frame can_frame;
    struct canfd_frame nmea2000_frame;

    while (g_running) {
        int n = read(s, &can_frame, sizeof(can_frame));
        if (n < 0) {
            switch (errno) {
                case EINTR:
                case EAGAIN:    // no data, non-blocking
                    continue;
                    break;
                default:
                    log_error("CAN read: %s (%d)", strerror(errno), errno);
                    break;
            }
        } else {
            if (n > 0) {
                if (n > (int)sizeof(struct can_frame)) {
                    log_error("CAN bus: Receive buffer overflow, received %d bytes", n);
                } else {
                    // this must be safe to handle
                    char asciibuffer[256];
#ifdef DEBUG
                    log_debug("%s", n2k_candump(asciibuffer, sizeof(asciibuffer), &can_frame, n));
#endif
                    // Extract PGN from 29-bit ID: bits 8..25 */
                    uint32_t pgn = (can_frame.can_id >> 8) & 0x1FFFF;
                    // check what type of message we have at hand.
                    switch (n2k_fastpackettype(pgn)) {
                        case N2K_PACKETTYPE_UNDEFINED:
                            log_info("NMEA2000: Undefined frame received, PGN %d", pgn);
                            break;
                        case N2K_PACKETTYPE_CAN_MULTIFRAME:
                            // warning: this does not work yet
                            log_info("NMEA2000: Unhandled multi-packet frame received, PGN %d", pgn);
                            memcpy(&nmea2000_frame, &can_frame, n);
                            switch (pgn) {
                                case 129029: parse_pgn_129029(pCtrl, &nmea2000_frame); break;   // GNSS - DATE/TIME/LON/LAT/ALT (can not be handled by NETWORK devices, used for NMEA0183 output)
                                case 129284: parse_pgn_129284(pCtrl, &nmea2000_frame); break;   // NAV data
                                // the default should never be encountered
                                default: log_error("NMEA2000: NMEA Frame not handled, PGN %d", pgn); break;
                            }
                            break;
                        case N2K_PACKETTYPE_CAN_SINGLEFRAME:
                            // single frame NMEA2000 message
                            switch (pgn) {
                                case 126992: parse_pgn_126992(pCtrl, &can_frame); break;   // system time
                                case 126993: parse_pgn_126993(pCtrl); break;               // heartbeat, no data
                                case 127245: parse_pgn_127245(pCtrl, &can_frame); break;   // Rudder position and Commands
                                case 127250: parse_pgn_127250(pCtrl, &can_frame); break;   // Compass and Deviation
                                case 128259: parse_pgn_128259(pCtrl, &can_frame); break;   // Speed - STW
                                case 128267: parse_pgn_128267(pCtrl, &can_frame); break;   // Depth
                                case 129025: parse_pgn_129025(pCtrl, &can_frame); break;   // GPS - LAT/LON (can not be handled by NETWORK devices, used for NMEA0183 output)
                                case 129026: parse_pgn_129026(pCtrl, &can_frame); break;   // GPS - COG/SOG (only SOG handled by NETWORK, others also used for NMEA0183 output)
                                case 129283: parse_pgn_129283(pCtrl, &can_frame); break;   // XTE
                                case 130306: parse_pgn_130306(pCtrl, &can_frame); break;   // Wind - AWS/AWA/TWS/TWA
                                case 130316: parse_pgn_130316(pCtrl, &can_frame); break;   // Temperature (seawater, air)
                                // the default should never be encountered
                                default: log_error("NMEA2000: NMEA Frame not handled, PGN %d", pgn); break;
                            }
                            break;
                    }
                    CounterUp(&g_n2kdata.sys.frame, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                }
            } else {
                // no data received from device
            }
        }
        usleep(MSEC10);
    }
    close(s);

    log_info("NMEA2000: thread exiting");
    CB_free(cb1);
    return NULL;
}
