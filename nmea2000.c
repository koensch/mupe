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
#include <stdbool.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <limits.h>

//#define DEBUG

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
// bType: 0 = header only
//        1 = header + records/data
#define CB_DUMPTYPE_HEADERONLY      0
#define CB_DUMPTYPE_HEADERANDDATA   1

char *CB_dump(char *asciibuffer, size_t a, CB *cb, int bType) {
    CBR *pCBR;
    char szWork[2048], szData[128];
    size_t k;

    snprintf(szWork, sizeof(szWork), "**** CB start\n");
    strcpy(asciibuffer, szWork);
    if (cb == NULL) {
        snprintf(szWork, sizeof(szWork), "CB: NULL pointer\n");
        strcat(asciibuffer, szWork);
    } else {
        snprintf(szWork, sizeof(szWork), "CB: %p, CB Header: %lu bytes, CBR: %p\n", (void *)cb, cb->offsetrec, (void *)((unsigned long int)(cb) + cb->offsetrec));
        strcat(asciibuffer, szWork);
        snprintf(szWork, sizeof(szWork), "Bytes in CB: %lu, Bytes in CBR: %lu, Max records: %lu, Max data in each record: %lu\n", cb->sizeofmem, cb->sizeofrec, cb->defcount, cb->defsize);
        strcat(asciibuffer, szWork);
        snprintf(szWork, sizeof(szWork), "Number of records: %lu (Head Index: %lu, Tail Index: %lu)\n", cb->count, cb->head, cb->tail);
        strcat(asciibuffer, szWork);

        // print records optionally
        switch (bType) {
            case CB_DUMPTYPE_HEADERANDDATA:
                snprintf(szWork, sizeof(szWork), "Index   Bytes    Timestamp    Data\n");
                strcat(asciibuffer, szWork);
                for (k=0; k<cb->defcount; k++) {
                    pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (k * cb->sizeofrec));
                    byte2ascii(szData, sizeof(szData), (unsigned char *)&pCBR->data, pCBR->size, BYTE2ASCII_SPACED);
                    snprintf(szWork, sizeof(szWork), "%lu    %lu    %lu    %s\n", k, pCBR->size, pCBR->timestamp, szData);
                    strcat(asciibuffer, szWork);
                }
                break;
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
    CB *pCB;

    // calculate the sizes we need to allocate memory for
    size_t cbh = 8 * sizeof(size_t);                                        // CB header size
    size_t rec = sizeof(size_t) + sizeof(time_t) + (rz * sizeof(uint8_t));  // CBR size
    size_t mem = cbh + (rc * rec);                                          // total size

    pCB = malloc(mem);                                                       // allocate memory
    pCB->sizeofmem = mem;                                                    // number of bytes in whole CB
    pCB->sizeofrec = rec;                                                    // number of bytes in each record (header + payload)
    pCB->offsetrec = cbh;                                                    // offset where the records start                             
    pCB->defsize = rz;                                                       // maximum number of data bytes in each record (payload)
    pCB->defcount = rc;                                                      // maximum number of records in CB
    return(pCB);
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
#define CB_PUSHPOP_QUEUE       0
#define CB_PUSHPOP_SPECIFIC    1
size_t CB_push(CB *cb, uint8_t *rec, size_t s, size_t Type, time_t t) {
    CBR *pCBR;
    size_t r;
    switch (Type) {
        case CB_PUSHPOP_QUEUE: // store in queue
            if (cb->count == cb->defcount) {
                r = 0; // CB full, no data bytes stored
            } else {
                cb->head = (cb->head+1) % cb->defcount;      // increment head index (prior write)
                r = BGNET_MIN(cb->defsize, s);               // only store what fits
                pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (cb->head * cb->sizeofrec));
                pCBR->size = r;
                pCBR->timestamp = t;
                memcpy(&pCBR->data, rec, r);                // store data into CB record
                cb->count++;                                // increment use count
            }
            break;
        case CB_PUSHPOP_SPECIFIC: // store at specific index
            if ((Type > 0) & (Type <= cb->count)) {
                r = BGNET_MIN(cb->defsize, s);               // only store what fits
                pCBR = (CBR *)((unsigned long int)cb + cb->offsetrec + (cb->head * cb->sizeofrec));
                pCBR->size = r;
                pCBR->timestamp = t;
                memcpy(&pCBR->data, rec, r);                // store data into CB record
            } else {
                r = 0; // not withing record range
            }
            break;
        default:    // do nothing
            break;
    }
    return(r); // bytes pushed - It is the user's reponsibility to check if all the bytes were actually stored
}
// retrieve the oldest record from CB (skip empty/deleted records with size 0)
size_t CB_pop(uint8_t *rec, size_t s, CB *cb, size_t Type) {
    CBR *pCBR;
    size_t i, r, p;
    switch (Type) {
        case CB_PUSHPOP_QUEUE: // read from queue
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
        case CB_PUSHPOP_SPECIFIC: // read from specific index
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
        default:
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

// === NMEA handler size definitions

#define N2K_FP_MAX_BYTES   223      // Max data size of NMEA 2000 Fast Packet
#define N2K_FP_MAX_SESSIONS 8       // Max simultaneous incoming multi-frame messages
#define N2K_FP_TIMEOUT_MS  750      // Standard NMEA 2000 Fast Packet timeout

// === NMEA structure definitions

// Reassembled NMEA 2000 message
typedef struct {
    uint32_t pgn;
    uint8_t  source;
    uint8_t  destination; // 0xFF for broadcast (PDU2)
    uint8_t  priority;
    uint8_t  length;
    uint8_t  data[N2K_FP_MAX_BYTES];
} N2kMessage;

// Internal state for tracking one incoming Fast Packet sequence
typedef struct {
    uint8_t  active;
    uint32_t pgn;
    uint8_t  source;
    uint8_t  seq_id;
    uint8_t  next_frame;
    uint8_t  total_len;
    uint8_t  bytes_received;
    uint32_t last_rx_ms;
    uint8_t  buffer[N2K_FP_MAX_BYTES];
} FastPacketSession;

#define N2K_FP_SESSION_ACTIVE       1
#define N2K_FP_SESSION_INACTIVE     0

FastPacketSession rx_sessions[N2K_FP_MAX_SESSIONS];
uint8_t tx_seq_counter = 0;

// === CAN ID Helpers (ISO 11783 / J1939 / NMEA 2000) ---

// unpack can_id into: priority, pgn, source and destination
static void unpack_can_id(uint32_t can_id, uint8_t *prio, uint32_t *pgn, uint8_t *src, uint8_t *dst) {
    *prio = (can_id >> 26) & 0x07;
    *src  = can_id & 0xFF;

    uint8_t dp = (can_id >> 24) & 0x01; // Data Page
    uint8_t pf = (can_id >> 16) & 0xFF; // PDU Format
    uint8_t ps = (can_id >> 8)  & 0xFF; // PDU Specific

    if (pf < 240) {
        // PDU1: Point-to-point (PS is destination address)
        *pgn = ((uint32_t)dp << 16) | ((uint32_t)pf << 8);
        *dst = ps;
    } else {
        // PDU2: Broadcast (PS is group extension)
        *pgn = ((uint32_t)dp << 16) | ((uint32_t)pf << 8) | ps;
        *dst = 0xFF;
    }
}

// pack can_id from: priority, pgn, source and destination
static uint32_t pack_can_id(uint8_t prio, uint32_t pgn, uint8_t src, uint8_t dst) {
    uint8_t dp = (pgn >> 16) & 0x01;
    uint8_t pf = (pgn >> 8)  & 0xFF;
    uint8_t ps = (pf < 240) ? dst : (pgn & 0xFF);

    return ((uint32_t)(prio & 0x07) << 26) |
           ((uint32_t)dp << 24) |
           ((uint32_t)pf << 16) |
           ((uint32_t)ps << 8)  |
           (uint32_t)src;
}

// === NMEA J1939 - address negotiation

typedef struct {
    struct {
        int sock;
    } S;
    struct {
        uint16_t address; // base address
        uint16_t addressincrement; // address increment after conflict
#define     N2K_J1939_ERROR     1
#define     N2K_J1939_INIT      2
#define     N2K_J1939_READY     3
#define     N2K_J1939_SEND      4
#define     N2K_J1939_ADDRESSUP 5
        uint16_t negotiation_status; // address negotiation status
        uint32_t now_ms; // timer
        uint32_t NAME; // 
    } J1939;
} N2KCTRL;

// pack and unpack the NAME register of the J1939 handshake
// unique number (21 bits, 0-20, 0-2097151 or 0x000000-0x1FFFFF)
// manufacturers code, lookup table (11 bits, 21-31, 0-2047 or 0x00-0x7FF)
// the packed value is meant to be in the byte order as used in the NMEA 2000 network

// NOTE: here we pack/unpack a 4 byte (32bit) register that we interpret as a integer. We expect that
// the RAW value is 'normalized' for Endianess where it was read from the protocol.
static uint32_t pack_J1939_NAME(uint32_t un, uint32_t mc) {
    return (((un) & 0x001FFFFF) | (((mc) & 0x000007FF) << 21));
}
static void unpack_J1939_NAME(uint32_t name, uint32_t *un, uint32_t *mc) {
    *un = ((name) & 0x001FFFFF);
    *mc = ((name >> 21) & 0x000007FF);
}
// NOTE here we pack/unpack a 4 byte (32bits) registers as individual bytes. We do not interpret this as
// an interger. There would be no need to normilize this register for Endianess, but to keep things consequent with the
// other routine we also expect normalization for Endianess.
static uint32_t pack_J1939_OTHER(uint8_t dil, uint8_t diu, uint8_t df, uint8_t dc, uint8_t si, uint8_t ig, uint8_t aac) {
    uint8_t b7 = ((si & 0x0F) << 4) | ((ig & 0x07) << 1) | (aac & 0x01);    // system instance, industry group, arbitraty address capable
    uint8_t b6 = (0x80 | (dc & 0x7F));                                      // spare (bit 0) & device class (bit 1-7, 25= Internetwork device, 60= Navigation, 127= not in list)
    uint8_t b5 = df;                                                        // device function (0-252, lookup table, 130= PC gateway, 133= NMEA 2000 to Serial Gateway, etc)
    uint8_t b4 = ((dil & 0x07) << 5) | (diu & 0x1F);                        // device instance/lower (0-7), device instance/upper (0-31)
    return( (((uint32_t)b7) << 24) | (((uint32_t)b6) << 16) | (((uint32_t)b5) << 8) | ((uint32_t)b4) );
}
static void unpack_J1939_OTHER(uint32_t raw, uint8_t *dil, uint8_t *diu, uint8_t *df, uint8_t *dc, uint8_t *si, uint8_t *ig, uint8_t *aac) {
    uint8_t b7 = (raw >> 24) & 0xFF;
    uint8_t b6 = (raw >> 16) & 0xFF;
    uint8_t b5 = (raw >> 8) & 0xFF;
    uint8_t b4 = raw & 0xFF;

    *dil = (b4 >> 5) & 0x07;
    *diu = b4 & 0x1F;
    *df = b5 & 0xFF;
    *dc = b6 & 0x7F;
    *si = (b7 >> 4) & 0x0F;
    *ig = (b7 >> 1) & 0x07;
    *aac = b7 & 0x01;
}

// === NMEA DEBUG - dump frame for diagnostic purposes

char *can_msgdump(char *asciibuffer, size_t a, struct can_frame *f, size_t n) {
    return(byte2ascii(asciibuffer, a, f->data, n, BYTE2ASCII_SPACED));
}

// call this dump routine:
// - frame = received CAN frame
// - pgpP  = PGN to trace (or 0 for everyone)
// - id    = identifier so you know at what place in the code this dump was made from
void can_debug(struct can_frame *frame, uint32_t pgnP, int id) {
    uint8_t  prio, src, dst;
    uint32_t pgnF;
    char asciibuffer[2048];
    unpack_can_id(frame->can_id, &prio, &pgnF, &src, &dst);
    if ((pgnP == 0) | (pgnP == pgnF)) {
        uint8_t seq_id    = (frame->data[0] >> 4) & 0x0F;
        uint8_t frame_idx = frame->data[0] & 0x0F;
        can_msgdump(asciibuffer, sizeof(asciibuffer), frame, frame->len);
        log_debug("%4d-%d-%d - PGN: %d, PRI= %d, SRC= %d, DST= %d - %s (%d bytes)", id, seq_id, frame_idx, pgnF, prio, src, dst, asciibuffer, frame->len);
    }
}
// log a NMEA 2000 message
void n2k_debug(N2kMessage *n2k) {
    char asciibuffer[2048];
    log_debug("PGN= %d, SRC= 0x%02x, DST= 0x%02x, PRI= %d, LEN= %d, DATA= %s", n2k->pgn, n2k->source, n2k->destination, n2k->priority, n2k->length, byte2ascii(asciibuffer, sizeof(asciibuffer), n2k->data, n2k->length, BYTE2ASCII_SPACED));
    return;
}

// === NMEA RECEIVING - Reassemble Incoming CAN Frames
#define N2K_CAN_UNDEFINED       1      // Initialized only
#define N2K_CAN_ERR_LENGTH      2      // Too short, NO NMEA
#define N2K_CAN_ERR_SESSIONS    3      // Sessiontable full
#define N2K_CAN_ERR_SIZE        4      // Incorrect size
#define N2K_CAN_SF_READY        5      // Single frame NMEA message ready in OutBuf
#define N2K_CAN_MF_SESSION      6      // Multi frame NMEA message, session created
#define N2K_CAN_MF_OUTOFSEQ     7      // Multi frame NMEA message, frame out-of-sequence
#define N2K_CAN_MF_ADDED        8      // Multi frame NMEA message, frame added to session
#define N2K_CAN_MF_READY        9      // Multi frame NMEA message ready in OutBuf
#define N2K_CAN_MF_NOTFOUND     10     // Multi frame NMEA message, active session not found

uint16_t n2k_receive_fast_packet(struct can_frame *frame, uint32_t now_ms, N2kMessage *out_msg) {
    FastPacketSession *pFPS;

    // incase we forgot to set a return value somewhere
    uint16_t r = N2K_CAN_UNDEFINED;

    if (frame->len < 2) {
        // if we have less then 2 bytes we can't do shit. The first 2 bytes of the first frame contain:
        // byte 0: sequence numbert & frameID
        // byte 1: total langth (0-223, stays within the range, 255, of a byte)
        // The first frame can have max 6 data bytes (2+6 = 8)
        // if we do not have atleast 2 data bytes in the first frame, there is nothing to process
        r = N2K_CAN_ERR_LENGTH;
    } else {
        uint8_t  prio, src, dst;
        uint32_t pgn;
        unpack_can_id(frame->can_id, &prio, &pgn, &src, &dst);

        // in NMEA 2000, the first byte (of every packet) is the identifier
        uint8_t seq_id    = (frame->data[0] & 0xF0) >> 4;
        uint8_t frame_idx = (frame->data[0] & 0x0F);

        // Expire stale incomplete sessions
        for (int i = 0; i < N2K_FP_MAX_SESSIONS; i++) {
            if ((rx_sessions[i].active == N2K_FP_SESSION_ACTIVE) && ((now_ms - rx_sessions[i].last_rx_ms) > N2K_FP_TIMEOUT_MS)) {                
                rx_sessions[i].active = N2K_FP_SESSION_INACTIVE; // deactivate expired session
            }
        }
            
        /*  within the NMEA 2000 protocol, every CAN frame has 8 databytes

            A 'single frame' NMEA message has a CAN frame of 8 bytes (frame counter/sequenceID, message length, 6x databytes) and the NMEA 2000
                             message can hold 6 bytes at maximum
                        
            A 'multi frame' NMEA message has 1 'start CAN frame' (similar to the 'single frame', but the length of the 1st message is >6). It could
                            be followed by up to 31 continuation CAN frames (1x6 + 31x7 = 223 bytes) could follow.
                            This is called a 'FastPacket' NMEA 2000 message.
         */

        // Case A: First frame (frame_idx == 0)
        if (frame_idx == 0) {
            // in NMEA 2000, the 2nd byte (of the first packet) holds the total size
            uint8_t total_len = frame->data[1];

            if (total_len == 0 || total_len > N2K_FP_MAX_BYTES) {
                // protection against error-sized packets (empty of too large); could be some other protocol on the same CAN bus
                r = N2K_CAN_ERR_SIZE;
            } else {
                // Find existing session for same (src, pgn) or an empty slot
                int slot = -1;
                for (int i = 0; i < N2K_FP_MAX_SESSIONS; i++) {
                    if (rx_sessions[i].active == N2K_FP_SESSION_ACTIVE) {
                        // this session is active, check if the received frame is a continuation of a previously started session
                        if (rx_sessions[i].source == src && rx_sessions[i].pgn == pgn) {
                            slot = i; // use this session, exit loop
                            break;
                        }
                    } else {
                        // this session is inactive, remember the index (incase we need to start a new session)
                        if (slot == -1) {
                            // remember this unused session. Continue scanning, there might be another that is already active
                            slot = i; 
                        }
                    }
                }
                if (slot == -1) {
                    // session table is full (we did not find an empty slot), can't store frame
                    r = N2K_CAN_ERR_SESSIONS;
                } else {
                    // free slot found; use it
                    pFPS = &rx_sessions[slot];
                    // inject data into our FastPacket session record
                    pFPS->active         = N2K_FP_SESSION_ACTIVE;
                    pFPS->pgn            = pgn;
                    pFPS->source         = src;
                    pFPS->seq_id         = seq_id;
                    pFPS->next_frame     = 1;
                    pFPS->total_len      = total_len;
                    pFPS->last_rx_ms     = now_ms;

                    // limit the copy to maximum 6 bytes, starting from byte# 2 (makes 8 bytes)
                    uint8_t copy_len = (total_len < 6) ? total_len : 6; 
                    memcpy(pFPS->buffer, &frame->data[2], copy_len);
                    pFPS->bytes_received = copy_len; // first frame, set it to the start value

                    // Check if message fit entirely in Frame 0 (<= 6 bytes)
                    if (pFPS->bytes_received >= pFPS->total_len) {
                        // this must be a single packet frame, build out_msg and signal caller that a (single frame) message is ready
                        // normally we are only supposed to be in this routine when the PGN is a 'FastPacket' PGN, and we still get
                        // here with a 'SinglePacket' message. Some PGN's are sometimes 'SinglePacket', sometimes 'MultiPacket' messages.
                        // Note that we copy only the 'payload portion' of the CAN frame (6 bytes), a 'real' SP message has 7 bytes data.
                        out_msg->pgn         = pgn;
                        out_msg->source      = src;
                        out_msg->destination = dst;
                        out_msg->priority    = prio;
                        out_msg->length      = pFPS->total_len;
                        memcpy(out_msg->data, pFPS->buffer, pFPS->total_len);
                        pFPS->active = N2K_FP_SESSION_INACTIVE; // data was copied, release session (in session table)
                        r = N2K_CAN_SF_READY; // out_msg has data, tell user to collect NMEA 2000 message
                    } else {
                        // frame is 1st of multiple frames (FastPacket); NMEA message not ready yet; wait for subsequent frames
                        r = N2K_CAN_MF_SESSION;
                    }
                }
            }
        } else {
            // Case B: Continuation frame (frame_idx > 0)
            for (int i = 0; i < N2K_FP_MAX_SESSIONS; i++) {
                // scan session table for a matching previous received frame
                pFPS = &rx_sessions[i];
                if ((pFPS->active == N2K_FP_SESSION_ACTIVE) && (pFPS->source == src) && (pFPS->pgn == pgn) && (pFPS->seq_id == seq_id)) {
                    if (frame_idx != pFPS->next_frame) {
                        // Out-of-order or missed frame: abort sequence; release session; no data
                        pFPS->active = N2K_FP_SESSION_INACTIVE;
                        r = N2K_CAN_MF_OUTOFSEQ;
                    } else {
                        // found the session where this received frame is part of
                        uint8_t remaining = pFPS->total_len - pFPS->bytes_received;
                        uint8_t copy_len  = (remaining < 7) ? remaining : 7;    // no more than 7 data bytes in a continuation frame
                        // copy data from received frame into session table, increment data indexes/counters
                        memcpy(&pFPS->buffer[pFPS->bytes_received], &frame->data[1], copy_len);
                        pFPS->bytes_received += copy_len;
                        pFPS->next_frame++;
                        pFPS->last_rx_ms = now_ms;
                        // check if this frame was the last one to make it complete
                        if (pFPS->bytes_received >= pFPS->total_len) {
                            out_msg->pgn         = pgn;
                            out_msg->source      = src;
                            out_msg->destination = dst;
                            out_msg->priority    = prio;
                            out_msg->length      = pFPS->total_len;
                            memcpy(out_msg->data, pFPS->buffer, pFPS->total_len);
                            pFPS->active = N2K_FP_SESSION_INACTIVE; // release record in session table
                            r = N2K_CAN_MF_READY; // tell user to collect NMEA message
                            break; // stop scanning sessions
                        } else {
                            r = N2K_CAN_MF_ADDED; // more to come
                        }
                    }
                } else {
                    r = N2K_CAN_MF_NOTFOUND; // active session not found
                }
            }
            // when we fall though (without hitting a matching entry in the session table) something
            // went wrong with the bookkeeping. We must have missed the first frame of this N2K message,
            // messages could be out-of-order, whatever. Just drop the frame.
        }
    }
    return(r);
}

// === NMEA TRANSMITTING - Split Outgoing Message into CAN Frames

/**
 * Splits a full N2kMessage into 8-byte Fast Packet CAN frames and passes
 * each frame to your hardware transmit callback.
 */
typedef bool (*CanTxCallback)(struct can_frame *frame);

bool n2k_send_fast_packet(const N2kMessage *msg, CanTxCallback tx_func) {
    if (msg->length == 0 || msg->length > N2K_FP_MAX_BYTES || !tx_func) {
        return false;
    }

    uint32_t can_id = pack_can_id(msg->priority, msg->pgn, msg->source, msg->destination);
    uint8_t  seq    = tx_seq_counter;
    tx_seq_counter  = (tx_seq_counter + 1) & 0x07; // Sequence counter wraps 0..7

    struct can_frame frame;
    frame.can_id = can_id;
    frame.len = 8;

    // Frame 0: [Seq|0], [Total Length], [6 bytes data...]
    memset(frame.data, 0xFF, 8); // Pad unused bytes with 0xFF
    frame.data[0] = (seq << 4) | 0x00;
    frame.data[1] = msg->length;

    uint8_t offset   = 0;
    uint8_t copy_len = (msg->length < 6) ? msg->length : 6;
    memcpy(&frame.data[2], msg->data, copy_len);
    offset += copy_len;

    if (!tx_func(&frame)) return false;

    // Frames 1..N: [Seq|FrameIdx], [7 bytes data...]
    uint8_t frame_idx = 1;
    while (offset < msg->length) {
        memset(frame.data, 0xFF, 8);
        frame.data[0] = (seq << 4) | (frame_idx & 0x0F);

        uint8_t rem = msg->length - offset;
        copy_len    = (rem < 7) ? rem : 7;
        memcpy(&frame.data[1], &msg->data[offset], copy_len);

        if (!tx_func(&frame)) return false;

        offset += copy_len;
        frame_idx++;
    }

    return(true);
}

// NMEA 2000 uses a CAN bus to communicate. A CAN bus frame can hold max 8 databytes. That is OK for simple messages,
// but for bigger NMEA 2000 that is not enough.
// This is solved by slicing the bigger message into smaller ones. These messages are called 'Fast Packets'.
// So we have to make a distinction between 'Fast Packets' (that need to be stiched together) and 'Normal Packets'
// that we can use directly.
// Similar we need, on outgoing messages, to be able to slice the bigger message into 'Fast Packets'. Realize that
// due to the nature of our application, we do not transmit 'big' NMES 2000 messages.

// Returns true if the given PGN uses the NMEA 2000 Fast Packet protocol.
bool n2k_is_fast_packet_pgn(uint32_t pgn) {
    bool r = false;
    if (pgn >= 130816 && pgn <= 131071) {
        r = true;       // proprietary B (PDU2) Fast Packet range: 130816 - 131071 (0x1FF00 - 0x1FFFF)
    } else {
        switch(pgn) {
            case 126208: // NMEA - Request / Command / Acknowledge Group Function
            case 126464: // PGN List (Transmit and Receive)
            case 126720: // Proprietary (Addressable / PDU1)
            case 126983: // Alert
            case 126984: // Alert Response
            case 126985: // Alert Text
            case 126986: // Alert Configuration
            case 126987: // Alert Threshold
            case 126988: // Alert Value
            case 126996: // Product Information
            case 126998: // Configuration Information
            case 127233: // Man Overboard Notification (MOB)
            case 127237: // Heading/Track Control
            case 127489: // Engine Parameters  : Dynamic
            case 127496: // Trip Parameters  : Vessel
            case 127497: // Trip Parameters  : Engine
            case 127498: // Engine Parameters  : Static
            case 127503: // AC Input Status
            case 127504: // AC Output Status
            case 127506: // DC Detailed Status
            case 127507: // Charger Status
            case 127509: // Inverter Status
            case 127510: // Charger Configuration Status
            case 127511: // Inverter Configuration Status
            case 127512: // AGS Configuration Status
            case 127513: // Battery Configuration Status
            case 127514: // AGS Status
            case 128275: // Distance Log
            case 128520: // Tracked Target Data
            case 129029: // GNSS Position Data
            case 129038: // AIS Class A Position Report
            case 129039: // AIS Class B Position Report
            case 129040: // AIS Class B Extended Position Report
            case 129041: // AIS Aids to Navigation (AtoN) Report
            case 129044: // Datumvoid unpack_J1939_NAME(uint32_t name, uint32_t *mc, uint32_t *un) {
            case 129045: // User Datum
            case 129284: // Navigation Data
            case 129285: // Navigation - Route/WP Information
            case 129301: // Time to/from Mark
            case 129302: // Bearing and Distance between two Marks
            case 129538: // GNSS Control Status
            case 129540: // GNSS Sats in View
            case 129541: // GPS Almanac Data
            case 129542: // GNSS Pseudorange Noise Statistics
            case 129545: // GNSS RAIM Output
            case 129547: // GNSS Pseudorange Error Statistics
            case 129549: // DGNSS Corrections
            case 129551: // GNSS Differential Correction Receiver Signal
            case 129556: // GLONASS Almanac Data
            case 129792: // AIS DGNSS Broadcast Binary Message
            case 129793: // AIS UTC and Date Report
            case 129794: // AIS Class A Static and Voyage Related Data
            case 129795: // AIS Addressed Binary Message
            case 129796: // AIS Acknowledge
            case 129797: // AIS Binary Broadcast Message
            case 129798: // AIS SAR Aircraft Position Report
            case 129800: // AIS UTC/Date Inquiry
            case 129801: // AIS Addressed Safety Related Message
            case 129802: // AIS Safety Related Broadcast Message
            case 129803: // AIS Interrogation
            case 129804: // AIS Assignment Mode Command
            case 129805: // AIS Data Link Management Message
            case 129806: // AIS Channel Management
            case 129807: // AIS Group Assignment
            case 129809: // AIS Class B Static Data Report  : Part A
            case 129810: // AIS Class B Static Data Report  : Part B
            case 130052: // Loran-C TD Data
            case 130053: // Loran-C Range Data
            case 130054: // Loran-C Signal Data
            case 130060: // Label
            case 130061: // Channel Source Configuration
            case 130064: // Route and WP Service - Database List
            case 130065: // Route and WP Service - Route List
            case 130066: // Route and WP Service - Route/WP-List Attributes
            case 130067: // Route and WP Service - Route - WP Name & Position
            case 130068: // Route and WP Service - Route - WP Name
            case 130069: // Route and WP Service - XTE Limit & Navigation Method
            case 130070: // Route and WP Service - WP Comment
            case 130071: // Route and WP Service - Route Comment
            case 130072: // Route and WP Service - Database Comment
            case 130073: // Route and WP Service - Radius of Turn
            case 130074: // Route and WP Service - WP List - WP Name & Position
            case 130320: // Tide Station Data
            case 130321: // Salinity Station Data
            case 130322: // Current Station Data
            case 130323: // Meteorological Station Data
            case 130324: // Moored Buoy Station Data
            case 130567: // Watermaker Input Setting and Status
            case 130576: // Small Craft Status
            case 130577: // Direction Data
            case 130578: // Vessel Speed Components
                r = true;
                break;
            default:
                r = false;
                break;
        }
    }
    return(r);
}

//
// Universal RX handler: call this for EVERY incoming 29-bit CAN frame.
// Automatically handles both 8-byte Single-Frame PGNs and Fast Packet PGNs.
// Returns true when `out_msg` contains a complete, ready-to-parse NMEA 2000 message.
//
bool n2k_process_rx_frame(struct can_frame *frame, uint32_t now_ms, N2kMessage *out_msg) {
    uint8_t prio, src, dst;
    uint32_t pgn;
    uint16_t x;
    bool r = false;

    unpack_can_id(frame->can_id, &prio, &pgn, &src, &dst);
    if (n2k_is_fast_packet_pgn(pgn)) {
        // Fast packet Multi-Frame PGN (1st packet 6 bytes, subsequent packets 7 bytes)
        x = n2k_receive_fast_packet(frame, now_ms, out_msg);
        switch(x) {
            case N2K_CAN_SF_READY:
            case N2K_CAN_MF_READY:
                // these 2 cases we have a N2K message ready
                r = true;
                break;
            default:
                // no message ready
                r = false;
                break;
        }
    } else {
        // Standard Single-Frame PGN (<= 8 bytes, no sequence/length header)
        if (frame->len > 8) {
            r = false;
        } else {
            out_msg->pgn = pgn;
            out_msg->source = src;
            out_msg->destination = dst;
            out_msg->priority = prio;
            out_msg->length = frame->len;
            memcpy(out_msg->data, frame->data, frame->len);
            r = true;
        }
    }
    return(r);
}

//
// Universal TX handler: automatically sends as Single-Frame or Fast Packet
// based on the PGN lookup table.
//
bool n2k_send_message(const N2kMessage *msg, CanTxCallback tx_func) {
    struct can_frame frame;
    bool r = false;

    if (tx_func) {
        // CallBack specified
        if (n2k_is_fast_packet_pgn(msg->pgn)) {
            // Fast Packet, send multiple CAN frames
            r = n2k_send_fast_packet(msg, tx_func);
        } else {
            // Standard Packet, send single frame
            if (msg->length > 8) {
                r = false; // CAN frame can not be more that 8 bytes
            } else {
                // build single frame
                frame.can_id = pack_can_id(msg->priority, msg->pgn, msg->source, msg->destination);
                frame.len = 8;
                memset(frame.data, 0xFF, 8);
                memcpy(frame.data, msg->data, msg->length);
                r = tx_func(&frame);
            }
        }
    } else {
        // CallBack not specified
        r = false;
    }
    return(r);
}

char *n2k_msgdump(char *asciibuffer, size_t a, N2kMessage *M) {
    const char szTemplate[] = "NMEA2000: PGN = %d, LEN= %d, DATA= ";
    // print the leader portion into target buffer
    snprintf(asciibuffer, a, szTemplate, M->pgn, M->length);
    // make the data portion into a workbuffer, we want 60 printed bytes maximum, but not more than that fits into our target buffers
    char szWork[60 * BYTE2ASCII_SPACED];
    byte2ascii(szWork, BGNET_MIN(a-strlen(asciibuffer), sizeof(szWork)), (unsigned char *)&M->data, M->length, BYTE2ASCII_SPACED);
    strcat(asciibuffer, szWork); // if i did my calculations right, it should fit.
    return(asciibuffer);
}

//============================== PGN handling
/* 60928 - Address Claim
 * byte 0-3     uint32  NAME            unique number (21 bits), manufacturer code (11 bits)
 * byte 4       uint8   Device Info     Instance Lower (3 bits, 0-7), Instance Upper (5 bits, 0-31)
 * byte 5       uint8   Device Function Specific Device Function (130= PC gateway)
 * byte 6       uint8   Device Class    reserved (bit 0, always 0), Device Class (bit 1-7, 25= internetwork, 60= navigation)
 * byte 7       uint8   Industry Group  System Instance ID (4 bits, 0-13, 0xE= error, 0xF= N/A), Industry Group (3 bits, 4= Marine Industry, 0= Glabal). Arbatryrt Address Control (1 bit, 0= No, 1= Yes)       
 */
static void parse_pgn_60928(BGNET_CTRL *pCtrl, N2kMessage *M, N2KCTRL *N2KC) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    CounterUp(&g_n2kdata.sys.j1939, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint32_t mc = 0, un = 0;
    uint8_t dil, diu, df, dc, si, ig, aac;

    uint32_t raw_NAME_LO = le32toh(n2k_u32(M->data[0], M->data[1], M->data[2], M->data[3]));
    uint32_t raw_NAME_HI = le32toh(n2k_u32(M->data[4], M->data[5], M->data[6], M->data[7]));

    switch (N2KC->J1939.negotiation_status) {
        case N2K_J1939_SEND:
            // we received a 60928 while negotiating an address, mus be a conflict and another device defending it's own address
            if (raw_NAME_LO == N2KC->J1939.NAME) {
                // someone send us a PGN 60928 to defend it's address. We have to go up
                N2KC->J1939.negotiation_status = N2K_J1939_ADDRESSUP;
            }
            break;
        default:
            // we receive a 60928 out of the blue. Some device is claiming a address, check if it duplicates ours
            if (raw_NAME_LO == N2KC->J1939.NAME) {
                // someone it trying to use our address; send a 60928 to defend our address
            } else {
                // no conflict, let it go
            }
            break;
    }

    unpack_J1939_NAME(raw_NAME_LO, &un, &mc);
    unpack_J1939_OTHER(raw_NAME_HI, &dil, &diu, &df, &dc, &si, &ig, &aac);

//#ifdef DEBUG
    log_debug("N2K 60928: received NAME_LO= 0x%X, manufacturer code= %d, unique number= %d", raw_NAME_LO, mc, un);
    log_debug("N2K 60928:          NAME_HI= 0x%X, dil= %d, diu= %d, df= %d, dc= %d, si= %d, ig= %d, aac= %d", raw_NAME_HI, dil, diu,df,dc,si, ig, aac);
    uint32_t raw1 = pack_J1939_NAME(un, mc);
    uint32_t raw2 = pack_J1939_OTHER(dil, diu, df, dc, si, ig, aac);
    log_debug("N2K 60928: received raw1=    0x%X", raw1);
    log_debug("N2K 60928:          raw2=    0x%X", raw2);
//#endif
}

/* 126992 - System Time UTC
 * byte 0       uint8   Sequence ID     to sync with other fast data (0xFF= not used)
 * byte 1       uint8   Reserved        usually 0xFF
 * byte 2-3     uint16  Date            days since 1970-01-01, 0xFFFF= unavailable
 * byte 4-7     uint32  Time            seconds past midnight (0.0001)
 */
static void parse_pgn_126992(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t days = ntohs(n2k_u16(M->data[3], M->data[2])); // days since 1970-01-01
    uint32_t seconds = ntohl(n2k_u32(M->data[7], M->data[6], M->data[5], M->data[4])); // seconds since midnight * 1000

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
static void parse_pgn_126993(BGNET_CTRL *pCtrl) {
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
static void parse_pgn_127245(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    int16_t order_raw = (int16_t)le16toh(n2k_u16(M->data[2], M->data[3]));
    double order_rad  = order_raw * 1e-4;  /* devide by 1000 to get rads */

    int16_t rudder_raw = (int16_t)le16toh(n2k_u16(M->data[4], M->data[5]));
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
    log_debug("N2K 127245: instance %d, Order/Dir= %x, Order/Pos= %d, Actual/Pos %d [deg]", M->data[0], (M->data[1] & 0x03), (int)BGNET_RAD2DEG(order_rad), (int)BGNET_RAD2DEG(rudder_rad));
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
static void parse_pgn_127250(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    u_int16_t compass_raw = ntohs(n2k_i16(M->data[2], M->data[1])); // heading, magnetic, range 0-2PI rad, 0-359 Deg
    int16_t deviation_raw = (int16_t)ntohs(n2k_i16(M->data[4], M->data[3])); // deviation, range -PI-+PI, -180/+180 Deg
    int16_t variation_raw = (int16_t)ntohs(n2k_i16(M->data[6], M->data[5])); // deviation, range -PI-+PI, -180/+180 Deg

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
static void parse_pgn_128259(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t stw_raw = ntohs(n2k_u16(M->data[2], M->data[1]));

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
static void parse_pgn_128267(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint32_t depth_raw  = ntohl(n2k_u32(M->data[4], M->data[3], M->data[2], M->data[1]));
    uint16_t offset_raw = ntohs(n2k_u16(M->data[6], M->data[5]));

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
static void parse_pgn_129025(BGNET_CTRL *pCtrl, N2kMessage *M) {
    bool r = false;

    // we have 2 NMEA2000 messages that sends position data. This one we assume to be the 'backup',
    // because the other one (129029) gives us more data.
    // But incase the 129029 is not being received, i want to use this one.
    // I realise that in backup mode, we limit our update to once every 3 seconds, but that is OK for me.
    switch(g_n2kdata.pos.lat.source) {
        case BGN_SOURCE_NMEA:
            if ((pCtrl->BGNET.SERVICE.SystemTime.value.tTime - g_n2kdata.pos.lat.Counter.tTimestamp) > 3) {
                r = true; // value was not written in the last 3 seconds, so we do it
            } else {
                r = false; // value was written in the last 3 seconds, do not write it yet
            }
            break;
        default:
            r = true;  // was not written from the NMEA interface
            break;
    }
    if (r) {
        CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

        int32_t lat_raw = (int32_t)ntohl(n2k_u32(M->data[3], M->data[2], M->data[1], M->data[0]));
        int32_t lon_raw = (int32_t)ntohl(n2k_u32(M->data[7], M->data[6], M->data[5], M->data[4]));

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
}

/* 129026 - COG & SOG, Rapid Update
 * byte 0       uint8   Sequence ID (to sync with other fast data)
 * byte 1       uint8   0xD0            COG reference (0= True)
 *                      0x3F            Reserved, typically set to 0x3F
 * byte 2-3     uint16  COG             Course Over Ground (0.0001 radian)
 * byte 4-5     uint16  SOG             Speed Over Ground (0.01 m/s)
 * byte 6-7     uint16  Reserved        Usually set to 0xFFFF
 */
static void parse_pgn_129026(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t cog_raw = ntohs(n2k_u16(M->data[3], M->data[2])); /* 0.0001 radians */
    uint16_t sog_raw = ntohs(n2k_u16(M->data[5], M->data[4])); /* 0.01 m/s */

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
static void parse_pgn_129029(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint16_t day_raw = ntohs(n2k_u16(M->data[2], M->data[1]));
    uint32_t sec_raw = ntohl(n2k_u32(M->data[6], M->data[5], M->data[4], M->data[3]));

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

    int64_t lat_raw = (int64_t)le64toh(n2k_u64(M->data[7], M->data[8], M->data[9], M->data[10], M->data[11], M->data[12], M->data[13], M->data[14]));
    int64_t lon_raw = (int64_t)le64toh(n2k_u64(M->data[15], M->data[16], M->data[17], M->data[18], M->data[19], M->data[20], M->data[21], M->data[22]));

    if (lat_raw == 0x7FFFFFFFFFFFFFFF || lon_raw == 0x7FFFFFFFFFFFFFFF) {
        // no data do not update
    } else {

        double lat = lat_raw * 1e-16;
        double lon = lon_raw * 1e-16;

        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.lat.value.dValue = lat;
        g_n2kdata.pos.lat.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.lat.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

        g_n2kdata.pos.lon.value.dValue = lon;
        g_n2kdata.pos.lon.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.lon.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);

#ifdef DEBUG
            log_debug("N2K 129029: lat=%.7f lon=%.7f", lat, lon);
#endif
    }

    int64_t alt_raw = (int64_t)le64toh(n2k_u64(M->data[23], M->data[24], M->data[25], M->data[26], M->data[27], M->data[28], M->data[29], M->data[30]));

    if (alt_raw == 0x7FFFFFFFFFFFFFFF) {
        // no data do not update
    } else {
        double alt = alt_raw * 1e-6;
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.alt.value.dValue = alt;
        g_n2kdata.pos.alt.source = BGN_SOURCE_NMEA;
        CounterUp(&g_n2kdata.pos.alt.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
        pthread_mutex_unlock(&g_data_mutex);
#ifdef DEBUG
        log_debug("N2K 129029: ALT=%.4f M (0x%X), Type= 0x%02X, Integrety= 0x%02X, SVs= 0x%02X, #= 0x%02X", alt, alt_raw, M->data[31], M->data[32], M->data[33], M->data[42]);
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
static void parse_pgn_129283(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    int32_t xte_raw = (int32_t)ntohl(n2k_u32(M->data[5], M->data[4], M->data[3], M->data[2]));

    if (xte_raw == 0x7FFF) {
        // no data do not update
    } else {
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
static void parse_pgn_129284(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint32_t wpd_raw = ntohl(n2k_u32(M->data[4], M->data[3], M->data[2], M->data[1]));
    uint8_t ref_raw = M->data[5];
    uint16_t wpb_raw = ntohs(n2k_u16(M->data[15], M->data[14]));
    uint32_t wpoid_raw = ntohl(n2k_u32(M->data[19], M->data[18], M->data[17], M->data[16]));
    uint32_t wpdid_raw = ntohl(n2k_u32(M->data[23], M->data[22], M->data[21], M->data[20]));

    // our navigation only works with TRUE courses & distances
    switch (ref_raw & 0x03) {
        case 0: // True
            pthread_mutex_lock(&g_data_mutex);
            if (wpd_raw == 0xFFFFFFFF) {
                // no data do not update
            } else {
                double wpd = BGNET_M2NM(wpd_raw * 1e-2);
                g_n2kdata.pos.wpd.value.dValue = wpd;
                g_n2kdata.pos.wpd.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.pos.wpd.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
            }
            if (wpb_raw == 0xFFFF) {
                // no data do not update
            } else {
                double wpb = BGNET_RAD2DEG(wpb_raw * 1e-4);
                g_n2kdata.pos.wpb.value.dValue = wpb;
                g_n2kdata.pos.wpb.source = BGN_SOURCE_NMEA;
            }

            // NMEA 2000 transmits a "Waypoint Number" (in range from 0x00000000-0xFFFFFFFF). NMEA 0183 and BGNET uses ASCII characters;
            // In the 'storage' object we have a limit of 12 characters, including the terminating NULL.
            // With the % function we isolate the right-most 11 chracters from the NMEA 2000 message, so what we receive it in range of
            // 00000000000-99999999999 that we convert to a ASCII string (of 11 characters max).
            // In NMEA 0183 there is no hard length limit, other than the maximum number of bytes in the whole sentence. Using up to 11
            // characters seems reasonable. A WPID usually appears 2x in a NMEA 0183 sentence.
            // In BGNET, when a NMEA sentence is received by PILOT, PILOT can only use 4 characters. It uses the last 4 characters and
            // strips away the leading portion. BGNET protocol only has room for 4 characters in the channel.
            // My advise: do not overplay your hand by using large WPID's. Using too much characters will bite you.
            // In practice, from the WPID you can tell if it came from NMEA 2000 of NMEA 0183, if it has non-numerical characters it's
            // from NMEA 0183.

            if (wpoid_raw == 0xFFFFFFFF) {
                // no data do not update
            } else {
                // ORIGIN Waypoint is not used in BGNET, we include it here for completeness
                snprintf(g_n2kdata.pos.wpoid.value.cString, sizeof(g_n2kdata.pos.wpoid.value.cString), "%011ld", (wpoid_raw%100000000000));
                g_n2kdata.pos.wpoid.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.pos.wpoid.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
            }
            if (wpdid_raw == 0xFFFFFFFF) {
                // no data do not update
            } else {
                // DESTINATION Waypoint is only send to BGNET via NMEA 0183 to PILOT; it is PILOT that will transmit the channel on the BGNET
                snprintf(g_n2kdata.pos.wpdid.value.cString, sizeof(g_n2kdata.pos.wpdid.value.cString), "%011ld", (wpdid_raw%100000000000));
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
static void parse_pgn_130306(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint8_t ref      = M->data[0] & 0x07;
    uint16_t speed_r = ntohs(n2k_u16(M->data[2], M->data[1]));
    uint16_t angle_r = ntohs(n2k_u16(M->data[4], M->data[3]));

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
#ifdef DEBUG
        log_debug("N2K 130306: ref=%u speed=%.2f m/s angle=%.4f rad", ref, speed, angle);
#endif
    }
}
/* 130316 - Temperature data (in Kelvin)
 * byte 0       SID             Sequence ID to group 'fast packages'
 * byte 1       Instance        Unique ID for sensor (if you have multiple sensors of the same source)
 * byte 2       Source          Source (0= Seawater, 1= Outside Air, 4= Engineroom, 5= Exhaustgas
 * byte 3-6     Measurement     long interger (1=0.001K)
 * byte 7       Setpoint        reseved (0xFF) or used by thermostat
 */
static void parse_pgn_130316(BGNET_CTRL *pCtrl, N2kMessage *M) {
    CounterUp(&g_n2kdata.sys.pgn, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);

    uint8_t source           = M->data[2] & 0x07;
    uint32_t temperature_raw = ntohl(n2k_u32(M->data[6], M->data[5], M->data[4], M->data[3]));

    if (temperature_raw == 0xFFFFFFFF) {
        // no data do not update
    } else {
        double temperature = BGNET_K2C(temperature_raw * 1e-4);
        switch (source) {
            case 0: // seawater
                pthread_mutex_lock(&g_data_mutex);
                g_n2kdata.boat.seatemp.value.dValue = temperature;
                g_n2kdata.boat.seatemp.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.boat.seatemp.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                pthread_mutex_unlock(&g_data_mutex);
#ifdef DEBUG
                log_debug("N2K 130316: Temperature: source= seawater, Measurement= %.1f DegC", temperature);
#endif
                break;
            case 1: // outside air
                pthread_mutex_lock(&g_data_mutex);
                g_n2kdata.wind.airtemp.value.dValue = temperature;
                g_n2kdata.wind.airtemp.source = BGN_SOURCE_NMEA;
                CounterUp(&g_n2kdata.wind.airtemp.Counter, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                pthread_mutex_unlock(&g_data_mutex);
#ifdef DEBUG
                log_debug("N2K 130316: Temperature: source= outside air, Measurement= %.1f DegC", temperature);
#endif
                break;
            default:
                log_error("N2K 130316: Temperature: source= 0x%02X unknown, Measurement= %.1f DegC", source, temperature);
                break;
        }
    }
}

N2KCTRL   n2kctrl;

void n2k_address_init(N2KCTRL *N2KC) {
    N2KC->J1939.address = 57; // preferred address
    N2KC->J1939.addressincrement = 0;
    N2KC->J1939.negotiation_status = N2K_J1939_INIT;
    N2KC->J1939.now_ms = 0;
}

// this callback function is used to send each frame to the CANbus
bool n2k_write_frame(struct can_frame *frame) {
    bool r = false;
    if (frame == NULL) {
        // return false
    } else {
        //int w = write(can_socket, frame, sizeof(*frame));
        //r = (w == frame->len);
    }
    return(r); // true= everything was written, false= otherwise
}

bool n2k_address_negotiation(BGNET_CTRL *pCtrl, N2KCTRL *N2KC, uint32_t now_ms) {
    bool r = false;
    uint32_t uniquenumber, manufacturercode, raw;
    uint8_t dil, diu, df, dc, si, ig, aac;
    N2kMessage NMEA2000_Tx;
    switch(N2KC->J1939.negotiation_status) {
        case N2K_J1939_ERROR:
            // upon error we park the handshake here
            break;
        case N2K_J1939_INIT:
            // create and send 'address claim' (PGN 60928)
            NMEA2000_Tx.pgn = 60928;
            NMEA2000_Tx.source = N2KC->J1939.address + N2KC->J1939.addressincrement;
            NMEA2000_Tx.destination = 0xFF; // broadcast
            NMEA2000_Tx.priority = 6;

            uniquenumber = 1957; // number must be unique (in combination with the manufacturer code)
            manufacturercode = 2047; // 2047= Not in list, 135= Airmar, 144= Mercury, 174= Volvo Penta, 229= Garmin, 381= B&G, 1851= Raymarine, 1855= Furuno)
            N2KC->J1939.NAME = pack_J1939_NAME(uniquenumber, manufacturercode);
            memcpy(&NMEA2000_Tx.data[0], &N2KC->J1939.NAME, sizeof(N2KC->J1939.NAME));  // bytes 0-3 (4 bytes)

            dil = 7;
            diu = 31;
            df = 255;
            dc = 127;
            si = 13;
            ig = 7; // 0-7 0=Global, 3= Construction, 4= Marine Industry, 5=Industrial
            aac = 1;
            raw = pack_J1939_OTHER(dil, diu, df, dc, si, ig, aac);
            memcpy(&NMEA2000_Tx.data[4], &raw, sizeof(raw));  // bytes 4-7 (4 bytes)

            NMEA2000_Tx.length = 8; // bytes 0-7, 8 bytes data

            // send the NMEA2000 message, wait (at least 250msec) for other stations to respond
            // no conflic -> no reply, safe to use address
            // conflict -> compare NAME payload (manufacturer code, unique number, deviceclass, etc) 64 bit, lower number wins
            //          - existing system has lower NAME, transmits PGN 60928 with that source address to defend it's existing claim;
            //            the newcomer must pick another address and try again
            //          - existing system has higher NAME, starts PGN 60928 adress negotiations with a new address
            //          - if the loser of the address is not self-configurable (aac is 0), it transmits a PGN 60928 with adrress 0xFE (can not claim
            //            source address) and stops transmitting. 

            if (n2k_send_message(&NMEA2000_Tx, n2k_write_frame)) {
                // set timeout for stations to respons
                N2KC->J1939.now_ms = now_ms;
                // reset j1939 receive counter
                CounterInit(&g_n2kdata.sys.j1939, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                N2KC->J1939.negotiation_status = N2K_J1939_SEND;
            } else {
                log_error("could not send J1939 handshake");
                N2KC->J1939.negotiation_status = N2K_J1939_ERROR; // exit procedure
            }
            break;
        case N2K_J1939_SEND:
            // wait for expiration
            if ((now_ms - N2KC->J1939.now_ms) > 1000) {
                if (g_n2kdata.sys.j1939.iCounter == 0) {
                    // no PGN 60928 was received, no objection to use this address
                } else {
                    // PGN 60928
                }

            } else {
                // give all stations some time to reply. 
            }
            break;
        case N2K_J1939_READY:
            r = true;
            break;
        default:
            // do nothing
            break;        
    }
    return(r);
}

// ========================================== worker thread

void *nmea2000_thread(void *arg)
{
    BGNET_CTRL *pCtrl = (BGNET_CTRL *)arg;

    struct ifreq ifr;

    // we read the CAN bus non-blocking
    int sock = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (sock < 0) {
        log_error("CAN socket: %s", strerror(errno));
        return NULL;
    }

    // clear read buffer, initialize with configured device/interface and open it
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", &pCtrl->pCfg->nmea2000.can_interface[0]);
    if (ioctl(sock, SIOCGIFINDEX, &ifr) < 0) {
        log_error("CAN ioctl: %s", strerror(errno));
        close(sock);
        return NULL;
    }

    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        log_error("CAN bind: %s", strerror(errno));
        close(sock);
        return NULL;
    } else {

#ifdef CBTEST
        CB *cb1;
        cb1 = CB_alloc(1024, 16);
        CB_init(cb1);
        char ascbuf[2028];
        strcpy(ascbuf, "hello world");
        CB_push(cb1, (uint8_t *)(ascbuf), strlen(ascbuf), pCtrl->BGNET.tTimestamp, CB_PUSHPOP_QUEUE);
        CB_dump(ascbuf, sizeof(ascbuf), cb1, CB_DUMPTYPE_HEADERANDDATA);
        log_info("CB_dump: %s", &ascbuf);
        CB_free(cb1);
#endif
        log_info("CAN bus: listening on %s for NMEA2000 messages", &pCtrl->pCfg->nmea2000.can_interface[0]);

        // warning: there are different types of frames, the sort ones (can_frame) and the big ones (canfd_frame)
        // we might receive big ones, so do not use the small one
        struct can_frame can_frame;

        N2kMessage NMEA2000_Rx;

        n2k_address_init(&n2kctrl);

        uint32_t now_ms;
        struct timespec tTS;

        int i;
        for (i=0; i<N2K_FP_MAX_SESSIONS; i++) {
            rx_sessions[i].active = N2K_FP_SESSION_INACTIVE; // initialize activity flag
        }

        while (g_running) {
            // get current msec time
             clock_gettime(CLOCK_REALTIME, &tTS);
             now_ms = (tTS.tv_sec * 1e3) + (tTS.tv_nsec * 1e-6);  // go from seconds to msec (*1000) and from nanoseconds to msec (*1/1000000)

            // read from CANbus
            int n = read(sock, &can_frame, sizeof(can_frame));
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
                        if (n2k_process_rx_frame(&can_frame, now_ms, &NMEA2000_Rx)) {
#ifdef DEBUG
                            char asciibuffer[100 + N2K_FP_MAX_BYTES * BYTE2ASCII_SPACED];
                            log_debug("%s", n2k_msgdump(asciibuffer, sizeof(asciibuffer), &NMEA2000_Rx));
#endif
                            // NMEA2000 message received (single frame or multi-frame complete)
                            CounterUp(&g_n2kdata.sys.nmea2000, pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
                            switch(NMEA2000_Rx.pgn) {
                                case 60928: parse_pgn_60928(pCtrl, &NMEA2000_Rx, &n2kctrl); break;   // J1939 address negotiation
                                case 126992: parse_pgn_126992(pCtrl, &NMEA2000_Rx); break;   // system time
                                case 126993: parse_pgn_126993(pCtrl); break;                 // heartbeat, no data
                                case 127245: parse_pgn_127245(pCtrl, &NMEA2000_Rx); break;   // Rudder position and Commands
                                case 127250: parse_pgn_127250(pCtrl, &NMEA2000_Rx); break;   // Compass and Deviation
                                case 128259: parse_pgn_128259(pCtrl, &NMEA2000_Rx); break;   // Speed - STW
                                case 128267: parse_pgn_128267(pCtrl, &NMEA2000_Rx); break;   // Depth
                                case 129025: parse_pgn_129025(pCtrl, &NMEA2000_Rx); break;   // GPS - LAT/LON (can not be handled by NETWORK devices, used for NMEA0183 output)
                                case 129026: parse_pgn_129026(pCtrl, &NMEA2000_Rx); break;   // GPS - COG/SOG (only SOG handled by NETWORK, others also used for NMEA0183 output)
                                case 129029: parse_pgn_129029(pCtrl, &NMEA2000_Rx); break;   // GNSS - DATE/TIME/LON/LAT/ALT (can not be handled by NETWORK devices, used for NMEA0183 output)
                                case 129283: parse_pgn_129283(pCtrl, &NMEA2000_Rx); break;   // XTE
                                case 129284: parse_pgn_129284(pCtrl, &NMEA2000_Rx); break;   // NAV data
                                case 130306: parse_pgn_130306(pCtrl, &NMEA2000_Rx); break;   // Wind - AWS/AWA/TWS/TWA
                                case 130316: parse_pgn_130316(pCtrl, &NMEA2000_Rx); break;   // Temperature (seawater, air)
                                // the default should never be encountered
                                default: log_error("NMEA2000: NMEA Frame not handled, PGN %d", NMEA2000_Rx.pgn); break;
                            }
                        } else {
                            // CAN frame received, No NMEA 2000 message ready for processing
                        }
                    }
                } else {
                    // no data received from device , time to write (if anything waiting)
                    if (n2k_address_negotiation(pCtrl, &n2kctrl, now_ms)) {
                        // address negotiation complete. If anything waiting, send it
                    } else {
                        // address negotiation not complete yet. Wait for negotiations to finish
                    }
                }
            }
            usleep(MSEC10);
        }
    }
    close(sock);

    log_info("NMEA2000: thread exiting");
    return NULL;
}
