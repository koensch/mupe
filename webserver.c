#define _GNU_SOURCE

#include "webserver.h"
#include "app_state.h"
#include "logger.h"
#include "bgnetio.h"
#include "nmea0183.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <cjson/cJSON.h>
#include <openssl/sha.h>
#include <stdint.h>
#include <stdlib.h>
#include <pthread.h>
#include <errno.h>
#include <stdbool.h>
#include <ctype.h>
#include <openssl/evp.h>
#include <openssl/buffer.h>
#include <fcntl.h>
#include <math.h>

#define MAX_WS_CLIENTS 10

static int ws_clients[MAX_WS_CLIENTS];
static pthread_mutex_t ws_mutex = PTHREAD_MUTEX_INITIALIZER;

static void ws_add_client(int fd)
{
    pthread_mutex_lock(&ws_mutex);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (ws_clients[i] == 0) {
            ws_clients[i] = fd;
            break;
        }
    }
    pthread_mutex_unlock(&ws_mutex);
}

char* strSource(char* buffer, size_t nSource) {
    char cSOURCE[8][8] = {"NONE","API","BGNET","NMEA","SIGNALK","MIXED","ACP","???"};
    if (nSource > 8) {
        strcpy(buffer, cSOURCE[0]);
    } else {
        strcpy(buffer, cSOURCE[nSource]);
    }
    return(buffer);
}

// appears to be not used
//static void ws_remove_client(int fd)
//{
//    pthread_mutex_lock(&ws_mutex);
//    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
//        if (ws_clients[i] == fd) {
//            ws_clients[i] = 0;
//            break;
//        }
//    }
//    pthread_mutex_unlock(&ws_mutex);
//}

static void ws_broadcast_text(const char *msg)
{
    uint8_t header[10];
    size_t len = strlen(msg);
    size_t hlen = 0;

    header[0] = 0x81; // FIN + text
    if (len <= 125) {
        header[1] = (uint8_t)len;
        hlen = 2;
    } else if (len <= 65535) {
        header[1] = 126;
        header[2] = (len >> 8) & 0xFF;
        header[3] = len & 0xFF;
        hlen = 4;
    } else {
        // not expected here
        return;
    }

    pthread_mutex_lock(&ws_mutex);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        int fd = ws_clients[i];
        if (fd > 0) {
            if (send(fd, header, hlen, 0) < 0 ||
                send(fd, msg, len, 0) < 0) {
                // drop on error
                close(fd);
                ws_clients[i] = 0;
            }
        }
    }
    pthread_mutex_unlock(&ws_mutex);
}

/* Base64 + SHA1 for WebSocket accept key */

static char *base64_encode(const unsigned char *input, int length)
{
    BIO *bmem = NULL, *b64 = NULL;
    BUF_MEM *bptr;

    b64 = BIO_new(BIO_f_base64());
    BIO_set_flags(b64, BIO_FLAGS_BASE64_NO_NL);
    bmem = BIO_new(BIO_s_mem());
    b64 = BIO_push(b64, bmem);
    BIO_write(b64, input, length);
    BIO_flush(b64);
    BIO_get_mem_ptr(b64, &bptr);

    char *buff = malloc(bptr->length + 1);
    memcpy(buff, bptr->data, bptr->length);
    buff[bptr->length] = 0;

    BIO_free_all(b64);
    return buff;
}

static int handle_ws_handshake(int client_fd, const char *req)
{
    const char *key_hdr = "Sec-WebSocket-Key:";
    const char *p = strcasestr(req, key_hdr);
    if (!p) return -1;

    p += strlen(key_hdr);
    while (*p == ' ') p++;
    char key[128];
    int i = 0;
    while (*p && *p != '\r' && *p != '\n' && i < (int)sizeof(key)-1) {
        key[i++] = *p++;
    }
    key[i] = BGNET_ASC_NULL;

    const char *guid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    char concat[256];
    snprintf(concat, sizeof(concat), "%s%s", key, guid);

    unsigned char sha[SHA_DIGEST_LENGTH];
    SHA1((unsigned char *)concat, strlen(concat), sha);

    char *accept = base64_encode(sha, SHA_DIGEST_LENGTH);

    char resp[512];
    snprintf(resp, sizeof(resp),
             "HTTP/1.1 101 Switching Protocols\r\n"
             "Upgrade: websocket\r\n"
             "Connection: Upgrade\r\n"
             "Sec-WebSocket-Accept: %s\r\n\r\n",
             accept);

    free(accept);

    if (send(client_fd, resp, strlen(resp), 0) < 0)
        return -1;

    ws_add_client(client_fd);
    log_info("webserver: WebSocket client connected");
    return 0;
}

// to read data via API interface, use 'curl':
// curl http://localhost:8080/api/state
// this returns the most recent received and transmitted fastnet message
static void handle_api_state(int client_fd)
{
    unsigned char fastnet_dataRx[BGNET_RXTXRAW_SIZE];
    unsigned char fastnet_dataTx[BGNET_RXTXRAW_SIZE];
    // the ASCII representation of the frame takes 2x the size of the binary original
    char asciibufRx[BGNET_RXTXRAW_SIZE*2], asciibufTx[BGNET_RXTXRAW_SIZE*2];

    // lock source, copy data
    pthread_mutex_lock(&g_data_mutex);
    memcpy(fastnet_dataRx, g_last_fastnet_dataRx, sizeof(fastnet_dataRx));
    memcpy(fastnet_dataTx, g_last_fastnet_dataTx, sizeof(fastnet_dataRx));
    pthread_mutex_unlock(&g_data_mutex);

    // convert Rx/Tx data to human readable format (haven't checked if the bytes are really a BGNET frame)
    CommandToAscii(asciibufRx, sizeof(asciibufRx), (FRAME_H *)fastnet_dataRx);
    CommandToAscii(asciibufTx, sizeof(asciibufTx), (FRAME_H *)fastnet_dataTx);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "FastnetDataRx", asciibufRx);
    cJSON_AddStringToObject(root, "FastnetDataTx", asciibufTx);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    if (!json) {
        const char *err = "HTTP/1.1 500 Internal Server Error\r\n\r\n";
        send(client_fd, err, strlen(err), 0);
        return;
    }

    char header[256];
    snprintf(header, sizeof(header),
             "HTTP/1.1 200 OK\r\n"
             "Content-Type: application/json\r\n"
             "Content-Length: %zu\r\n\r\n",
             strlen(json));

    send(client_fd, header, strlen(header), 0);
    send(client_fd, json, strlen(json), 0);
    free(json);
}

// to read data via API interface, use 'curl':
// curl http://localhost:8080/api/signalk
// this returns the most recent received signalk message
static void handle_api_signalk(int client_fd)
{
    char delta[1024];

    pthread_mutex_lock(&g_data_mutex);
    snprintf(delta, sizeof(delta), "%s", g_last_signalk_delta);
    pthread_mutex_unlock(&g_data_mutex);

    cJSON *root = cJSON_Parse(delta[0] ? delta : "{}");
    if (!root) root = cJSON_CreateObject();

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    char header[256];
    snprintf(header, sizeof(header),
             "HTTP/1.1 200 OK\r\n"
             "Content-Type: application/json\r\n"
             "Content-Length: %zu\r\n\r\n",
             strlen(json));

    send(client_fd, header, strlen(header), 0);
    send(client_fd, json, strlen(json), 0);
    free(json);
}

// to send data via API interface, use 'curl':
// curl --data "{datastring}" http://localhost:8080/api/update
// where {json} is like:
//  {\"depth\":15.6}
// good result returns "OK"
static void handle_api_update(BGNET_CTRL* pCtrl, int client_fd, const char *body)
{
    time_t t;
    cJSON *root = cJSON_Parse(body);

    // obtain timestamp value
    time(&t);

    if (!root) {
        const char *err = "HTTP/1.1 400 Bad Request\r\n\r\n";
        send(client_fd, err, strlen(err), 0);
        return;
    }

    //log_debug("webserver: api_update: %s", body);

    // System
    cJSON *test      = cJSON_GetObjectItem(root, "test");      // for testing purposes
    cJSON *reset     = cJSON_GetObjectItem(root, "reset");     // performs a software reset of the service (clear & initilalize memory structures)
    cJSON *log       = cJSON_GetObjectItem(root, "log");       // set log level (none, error, warn, info, debug)
    // NETWORK TIME information
    cJSON *datetime  = cJSON_GetObjectItem(root, "datetime");  // datetime, format 1999-12-31 23:59:59
    // GPS information
    cJSON *latitude  = cJSON_GetObjectItem(root, "latitude");  // lattitude +=North of equator, -=South of equator
    cJSON *longitude = cJSON_GetObjectItem(root, "longitude"); // longitude +=East of prime meridian, -=West of prime meridian
    cJSON *altitude  = cJSON_GetObjectItem(root, "altitude");  // altitude [M], 0=boat, +=airplane, -=submarine
    cJSON *cog       = cJSON_GetObjectItem(root, "cog");       // course over ground [degree] (0-359)
    cJSON *sog       = cJSON_GetObjectItem(root, "sog");       // speed over ground [m/s]
    cJSON *xte       = cJSON_GetObjectItem(root, "xte");       // Cross Track Error [NM]
    cJSON *wpoid     = cJSON_GetObjectItem(root, "wpoid");     // WP ID [text]
    cJSON *wpdid     = cJSON_GetObjectItem(root, "wpdid");     // WP ID [text]
    cJSON *wpb       = cJSON_GetObjectItem(root, "wpb");       // WP Bearing [DegM]
    cJSON *wpd       = cJSON_GetObjectItem(root, "wpd");       // WP Distance [NM]
    // boat measured parameters
    cJSON *stw       = cJSON_GetObjectItem(root, "stw");       // speed through water [M/S] (boatspeed)
    cJSON *depth     = cJSON_GetObjectItem(root, "depth");     // water depth below transducer [M]
    cJSON *seatemp   = cJSON_GetObjectItem(root, "seatemp");   // temperature of seawater [degree C]
    cJSON *rudder    = cJSON_GetObjectItem(root, "rudder");    // rudder angle sensor [radian], -Pi/+Pi (equals to -180/+180)
    cJSON *compass   = cJSON_GetObjectItem(root, "compass");   // compass reading [degree] (0-359, magnetic)
    cJSON *timer     = cJSON_GetObjectItem(root, "timer");     // timer value in seconds (+= count down, -=count up)
    // wind measured parameters
    cJSON *twa       = cJSON_GetObjectItem(root, "twa");       // True Wind Angle [degree] (-180/+180, derived from SOG, COG and AWA)
    cJSON *tws       = cJSON_GetObjectItem(root, "tws");       // True Wind Speed [M/S] (derived from SOG, COG and AWS)
    cJSON *awa       = cJSON_GetObjectItem(root, "awa");       // Appearant Wind Angle [degree] (-180/+180, measured by masttop sensor)
    cJSON *aws       = cJSON_GetObjectItem(root, "aws");       // Appearent Wind Speed [M/S] (measured by masttop sensor)
    cJSON *airtemp   = cJSON_GetObjectItem(root, "airtemp");   // temperature of air [degree C]
    cJSON *baro      = cJSON_GetObjectItem(root, "baro");      // barometric airpressure [mbar]
    cJSON *vmg       = cJSON_GetObjectItem(root, "vmg");       // Velocity Made Good, derived from wind angle and boatspeed
    // pilot/trip parameters
    cJSON *cts       = cJSON_GetObjectItem(root, "cts");       // Course To Steer (0-359)
    cJSON *triplog   = cJSON_GetObjectItem(root, "triplog");   // triplog, distance covered [M]
    // autopilot remote control
    cJSON *ap_state  = cJSON_GetObjectItem(root, "ap_state");  // "auto" or "off"
    cJSON *ap_mode   = cJSON_GetObjectItem(root, "ap_mode");   // "comp", "nav" or "vane"
    cJSON *ap_js     = cJSON_GetObjectItem(root, "ap_js");     // "on" or "off"
    // network
    cJSON *lights    = cJSON_GetObjectItem(root, "lights");    // set lights (0,3,2 or 1)
    cJSON *frame     = cJSON_GetObjectItem(root, "frame");     // transmits a self-created frame on the network
    cJSON *nav       = cJSON_GetObjectItem(root, "nav");       // enable/disable NAV message (from PILOT NMEA input)
    // alarms
    cJSON *alarmon   = cJSON_GetObjectItem(root, "alarmon");    // set alarm ON (WA, OC, SHAL, DEEP, ANCH)
    cJSON *alarmoff  = cJSON_GetObjectItem(root, "alarmoff");   // set alarm OFF (WA, OC, SHAL, DEEP, ANCH)
    cJSON *wa        = cJSON_GetObjectItem(root, "wa");         // triggers WA alarm
    cJSON *oc        = cJSON_GetObjectItem(root, "oc");         // triggers OC alarm
 
    // System

    // curl --data "{\"test\":0}" http://localhost:8080/api/update
    if (test) {
        pthread_mutex_lock(&g_data_mutex); 
        if ((test->valueint < 0) | (test->valueint > 9)) {
            // no action
        } else {
            pCtrl->BGNET.iTest = test->valueint;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"reset\":\"IKnowWhatIDo\"}" http://localhost:8080/api/update
    if (reset) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(reset->valuestring, "IKnowWhatIDo") == 0) {
            bgnet_initialize_reset(pCtrl);
            log_info("Initialisation request via API");
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"log\":\"error\"}" http://localhost:8080/api/update
    if (log) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.cfg.log_level.value.nByte = log_level(log->valuestring);
        g_n2kdata.cfg.log_level.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.cfg.log_level.Counter, t);
        log_info("LogLevel set to '%s' via API (%d)", log->valuestring, g_n2kdata.cfg.log_level.value.nByte);
        pthread_mutex_unlock(&g_data_mutex);
    }

    // datetime information

    // curl --data "{\"datetime\":\"1999-12-31 23:59:59\"}" http://localhost:8080/api/update
    if (datetime) {
        struct tm tm_val = {0};
        if (strptime(datetime->valuestring, BGNET_DATETIME_FMT, &tm_val) == NULL) {
            // parse failed
        } else {
            pthread_mutex_lock(&g_data_mutex);
            g_n2kdata.boat.datetime.value.tTime = mktime(&tm_val);
            g_n2kdata.boat.datetime.source = BGN_SOURCE_API;
            CounterUp(&g_n2kdata.boat.datetime.Counter, t);
            pthread_mutex_unlock(&g_data_mutex);
        }
    } 

    // position information, usually from GPS

    if (latitude) {
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.lat.value.dValue = latitude->valuedouble;
        g_n2kdata.pos.lat.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.lat.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    } 
    if (longitude) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pos.lon.value.dValue = longitude->valuedouble;
        g_n2kdata.pos.lon.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.lon.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (altitude) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pos.alt.value.dValue = altitude->valuedouble;
        g_n2kdata.pos.alt.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.alt.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (cog) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pos.cog.value.dValue = cog->valuedouble;
        g_n2kdata.pos.cog.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.cog.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"sog\":6.2}" http://localhost:8080/api/update
    if (sog) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pos.sog.value.dValue = sog->valuedouble;
        g_n2kdata.pos.sog.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.sog.Counter, t);
        switch (pCtrl->BGNET.PILOT.NMEA.VTG.SOG.source) {
            case BGN_SOURCE_BGNET:
            case BGN_SOURCE_NMEA:
                break;
            default:
                pCtrl->BGNET.PILOT.NMEA.VTG.SOG.value.dValue = sog->valuedouble;
                pCtrl->BGNET.PILOT.NMEA.VTG.SOG.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.PILOT.NMEA.VTG.SOG.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"xte\":-0.34}" http://localhost:8080/api/update
    if (xte) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pos.xte.value.dValue = xte->valuedouble;
        g_n2kdata.pos.xte.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.xte.Counter, t);
        switch (pCtrl->BGNET.PILOT.NMEA.RMB.XTE.source) {
            case BGN_SOURCE_BGNET:
            case BGN_SOURCE_NMEA:
                break;
            default:
                pCtrl->BGNET.PILOT.NMEA.RMB.XTE.value.dValue = xte->valuedouble;
                pCtrl->BGNET.PILOT.NMEA.RMB.XTE.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.PILOT.NMEA.RMB.XTE.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"wpoid\":\"WP01\"}" http://localhost:8080/api/update
    if (wpoid) {
        pthread_mutex_lock(&g_data_mutex); 
        bgnet_safecopy(g_n2kdata.pos.wpoid.value.cString, wpoid->valuestring);
        g_n2kdata.pos.wpoid.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.wpoid.Counter, t);
        switch (pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.source) {
            case BGN_SOURCE_BGNET:
            case BGN_SOURCE_NMEA:
                break;
            default:
                bgnet_safecopy(pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.value.cString, wpoid->valuestring);
                pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"wpdid\":\"WP02\"}" http://localhost:8080/api/update
    if (wpdid) {
        pthread_mutex_lock(&g_data_mutex); 
        bgnet_safecopy(g_n2kdata.pos.wpdid.value.cString, wpdid->valuestring);
        g_n2kdata.pos.wpdid.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.wpdid.Counter, t);
        switch (pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.source) {
            case BGN_SOURCE_BGNET:
            case BGN_SOURCE_NMEA:
                break;
            default:
                bgnet_safecopy(pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.value.cString, wpdid->valuestring);
                pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"wpb\":053.8}" http://localhost:8080/api/update
    if (wpb) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pos.wpb.value.dValue = wpb->valuedouble;
        g_n2kdata.pos.wpb.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.wpb.Counter, t);
        switch (pCtrl->BGNET.PILOT.NMEA.RMB.WPB.source) {
            case BGN_SOURCE_BGNET:
            case BGN_SOURCE_NMEA:
                break;
            default:
                pCtrl->BGNET.PILOT.NMEA.RMB.WPB.value.dValue = wpb->valuedouble;
                pCtrl->BGNET.PILOT.NMEA.RMB.WPB.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.PILOT.NMEA.RMB.WPB.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"wpd\":6.54}" http://localhost:8080/api/update
    if (wpd) {
        pthread_mutex_lock(&g_data_mutex);
        g_n2kdata.pos.wpd.value.dValue = wpd->valuedouble;
        g_n2kdata.pos.wpd.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pos.wpd.Counter, t);
        switch (pCtrl->BGNET.PILOT.NMEA.RMB.WPD.source) {
            case BGN_SOURCE_BGNET:
            case BGN_SOURCE_NMEA:
                break;
            default:
                pCtrl->BGNET.PILOT.NMEA.RMB.WPD.value.dValue = wpd->valuedouble;
                pCtrl->BGNET.PILOT.NMEA.RMB.WPD.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.PILOT.NMEA.RMB.WPD.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }

    // boat information from instruments onboard

    if (stw) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.boat.stw.value.dValue = stw->valuedouble;
        g_n2kdata.boat.stw.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.boat.stw.Counter, t);
        switch (pCtrl->BGNET.SPEED.STW.source) {
            case BGN_SOURCE_BGNET:
                break;
            default:
                pCtrl->BGNET.SPEED.STW.value.dValue = stw->valuedouble;
                pCtrl->BGNET.SPEED.STW.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.SPEED.STW.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (depth) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.boat.depth.value.dValue = depth->valuedouble;
        g_n2kdata.boat.depth.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.boat.depth.Counter, t);
        switch (pCtrl->BGNET.DEPTH.Depth.source) {
            case BGN_SOURCE_BGNET:
                break;
            default:
                // assume that API value is calibrated depth
                pCtrl->BGNET.DEPTH.Depth.value.dValue = depth->valuedouble;
                pCtrl->BGNET.DEPTH.Depth.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.DEPTH.Depth.Counter, t);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (seatemp) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.boat.seatemp.value.dValue = seatemp->valuedouble;
        g_n2kdata.boat.seatemp.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.boat.seatemp.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (rudder) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.boat.rudderpos.value.dValue = rudder->valuedouble;
        g_n2kdata.boat.rudderpos.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.boat.rudderpos.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"compass\":123.4}" http://localhost:8080/api/update
    // enter compass reading 0-359 DegM (other Compass values are derived from there)
    if (compass) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.boat.compass.value.dValue = fmod(compass->valuedouble, 360.0);
        g_n2kdata.boat.compass.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.boat.compass.Counter, t);
        pCtrl->BGNET.ACP.CompassM.value.nLong = BGNET_DTOIROUND0(g_n2kdata.boat.compass.value.dValue);
        pCtrl->BGNET.ACP.CompassM.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.ACP.CompassM.Counter, t);
        pCtrl->BGNET.ACP.CompassT.value.nLong = BGNET_DTOIROUND0(fmod(g_n2kdata.boat.compass.value.dValue + 9.0, 360.0));
        pCtrl->BGNET.ACP.CompassT.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.ACP.CompassT.Counter, t);
        pCtrl->BGNET.ACP.CompassRaw.value.nLong = BGNET_DTOIROUND0((g_n2kdata.boat.compass.value.dValue * USHRT_MAX)/360);
        pCtrl->BGNET.ACP.CompassRaw.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.ACP.CompassRaw.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"timer\":-60}" http://localhost:8080/api/update
    // timervalue set in minutes (+ is count up, -=count down)
    if (timer) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.boat.timer.value.nLong = timer->valueint;
        g_n2kdata.boat.timer.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.boat.timer.Counter, t);
        pCtrl->BGNET.SPEED.TIMER.value.tTime = pCtrl->BGNET.SERVICE.SystemTime.value.tTime - (timer->valueint * 60);
        pCtrl->BGNET.SPEED.TIMER.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.SPEED.TIMER.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }

    // wind information from masttop sensor

    if (twa) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.wind.twa.value.dValue = twa->valuedouble;
        g_n2kdata.wind.twa.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.wind.twa.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (tws) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.wind.tws.value.dValue = tws->valuedouble;
        g_n2kdata.wind.tws.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.wind.tws.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"awa\":123}" http://localhost:8080/api/update
    if (awa) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.wind.awa.value.dValue = awa->valuedouble;
        g_n2kdata.wind.awa.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.wind.awa.Counter, t);
        pCtrl->BGNET.WIND.AWA.value.nLong = BGNET_DTOIROUND0(awa->valuedouble);
        pCtrl->BGNET.WIND.AWA.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.WIND.AWA.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (aws) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.wind.aws.value.dValue = aws->valuedouble;
        g_n2kdata.wind.aws.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.wind.aws.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (airtemp) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.wind.airtemp.value.dValue = airtemp->valuedouble;
        g_n2kdata.wind.airtemp.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.wind.airtemp.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (baro) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.wind.baro.value.dValue = baro->valuedouble;
        g_n2kdata.wind.baro.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.wind.baro.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"vmg\":6.54}" http://localhost:8080/api/update
    if (vmg) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.wind.vmg.value.dValue = vmg->valuedouble;
        g_n2kdata.wind.vmg.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.wind.vmg.Counter, t);
        pCtrl->BGNET.WIND.VMG.value.nLong = BGNET_DTOIROUND0(vmg->valuedouble);
        pCtrl->BGNET.WIND.VMG.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.WIND.VMG.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }

    // PILOT navigation information

    // curl --data "{\"cts\":128.9}" http://localhost:8080/api/update
    if (cts) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pilot.cts.value.dValue = cts->valuedouble;
        g_n2kdata.pilot.cts.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pilot.cts.Counter, t);
        pCtrl->BGNET.ACP.CTS.value.nLong = BGNET_DTOIROUND0(cts->valuedouble);
        pCtrl->BGNET.ACP.CTS.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.ACP.CTS.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"triplog\":294.6}" http://localhost:8080/api/update
    if (triplog) {
        pthread_mutex_lock(&g_data_mutex); 
        g_n2kdata.pilot.triplog.value.dValue = triplog->valuedouble;
        g_n2kdata.pilot.triplog.source = BGN_SOURCE_API;
        CounterUp(&g_n2kdata.pilot.triplog.Counter, t);
        pCtrl->BGNET.SPEED.TripLogNM.value.dValue = triplog->valuedouble * BGNET_DIVISOR_TRIPLOG;
        pCtrl->BGNET.SPEED.TripLogNM.source = BGN_SOURCE_API;
        CounterUp(&pCtrl->BGNET.SPEED.TripLogNM.Counter, t);
        pthread_mutex_unlock(&g_data_mutex);
    }

    // PILOT control

    // curl --data "{\"ap_state\":\"off\"}" http://localhost:8080/api/update
    // curl --data "{\"ap_state\":\"auto\"}" http://localhost:8080/api/update
    if (ap_state) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(ap_state->valuestring, "auto") == 0) {
            pCtrl->BGNET.ACP.STATE.value.nByte = (pCtrl->BGNET.ACP.STATE.value.nByte & ~BGN_AP_MODE1_MASK_STATE) | (BGN_AP_MODE1_AUTO & BGN_AP_MODE1_MASK_STATE); // set AUTO/COMPASS state
            pCtrl->BGNET.ACP.STATE.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.STATE.Counter, t);
        } else if (strcmp(ap_state->valuestring, "off") == 0) {
            pCtrl->BGNET.ACP.STATE.value.nByte = (pCtrl->BGNET.ACP.STATE.value.nByte & ~BGN_AP_MODE1_MASK_STATE) | (BGN_AP_MODE1_STBY & BGN_AP_MODE1_MASK_STATE); // set STBY state
            pCtrl->BGNET.ACP.STATE.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.STATE.Counter, t);
        } else {
            if (strlen(ap_state->valuestring) == 2) {
                pCtrl->BGNET.ACP.STATE.value.nByte = ((hex2bin(ap_state->valuestring[0]) & 0x0F) << 4) | (hex2bin(ap_state->valuestring[1]) & 0x0F);
                pCtrl->BGNET.ACP.STATE.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.ACP.STATE.Counter, t);
            }
            // nothing to do
        }        
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"ap_mode\":\"nav\"}" http://localhost:8080/api/update
    // curl --data "{\"ap_mode\":\"vane\"}" http://localhost:8080/api/update
    // curl --data "{\"ap_mode\":\"comp\"}" http://localhost:8080/api/update
    if (ap_mode) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(ap_mode->valuestring, "comp") == 0) {
            pCtrl->BGNET.ACP.MODE.value.nByte = (pCtrl->BGNET.ACP.MODE.value.nByte & ~BGN_AP_MODE2_MASK_MODE) | BGN_AP_MODE2_COMP; // set COMP pattern
            pCtrl->BGNET.ACP.MODE.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.MODE.Counter, t); 
        } else if (strcmp(ap_mode->valuestring, "nav") == 0) {
            pCtrl->BGNET.ACP.MODE.value.nByte = (pCtrl->BGNET.ACP.MODE.value.nByte & ~BGN_AP_MODE2_MASK_MODE) | BGN_AP_MODE2_NAV; // set NAV pattern
            pCtrl->BGNET.ACP.MODE.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.MODE.Counter, t);
        } else if (strcmp(ap_mode->valuestring, "vane") == 0) {
            pCtrl->BGNET.ACP.MODE.value.nByte = (pCtrl->BGNET.ACP.MODE.value.nByte & ~BGN_AP_MODE2_MASK_MODE) | BGN_AP_MODE2_VANE; // set VANE pattern
            pCtrl->BGNET.ACP.MODE.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.MODE.Counter, t);
        } else {
            if (strlen(ap_mode->valuestring) == 2) {
                pCtrl->BGNET.ACP.MODE.value.nByte = ((hex2bin(ap_mode->valuestring[0]) & 0x0F) << 4) | (hex2bin(ap_mode->valuestring[1]) & 0x0F);
                pCtrl->BGNET.ACP.MODE.source = BGN_SOURCE_API;
                CounterUp(&pCtrl->BGNET.ACP.MODE.Counter, t);
            }
            // nothing to do
        }        
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"ap_js\":\"on\"}" http://localhost:8080/api/update
    // curl --data "{\"ap_js\":\"off\"}" http://localhost:8080/api/update
    if (ap_js) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(ap_js->valuestring, "on") == 0) {
            pCtrl->BGNET.ACP.Joystick.value.nByte = BGN_JOYSTICK_ON;
            pCtrl->BGNET.ACP.Joystick.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.Joystick.Counter, t);
            pCtrl->BGNET.ACP.STATE.value.nByte = (pCtrl->BGNET.ACP.STATE.value.nByte & ~BGN_AP_MODE1_MASK_STATE) | (BGN_AP_MODE1_STBY & BGN_AP_MODE1_MASK_STATE); // set STBY
            pCtrl->BGNET.ACP.STATE.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.STATE.Counter, t);
            pCtrl->BGNET.ACP.MODE.value.nByte = (pCtrl->BGNET.ACP.MODE.value.nByte & ~BGN_AP_MODE2_MASK_MODE) | BGN_AP_MODE2_COMP; // set COMP pattern
            pCtrl->BGNET.ACP.MODE.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.MODE.Counter, t); 
        } else if (strcmp(ap_js->valuestring, "off") == 0) {
            pCtrl->BGNET.ACP.Joystick.value.nByte = BGN_JOYSTICK_OFF;
            pCtrl->BGNET.ACP.Joystick.source = BGN_SOURCE_API;
            CounterUp(&pCtrl->BGNET.ACP.Joystick.Counter, t);
        } else {
            // nothing to do
        }        
        pthread_mutex_unlock(&g_data_mutex);
    }

    // NETWORK control

    // curl --data "{\"lights\":{0|3|2|1}}" http://localhost:8080/api/update
    FRAME_H FTx, FRx;
    unsigned char payload[BGNET_FRAME_PAYLOAD_MAX];
    int16_t r;
    size_t len_msg;
    if (lights) {
        pthread_mutex_lock(&g_data_mutex); 
        switch (lights->valueint) {
            case 0:
            case 3:
            case 2:
            case 1:
                payload[0] = lights->valueint;
                len_msg = bgnet_encode_frame(&FTx, BGNET_TYPE_ALL, BGNET_TYPE_MUPE_ACP, BGNET_CMD_C9_BACKLIGHT, payload, 1);
                // register command send
                memcpy(pCtrl->CMD[BGNET_CMD_C9_BACKLIGHT].Tx.ucFrame, &FTx, len_msg);
                CounterUp(&pCtrl->CMD[BGNET_CMD_C9_BACKLIGHT].CounterTx, t);
                memcpy(pCtrl->DEV[FTx.FROM].Tx.ucFrame, &FTx, len_msg);
                CounterUp(&pCtrl->DEV[FTx.FROM].CounterTx, t);
                // put it for transmission
                // we are already locked  pthread_mutex_lock(&g_data_mutex);
                memcpy(&g_last_fastnet_dataTx[g_fastnet_data_lenTx], &FTx, len_msg); // put output message in write buffer
                g_fastnet_data_lenTx = g_fastnet_data_lenTx + len_msg; // increment byte counter in TX buffer
                // we are already locked  pthread_mutex_unlock(&g_data_mutex);
                break;
        }
        pthread_mutex_unlock(&g_data_mutex);
    }

    // curl --data "{\"frame\":\"FF0001C9000300\"}" http://localhost:8080/api/update
    // transmits a self-created frame to the network. The frame's checksums are generated by the
    // interface upon output. Just put a placeholder "00" (or whatever) formatted characters.
    // This example sets the LIGHTS to 3. With this command you can also make "specific lights" command
    // (switch on/off the lights on a specific node) which is not possible with the BGN 'LIGHTS' button.

    // via the API, you can also send a CMD to the ACP, example to simulate the AUTO key pressed on PILOT:
    // curl --data "{\"frame\":\"00 50 05 D3 D8 0E B5 01 00 01 E6\"}" http://localhost:8080/api/update
    // to simulate the POWERUP of a WIND module:
    // curl --data "{\"frame\":\"FF 70 00 0A 87\"}" http://localhost:8080/api/update
    // to simulate data from WIND:
    // curl --data "{\"frame\":\"FF 70 20 01 70 8D 48 00 78 50 88 04 05 4E 88 00 00 51 01 00 64 52 08 00 00 57 88 05 D7 59 01 00 89 7F 88 FD 59 9B\"}" http://localhost:8080/api/update
    // The rest i will leave up to your imagination
    if (frame) {
        pthread_mutex_lock(&g_data_mutex); 
        // convert the received ascii/hex bytes as a binary frame, check the validity (do not support subframes)
        r = ascii2frame(&FRx, frame->valuestring, NULL);
        if (r > 0) {
            // convert received frame FRx into a transmit frame FTx with calculated checksums
            len_msg = bgnet_encode_frame(&FTx, FRx.TO, FRx.FROM, FRx.CMD, FRx.payload, FRx.PL);
            // register command send
            memcpy(pCtrl->CMD[FTx.CMD].Tx.ucFrame, &FTx, len_msg);
            CounterUp(&pCtrl->CMD[FTx.CMD].CounterTx, t);
            memcpy(pCtrl->DEV[FTx.FROM].Tx.ucFrame, &FTx, len_msg);
            CounterUp(&pCtrl->DEV[FTx.FROM].CounterTx, t);
            switch (FTx.CMD) {
                case BGNET_CMD_01_DATA:
                    register_DATA_frame(pCtrl, &FTx);
                    break;
            }
            // put it for transmission
            // we are already locked  pthread_mutex_lock(&g_data_mutex);
            memcpy(&g_last_fastnet_dataTx[g_fastnet_data_lenTx], &FTx, len_msg); // put output message in write buffer
            g_fastnet_data_lenTx = g_fastnet_data_lenTx + len_msg; // increment byte counter in TX buffer
            // we are already locked  pthread_mutex_unlock(&g_data_mutex);
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"nav\":\"50\"}" http://localhost:8080/api/update
    // curl --data "{\"nav\":\"00\"}" http://localhost:8080/api/update
    // enable (50-5F) the transmission of navigation channels with the source address of the PILOT
    // disable the transmission by entering and other number than a valid PILOT addres
    if (nav) {
        uint16_t bTmp;
        pthread_mutex_lock(&g_data_mutex); 
        if (strlen(nav->valuestring) == 2) {
            bTmp = BGNET_BYTES2WORD(nav->valuestring[0], nav->valuestring[1]);
            switch (bTmp) {
                case BGNET_TYPE_NETPILOT:
                    // enable
                    pCtrl->BGNET.PILOT.ucNAV_SIM = bTmp;
                    break;
                default:
                    // disable
                    pCtrl->BGNET.PILOT.ucNAV_SIM = 0x00;
                    break;
            }
        }
        pthread_mutex_unlock(&g_data_mutex);
    }

    // ALARMS

    // curl --data "{\"alarmon\":\"DEEP\"}" http://localhost:8080/api/update
    // curl --data "{\"alarmoff\":\"DEEP\"}" http://localhost:8080/api/update
    // set/reset the alarm: WA (Watch Alarm), OC (Off-Course), SHAL (Shallow Alarm), DEEP (Deep Alarm), ANCH (Anchor Alarm))
    // note: the nodes have a different behaviour:
    //  DATA = beeping stops when BEEP bit is off (when alarm channel is still transmitted), but alarm text is no longer displayed
    //  QUAD = as DATA, but does not display alarm text
    //  PILOT = beeping continues as long as alarm channel is transmitted, also when the BEEP bit is off
    if (alarmon) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(alarmon->valuestring, "WA") == 0) {
            ALARM_On(&pCtrl->BGNET.ACP.ALARM.WA, t);
        } else if ((strcmp(alarmon->valuestring, "OC") == 0)) {
            ALARM_On(&pCtrl->BGNET.ACP.ALARM.OC, t);
        } else if ((strcmp(alarmon->valuestring, "SHAL") == 0)) {
            ALARM_On(&pCtrl->BGNET.DEPTH.ALARM.SHAL, t);
        } else if ((strcmp(alarmon->valuestring, "DEEP") == 0)) {
            ALARM_On(&pCtrl->BGNET.DEPTH.ALARM.DEEP, t);
        } else if ((strcmp(alarmon->valuestring, "ANCH") == 0)) {
            ALARM_On(&pCtrl->BGNET.DEPTH.ALARM.ANCH, t);
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    if (alarmoff) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(alarmoff->valuestring, "WA") == 0) {
            ALARM_Off(&pCtrl->BGNET.ACP.ALARM.WA);
        } else if ((strcmp(alarmoff->valuestring, "OC") == 0)) {
            ALARM_Off(&pCtrl->BGNET.ACP.ALARM.OC);
        } else if ((strcmp(alarmoff->valuestring, "SHAL") == 0)) {
            ALARM_Off(&pCtrl->BGNET.DEPTH.ALARM.SHAL);
        } else if ((strcmp(alarmoff->valuestring, "DEEP") == 0)) {
            ALARM_Off(&pCtrl->BGNET.DEPTH.ALARM.DEEP);
        } else if ((strcmp(alarmoff->valuestring, "ANCH") == 0)) {
            ALARM_Off(&pCtrl->BGNET.DEPTH.ALARM.ANCH);
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"wa\":\"on\"}" http://localhost:8080/api/update
    if (wa) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(wa->valuestring, "on") == 0) {
            pCtrl->BGNET.ACP.SETUP.WA_STAT.value.nByte = 1;
        } else if ((strcmp(wa->valuestring, "off") == 0)) {
            pCtrl->BGNET.ACP.SETUP.WA_STAT.value.nByte = 0;
        } else {
            r = wa->valueint;
            if (r < 1) {
                pCtrl->BGNET.ACP.SETUP.WA_STAT.value.nByte = 0;
            } else if (r < 360) {
                pCtrl->BGNET.ACP.SETUP.WA_STAT.value.nByte = 1;
                pCtrl->BGNET.ACP.SETUP.WA_MIN.value.nLong = r;
            }
        }
        pthread_mutex_unlock(&g_data_mutex);
    }
    // curl --data "{\"wa\":\"on\"}" http://localhost:8080/api/update
    if (oc) {
        pthread_mutex_lock(&g_data_mutex); 
        if (strcmp(oc->valuestring, "on") == 0) {
            pCtrl->BGNET.ACP.SETUP.OC_STAT.value.nByte = 1;
        } else if ((strcmp(oc->valuestring, "off") == 0)) {
            pCtrl->BGNET.ACP.SETUP.OC_STAT.value.nByte = 0;
        } else {
            r = oc->valueint;
            if (r < 1) {
                pCtrl->BGNET.ACP.SETUP.OC_STAT.value.nByte = 0;
            } else if (r < 99) {
                pCtrl->BGNET.ACP.SETUP.OC_STAT.value.nByte = 1;
                pCtrl->BGNET.ACP.SETUP.OC_DEG.value.nLong = r;
            }
        }
        pthread_mutex_unlock(&g_data_mutex);
    }

    cJSON_Delete(root);

    const char *ok = "HTTP/1.1 200 OK\r\n\r\n";
    send(client_fd, ok, strlen(ok), 0);
}

static char* html_head(BGNET_CTRL *pCtrl, char *Buffer, size_t MaxBuf) {
    char strMeta[128];
    const char *cHead =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/html\r\n\r\n"
        "<!DOCTYPE html>\r\n"
        "<html>\r\n"
            "<head>\r\n"
            "<meta name = \"viewport\" content=\"width = device-width, initial-scale=1.0\" />\r\n"
            "<meta name = \"format-detection\" content = \"telephone=no\" />\r\n"
            "%s"
            "<style>\r\n"
                "body, table, th, td {font-family: Verdana; font-size: 10px}\r\n"
                "h1 {font-family: Verdana; font-size: 17px; margin-left: 20px;}\r\n"
                "h2 {font-family: Verdana; font-size: 15px; margin-left: 20px;}\r\n"
                "h3 {font-family: Verdana; font-size: 13px; margin-left: 20px;}\r\n"
                "table {border-collapse: collapse; margin: 3px auto;}\r\n"
                "th, td {border:2px solid gray; padding: 3px; text-align: left;}\r\n"
            "</style>\r\n"
            "<title>%s</title>\r\n"
            "<link rel='shortcut icon' href='#' />\r\n"
            "</head>\r\n"
            "<body>\r\n";
    char *cMeta = "<meta http-equiv=\"refresh\" content=\"%d\">\r\n";

    if (pCtrl->pCfg->webserver.web_autorefresh < 0) {
        // option not enabled
        strcpy(strMeta, "");
    } else {
        // option selected, add update frequency
        snprintf(strMeta, sizeof(strMeta), cMeta, pCtrl->pCfg->webserver.web_autorefresh);
    }

    snprintf(Buffer, MaxBuf, cHead, strMeta, ApplicationName);
    return(Buffer);
}

static char* html_tail(char *Buffer, size_t MaxBuf) {
    const char *cTail =
        "</body>%s</html>\r\n";
    snprintf(Buffer, MaxBuf, cTail, "");
    return(Buffer);
}

static char* html_title(char *Buffer, size_t MaxBuf) {
    const char *cTitle =
        "<table><tr><th><a href='http://localhost:8080/'>Home</a></th><th><a href='http://localhost:8080/bgnet/'>Statistics Report</a></th><th>%s [UTC]</th></tr></table>"
        "<h1>%s</h1>\r\n";
    char asciibuffer[BGNET_DATETIME_FMT_SIZE];
    time_t t;
    struct tm* tm_info;
    time (&t);
    tm_info = gmtime(&t);
    strftime(asciibuffer, BGNET_DATETIME_FMT_SIZE, BGNET_DATETIME_FMT, tm_info);
    snprintf(Buffer, MaxBuf, cTitle, asciibuffer, ApplicationName);
    return(Buffer);
}

static char* html_help(char *Buffer, size_t MaxBuf, int iPort) {
    const char *cHelp =
        "<h2>Help</h2>"
        "<p>REST:</p>"
        "<ul>"
        "<li>GET /api/state</li>"
        "<li>GET /api/signalk</li>"
        "<li>POST /api/update</li>"
        "</ul>"
        "<p>WebSocket: ws://host:%d/ws</p>"
        "<p>for configuration parameters check file 'config.json'</p>\r\n";
    snprintf(Buffer, MaxBuf, cHelp, iPort);
    return(Buffer);
}

static char* html_interface_top(char *Buffer) {
    const char *cDevTop =
        "<h2>NETWORK Statistics</h2>"
        "<h3>Serial Interface</h3>"
        "<table>"
        "<tr><th colspan='3'>Communication Device</th><th colspan='5'>Service</th></tr>"
        "<tr><th>Port</th><th>Interface</th><th>Communication Parameters</th><th>Mode</th><th>Protocol</th><th>Watchdog</th><th>Node</th><th>Type</th></tr>\r\n";
    strcpy(Buffer, cDevTop);
    return(Buffer);
}
static char* html_interface_row(char *Buffer, BGNET_CTRL *pCtrl) {
    char cLine[512];
    char cWork[128];
    const char *cInfRowFastnet =
        "<tr><td>%s</td><td>RS232 (inverted Rx/Tx)</td><td>Baudrate: %d, Parity: %s, Databits: %d, Stopbits: %d</td><td>%s</td><td>%s</td><td>%s</td><td>0x%02X</td><td>%s</td></tr>\r\n";
    const char *cInfRowNMEA =
        "<tr><td>%s</td><td>RS232</td><td>Baudrate: %d, Parity: %s, Databits: %d, Stopbits: %d</td><td>writeonly</td><td>NMEA0183 (V1.5)</td><td></td><td>0x%02X</td><td>%s</td></tr>\r\n";
    snprintf(cLine, sizeof(cLine), cInfRowFastnet,
                                            pCtrl->pCfg->fastnet.port,
                                            pCtrl->pCfg->fastnet.baudrate,
                                            pCtrl->pCfg->fastnet.parity,
                                            pCtrl->pCfg->fastnet.databits,
                                            pCtrl->pCfg->fastnet.stopbits,
                                            pCtrl->pCfg->fastnet.mode,
                                            pCtrl->pCfg->fastnet.protocol,
                                            (pCtrl->BGNET.SERVICE.PILOTWD.value.nLong>0?"<text style='color:green;'><b>OK</b></text>":"<text style='color:red;'><b>FLUNK</b></text>"),
                                            BGNET_TYPE_MUPE_ACP,
                                            pCtrl->pDEVDT[bgnet_deviceindex(pCtrl, BGNET_TYPE_MUPE_ACP)].sProdName
                                        );
    strcpy(Buffer, cLine);
    if (pCtrl->pCfg->nmea0183.port1.enable == BGNET_NMEA0183_OFF) {
    } else {
        snprintf(cLine, sizeof(cLine), cInfRowNMEA,
                                            pCtrl->pCfg->nmea0183.port1.port,
                                            pCtrl->pCfg->nmea0183.baudrate,
                                            pCtrl->pCfg->nmea0183.parity,
                                            pCtrl->pCfg->nmea0183.databits,
                                            pCtrl->pCfg->nmea0183.stopbits,
                                            pCtrl->pCfg->nmea0183.port1.enable,
                                            bgnet_nmea0183_sentences(cWork, pCtrl->pCfg->nmea0183.port1.enable)
                                        );

        strcat(Buffer, cLine);
    }
    if (pCtrl->pCfg->nmea0183.port2.enable == BGNET_NMEA0183_OFF) {
    } else {
        snprintf(cLine, sizeof(cLine), cInfRowNMEA,
                                            pCtrl->pCfg->nmea0183.port2.port,
                                            pCtrl->pCfg->nmea0183.baudrate,
                                            pCtrl->pCfg->nmea0183.parity,
                                            pCtrl->pCfg->nmea0183.databits,
                                            pCtrl->pCfg->nmea0183.stopbits,
                                            pCtrl->pCfg->nmea0183.port2.enable,
                                            bgnet_nmea0183_sentences(cWork, pCtrl->pCfg->nmea0183.port2.enable)
                                        );

        strcat(Buffer, cLine);
    }
    
    return(Buffer);
}
static char* html_interface_end(char *Buffer) {
    const char *cInfEnd =
        "</table>\r\n";
    strcpy(Buffer, cInfEnd);
    return(Buffer);
}

static char* html_device_top(char *Buffer) {
    const char *cDevTop =
        "<h3>NETWORK nodes</h3>"
        "<table>"
        "<tr><th colspan='5'>Device</th><th colspan='5'>Rx (input FROM node)</th><th colspan='3'>Tx (output TO node)</th></tr>"
        "<tr><th>Node</th><th>Type</th><th>Enabled</th><th colspan='2'>PowerUp</th><th>Count</th><th>Sec</th><th>LastRaw</th><th>Error<br>Head</th><th>Error<br> Payload</th><th>Count</th><th>Sec</th><th>LastRaw</th></tr>\r\n";
    strcpy(Buffer, cDevTop);
    return(Buffer);
}

// this routine checks if a device has reveived or transmitted and data (i.e. is active)
// realise that initially (at startup) everything is 'InActive' and that only after some time you are
// safe to assess that a device is present/not present
// it return "TRUE/1" if inactive or "FALSE/0" when active
int bgnet_DeviceInactive(BGNET_CTRL *pCtrl, int DeviceAddress) {
    return ((pCtrl->DEV[DeviceAddress].CounterRx.iCounter < 1) & (pCtrl->DEV[DeviceAddress].CounterTx.iCounter < 1));
}

static char* html_device_row(char *Buffer, BGNET_CTRL *pCtrl) {
    int i, x;
    time_t t;
    char cLine[512], asciibufRx[BGN_CMD_ASCII], asciibufTx[BGN_CMD_ASCII];
    const char *cDevRow =
        "<tr %s><td>0x%02X</td><td>%s</td><td>%d</td><td>%d</td><td>%d</td><td>%d</td><td>%d</td><td>%s</td><td>%d</td><td>%d</td><td>%d</td><td>%d</td><td>%s</td></tr>\r\n";

    strcpy(cLine, "");
    strcpy(Buffer, "");
    time(&t);
    for (i=0; i<BGNET_DEVICE_MAX; i++) {
        if (bgnet_DeviceInactive(pCtrl, i)) {
        //if ((pCtrl->DEV[i].CounterRx.iCounter < 1) & (pCtrl->DEV[i].CounterTx.iCounter < 1)) {
            // it was never touched
        } else {
            x = bgnet_deviceindex(pCtrl, i);
            snprintf(cLine, sizeof(cLine), cDevRow,
                        ((pCtrl->DEV[i].source == BGN_SOURCE_BGNET)?"":"bgcolor='#dbdbdb'"),
                        i,
                        pCtrl->pDEVDT[x].sProdName,
                        pCtrl->pDEVDT[x].iEnable,
                        pCtrl->DEV[i].PowerUp_Seen.iCounter,
                        pCtrl->DEV[i].PowerUp_InitDone,
                        pCtrl->DEV[i].CounterRx.iCounter,
                        (t - pCtrl->DEV[i].CounterRx.tTimestamp),
                        CommandToAscii(asciibufRx, sizeof(asciibufRx), &pCtrl->DEV[i].Rx.FH),
                        pCtrl->DEV[i].iCSError_Header, 
                        pCtrl->DEV[i].iCSError_Frame,
                        pCtrl->DEV[i].CounterTx.iCounter,
                        (t - pCtrl->DEV[i].CounterTx.tTimestamp),
                        CommandToAscii(asciibufTx, sizeof(asciibufTx), &pCtrl->DEV[i].Tx.FH)
                    );
            strcat(Buffer, cLine);
        }
    }
    return(Buffer);
}
static char* html_device_end(char *Buffer) {
    const char *cDevEnd =
        "</table>\r\n";
    strcpy(Buffer, cDevEnd);
    return(Buffer);
}

static char* html_ACP_top(char *Buffer) {
    const char *cACPTop =
        "<h3>Service variables</h3>"
        "<table>"
        "<tr><th rowspan='2'>Parameter</th><th rowspan='2'>Nomenclature</th><th colspan='4'>Display</th></tr>"
        "<tr><th>Count</th><th>Sec</th><th>Source</th><th>Value</th></tr>\r\n";
    strcpy(Buffer, cACPTop);
    return(Buffer);
}
static char* html_ACP_row(char *Buffer, BGNET_CTRL *pCtrl) {
    char cLine[512];
    char cSource[32];
    time_t t, tR;
    struct tm * ptmInfo;
    char asciibuffer[BGNET_DATETIME_FMT_SIZE];
    // some variables have different datatypes, so we use different format specifiers
    const char *cACPRowSSDSS = "<tr><td>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%s</td></tr>\r\n";
    const char *cACPRowSSDSD = "<tr><td>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%d</td></tr>\r\n";
    const char *cACPRowSSDSX = "<tr><td>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>0x%02X</td></tr>\r\n";
    const char *cACPRowSSDSF = "<tr><td>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%.2f</td></tr>\r\n";

    strcpy(cLine, "");
    strcpy(Buffer, "");
    time(&t);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "CFG: LogLevel", "LogLevel [0=None, 1=Error, 2=Warn, 3=Info, 4=Debug]", g_n2kdata.cfg.log_level.Counter.iCounter, t-g_n2kdata.cfg.log_level.Counter.tTimestamp, strSource(cSource, g_n2kdata.cfg.log_level.source), g_n2kdata.cfg.log_level.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "CFG: AutoRefresh", "Client Page Refresh [-1=None, 0-30 seconds]", 0, 0, strSource(cSource, BGN_SOURCE_BLANK), pCtrl->pCfg->webserver.web_autorefresh);
    strcat(Buffer, cLine);

    ptmInfo = gmtime (&pCtrl->BGNET.tTimestamp);
    strftime(asciibuffer, sizeof(asciibuffer), BGNET_DATETIME_FMT, ptmInfo);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "ACP: Running since [UTC]", "Timestamp (set once at startup)", 1, t-pCtrl->BGNET.tTimestamp, strSource(cSource, BGN_SOURCE_ACP), asciibuffer);
    strcat(Buffer, cLine);
    ptmInfo = gmtime (&pCtrl->BGNET.SERVICE.SystemTime.value.tTime);
    strftime(asciibuffer, sizeof(asciibuffer), BGNET_DATETIME_FMT, ptmInfo);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "ACP: System Time [UTC]", "Timestamp (set every scan)", pCtrl->BGNET.SERVICE.SystemTime.Counter.iCounter, t-pCtrl->BGNET.SERVICE.SystemTime.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SERVICE.SystemTime.source), asciibuffer);
    strcat(Buffer, cLine);
    tR = pCtrl->BGNET.SERVICE.SystemTime.value.tTime - pCtrl->BGNET.tTimestamp;
    // realize that DOY number runs from 1 to 365, day 0 does not exist. Because we have 'time difference here' we would like to start
    // with DOY with 0, but the standard routines behave differently. I accept the situation that the DOY is starting with 1;
    ptmInfo = gmtime (&tR);
    strftime(asciibuffer, sizeof(asciibuffer), BGNET_RUNTIME_FMT, ptmInfo);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "ACP: Run Time", "Running Time (since startup)", 0, 0, strSource(cSource, BGN_SOURCE_ACP), asciibuffer);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSX, "ACP: ID", "ACP Firmware ID (send at POWERUP)", pCtrl->BGNET.ACP.ID.Counter.iCounter, t-pCtrl->BGNET.ACP.ID.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.ID.source), pCtrl->BGNET.ACP.ID.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: WATCHDOG", "Countdown by timer, reset by PILOT 'HELLO' command", pCtrl->BGNET.SERVICE.PILOTWD.Counter.iCounter, t-pCtrl->BGNET.SERVICE.PILOTWD.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SERVICE.PILOTWD.source), pCtrl->BGNET.SERVICE.PILOTWD.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSX, "ACP: FAULT", "Fault code (0x00-0x0F, 0xFF= no fault, channel 0x07 not send)", pCtrl->BGNET.ACP.FAULT.Counter.iCounter, t-pCtrl->BGNET.ACP.FAULT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.FAULT.source), pCtrl->BGNET.ACP.FAULT.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: Joystick", "External switch [0=OFF, 1=ON]", pCtrl->BGNET.ACP.Joystick.Counter.iCounter, t-pCtrl->BGNET.ACP.Joystick.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.Joystick.source), pCtrl->BGNET.ACP.Joystick.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSX, "ACP: AP STATE", "Autopilot Engaged/AUTO/0x01 or Not Engaged/STBY/0x00", pCtrl->BGNET.ACP.STATE.Counter.iCounter, t-pCtrl->BGNET.ACP.STATE.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.STATE.source), pCtrl->BGNET.ACP.STATE.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSX, "ACP: AP MODE", "Autopilot Mode [0x01=COMPass, 0x03=NAVigation, 0x04=VANE]", pCtrl->BGNET.ACP.MODE.Counter.iCounter, t-pCtrl->BGNET.ACP.MODE.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.MODE.source), pCtrl->BGNET.ACP.MODE.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: Compass", "Compass reading (Magnetic, after damping) [0-359 DegM]", pCtrl->BGNET.ACP.CompassM.Counter.iCounter, t-pCtrl->BGNET.ACP.CompassM.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.CompassM.source), pCtrl->BGNET.ACP.CompassM.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: Compass", "Compass reading (True, after damping and variation/deviation) [0-359 DegT]", pCtrl->BGNET.ACP.CompassT.Counter.iCounter, t-pCtrl->BGNET.ACP.CompassT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.CompassT.source), pCtrl->BGNET.ACP.CompassT.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: Compass", "Compass reading (from fluxgate sensor) [0-65.535/0-359 Deg]", pCtrl->BGNET.ACP.CompassRaw.Counter.iCounter, t-pCtrl->BGNET.ACP.CompassRaw.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.CompassRaw.source), pCtrl->BGNET.ACP.CompassRaw.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: Rudder", "Rudder position (from RRU) [-40/+40 Deg]", pCtrl->BGNET.ACP.RRU_Pos.Counter.iCounter, t-pCtrl->BGNET.ACP.RRU_Pos.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.RRU_Pos.source), pCtrl->BGNET.ACP.RRU_Pos.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "ACP: EBS", "Effective Boat Speed by source selection [KT]", pCtrl->BGNET.ACP.EBS.Counter.iCounter, t-pCtrl->BGNET.ACP.EBS.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.EBS.source), pCtrl->BGNET.ACP.EBS.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: EBS Select", "Speed source selection [0=TRA, 1=MAN, 2=SOG, 3=FST, 4=MED, 5=SLW]", pCtrl->BGNET.ACP.EBS_SEL.Counter.iCounter, t-pCtrl->BGNET.ACP.EBS_SEL.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.EBS_SEL.source), pCtrl->BGNET.ACP.EBS_SEL.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: TARGET AWA", "Target AWA (setpoint in VANE mode) [-180/+180 Deg]", pCtrl->BGNET.ACP.TARGET_AWA.Counter.iCounter, t-pCtrl->BGNET.ACP.TARGET_AWA.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.TARGET_AWA.source), pCtrl->BGNET.ACP.TARGET_AWA.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: CTS", "Course To Steer (setpoint in COMP/NAV mode) [0-359 DegM]", pCtrl->BGNET.ACP.CTS.Counter.iCounter, t-pCtrl->BGNET.ACP.CTS.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.CTS.source), pCtrl->BGNET.ACP.CTS.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: CRS", "Course Preset [0-359 DegM]", pCtrl->BGNET.ACP.CRS.Counter.iCounter, t-pCtrl->BGNET.ACP.CRS.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.CRS.source), pCtrl->BGNET.ACP.CRS.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: MEM1", "Course Memory 1 [0-359 DegM]", pCtrl->BGNET.ACP.MEM_CRSE1.Counter.iCounter, t-pCtrl->BGNET.ACP.MEM_CRSE1.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.MEM_CRSE1.source), pCtrl->BGNET.ACP.MEM_CRSE1.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP: MEM2", "Course Memory 2 [0-359 DegM]", pCtrl->BGNET.ACP.MEM_CRSE2.Counter.iCounter, t-pCtrl->BGNET.ACP.MEM_CRSE2.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.MEM_CRSE2.source), pCtrl->BGNET.ACP.MEM_CRSE2.value.nLong);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: BTYPE", "Boat Type (1=Sail, 2=Power/Plane, 3=Power/Displacement)", pCtrl->BGNET.ACP.COMMIS.BTYPE.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.BTYPE.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.BTYPE.source), pCtrl->BGNET.ACP.COMMIS.BTYPE.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: RDP", "Rudder Drive Port (endstop)", pCtrl->BGNET.ACP.COMMIS.RDP.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.RDP.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.RDP.source), pCtrl->BGNET.ACP.COMMIS.RDP.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: RDS", "Rudder Drive Starboard (endstop)", pCtrl->BGNET.ACP.COMMIS.RDS.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.RDS.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.RDS.source), pCtrl->BGNET.ACP.COMMIS.RDS.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: RDM", "Rudder Drive Midpoint", pCtrl->BGNET.ACP.COMMIS.RDM.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.RDM.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.RDM.source), pCtrl->BGNET.ACP.COMMIS.RDM.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: DTYPE", "Drive Type", pCtrl->BGNET.ACP.COMMIS.DTYPE.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.DTYPE.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.DTYPE.source), pCtrl->BGNET.ACP.COMMIS.DTYPE.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: RDT", "Rudder Drive Time, haulover time [sec]", pCtrl->BGNET.ACP.COMMIS.RDT.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.RDT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.RDT.source), pCtrl->BGNET.ACP.COMMIS.RDT.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: BLN_M", "Boat Waterline Length [M]", pCtrl->BGNET.ACP.COMMIS.BLN_M.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.BLN_M.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.BLN_M.source), pCtrl->BGNET.ACP.COMMIS.BLN_M.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: BLN_FT", "Boat Waterline Length [FT]", pCtrl->BGNET.ACP.COMMIS.BLN_FT.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.BLN_FT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.BLN_FT.source), pCtrl->BGNET.ACP.COMMIS.BLN_FT.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: BLV", "Boat Lag Value", pCtrl->BGNET.ACP.COMMIS.BLV.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.BLV.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.BLV.source), pCtrl->BGNET.ACP.COMMIS.BLV.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: DIP", "Magnetic DIP Angle Correction", pCtrl->BGNET.ACP.COMMIS.DIP.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.DIP.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.DIP.source), pCtrl->BGNET.ACP.COMMIS.DIP.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: SWING", "Compass Deviation Correctoin [0-359 DegM]", pCtrl->BGNET.ACP.COMMIS.SWING.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.SWING.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.SWING.source), pCtrl->BGNET.ACP.COMMIS.SWING.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: CMP", "Compass Alignment Correction [0-359 DegM]", pCtrl->BGNET.ACP.COMMIS.CMP.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.CMP.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.CMP.source), pCtrl->BGNET.ACP.COMMIS.CMP.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: RGN", "Rudder Gain [min]", pCtrl->BGNET.ACP.COMMIS.RGN.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.RGN.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.RGN.source), pCtrl->BGNET.ACP.COMMIS.RGN.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: SC", "Speed Calibration [Hz/KT]", pCtrl->BGNET.ACP.COMMIS.SC.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.SC.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.SC.source), pCtrl->BGNET.ACP.COMMIS.SC.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "ACP/COMMIS: POWER", "Power Steer Mode (backup for manual steering)", pCtrl->BGNET.ACP.COMMIS.POWER.Counter.iCounter, t-pCtrl->BGNET.ACP.COMMIS.POWER.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.COMMIS.POWER.source), pCtrl->BGNET.ACP.COMMIS.POWER.value.nByte);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "NETWORK", "Backlight [0=OFF, 3=HIGH, 2=MEDIUM, 1=LOW]", pCtrl->BGNET.NETWORK.BackLight.Counter.iCounter, t-pCtrl->BGNET.NETWORK.BackLight.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.NETWORK.BackLight.source), pCtrl->BGNET.NETWORK.BackLight.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "NETWORK", "Alarm Reset Counter", pCtrl->BGNET.NETWORK.AlarmReset.iCounter, t-pCtrl->BGNET.NETWORK.AlarmReset.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/KEY/AUTO", "AUTO key pressed (only when in STBY)", pCtrl->BGNET.PILOT.KEY.AUTO.iCounter, t-pCtrl->BGNET.PILOT.KEY.AUTO.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/KEY/OFF", "OFF key pressed (always)", pCtrl->BGNET.PILOT.KEY.OFF.iCounter, t-pCtrl->BGNET.PILOT.KEY.OFF.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/KEY/COURSE", "COURSE key (<10,<1,10>,1>) pressed", pCtrl->BGNET.PILOT.KEY.COURSE.iCounter, t-pCtrl->BGNET.PILOT.KEY.COURSE.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/KEY/<10", "<10 key pressed", pCtrl->BGNET.PILOT.KEY.P10.iCounter, t-pCtrl->BGNET.PILOT.KEY.P10.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/KEY/<1", "<1 key pressed", pCtrl->BGNET.PILOT.KEY.P1.iCounter, t-pCtrl->BGNET.PILOT.KEY.P1.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/KEY/10>", "10> key pressed", pCtrl->BGNET.PILOT.KEY.S10.iCounter, t-pCtrl->BGNET.PILOT.KEY.S10.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/KEY/1>", "1> key pressed", pCtrl->BGNET.PILOT.KEY.S1.iCounter, t-pCtrl->BGNET.PILOT.KEY.S1.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/SPD", "Speed Select [0=TRAnsmitter, 1=MANual/FST, 2=SOG, 3=MANual/MED, 4=MANual/SLW]", pCtrl->BGNET.ACP.SETUP.SPD.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.SPD.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.SPD.source), pCtrl->BGNET.ACP.SETUP.SPD.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/RESP", "Steering Response [0=Normal, 1=Economic, 2=Downwind]", pCtrl->BGNET.ACP.SETUP.RESP.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.RESP.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.RESP.source), pCtrl->BGNET.ACP.SETUP.RESP.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/WIND", "Wind Select Type [0=Appearent, 1=True]", pCtrl->BGNET.ACP.SETUP.WIND_SEL.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.WIND_SEL.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.WIND_SEL.source), pCtrl->BGNET.ACP.SETUP.WIND_SEL.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/WA", "Watch Alarm interval [1-360 Minutes]", pCtrl->BGNET.ACP.SETUP.WA_MIN.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.WA_MIN.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.WA_MIN.source), pCtrl->BGNET.ACP.SETUP.WA_MIN.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/WA", "Watch Alarm status [0=OFF, 1=ON]", pCtrl->BGNET.ACP.SETUP.WA_STAT.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.WA_STAT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.WA_STAT.source), pCtrl->BGNET.ACP.SETUP.WA_STAT.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/ALARM/WA", "Watch Alarm activity timer", pCtrl->BGNET.ACP.ALARM.WA_ACTIVITY.iCounter, t-pCtrl->BGNET.ACP.ALARM.WA_ACTIVITY.tTimestamp, strSource(cSource, BGN_SOURCE_BLANK), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/OC", "Off-Course Alarm level [1-99 Deg]", pCtrl->BGNET.ACP.SETUP.OC_DEG.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.OC_DEG.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.OC_DEG.source), pCtrl->BGNET.ACP.SETUP.OC_DEG.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/OC", "Off-Course Alarm status [0=OFF, 1=ON]", pCtrl->BGNET.ACP.SETUP.OC_STAT.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.OC_STAT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.OC_STAT.source), pCtrl->BGNET.ACP.SETUP.OC_STAT.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/ALARM/OC", "Off-Course Delta (|Heading-CTS|) [Deg]", pCtrl->BGNET.ACP.ALARM.OC_DELTA.Counter.iCounter, t-pCtrl->BGNET.ACP.ALARM.OC_DELTA.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.ALARM.OC_DELTA.source), pCtrl->BGNET.ACP.ALARM.OC_DELTA.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/DMP", "Compass Damping [1-99 sec, 4=default]", pCtrl->BGNET.ACP.SETUP.DMP.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.DMP.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.DMP.source), pCtrl->BGNET.ACP.SETUP.DMP.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/JSM", "Joystick Steering Mode [0=NORMal, 1=PROPortional]", pCtrl->BGNET.ACP.SETUP.JSM.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.JSM.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.JSM.source), pCtrl->BGNET.ACP.SETUP.JSM.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SETUP/FR", "Fault Reporting Disable [0=OFF/NOT Disabled, 1=ON/Disabled]", pCtrl->BGNET.ACP.SETUP.FR.Counter.iCounter, t-pCtrl->BGNET.ACP.SETUP.FR.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.ACP.SETUP.FR.source), pCtrl->BGNET.ACP.SETUP.FR.value.nByte);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SPEED/SETUP", "Manual Speed select [1=FST, 3=MED, 4=SLW]", pCtrl->BGNET.PILOT.SPEED.SEL.Counter.iCounter, t-pCtrl->BGNET.PILOT.SPEED.SEL.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.SPEED.SEL.source), pCtrl->BGNET.PILOT.SPEED.SEL.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SPEED/SETUP", "Manual Speed FST [1-990] x10, default", pCtrl->BGNET.PILOT.SPEED.FST.Counter.iCounter, t-pCtrl->BGNET.PILOT.SPEED.FST.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.SPEED.FST.source), pCtrl->BGNET.PILOT.SPEED.FST.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SPEED/SETUP", "Manual Speed MED [1-990] x10", pCtrl->BGNET.PILOT.SPEED.MED.Counter.iCounter, t-pCtrl->BGNET.PILOT.SPEED.MED.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.SPEED.MED.source), pCtrl->BGNET.PILOT.SPEED.MED.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/SPEED/SETUP", "Manual Speed SLW [1-990] x10", pCtrl->BGNET.PILOT.SPEED.SLW.Counter.iCounter, t-pCtrl->BGNET.PILOT.SPEED.SLW.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.SPEED.SLW.source), pCtrl->BGNET.PILOT.SPEED.SLW.value.nLong);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "SPEED: LOG", "Log (QUAD or SPEED), stored in EEPROM, no reset [NM]", pCtrl->BGNET.SPEED.StoredLogNM.Counter.iCounter, t-pCtrl->BGNET.SPEED.StoredLogNM.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.StoredLogNM.source), BGNET_DTOIROUND0(BGNET_ITOD(pCtrl->BGNET.SPEED.StoredLogNM.value.nLong)/BGNET_DIVISOR_STORLOG));
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED: TRIPLOG", "Trip log (QUAD or SPEED), stored in EEPROM, with reset [NM]", pCtrl->BGNET.SPEED.TripLogNM.Counter.iCounter, t-pCtrl->BGNET.SPEED.TripLogNM.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.TripLogNM.source), pCtrl->BGNET.SPEED.TripLogNM.value.dValue/BGNET_DIVISOR_TRIPLOG);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED: DRD", "Dead Reckoning Distance (displayed on DATA or SPEED, resettable via QUAD) [NM]", pCtrl->BGNET.SPEED.DRD.Counter.iCounter, t-pCtrl->BGNET.SPEED.DRD.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.DRD.source), pCtrl->BGNET.SPEED.DRD.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "SPEED: DRC", "Dead Reckoning Course (displayed on DATA or SPEED, resettable via QUAD) [0-359 DegT]", pCtrl->BGNET.SPEED.DRC.Counter.iCounter, t-pCtrl->BGNET.SPEED.DRC.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.DRC.source), pCtrl->BGNET.SPEED.DRC.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED: SWT", "Sea Water Temperature [DegC]", pCtrl->BGNET.SPEED.Temperature.Counter.iCounter, t-pCtrl->BGNET.SPEED.Temperature.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.Temperature.source), pCtrl->BGNET.SPEED.Temperature.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED: STW", "Speed Through Water/Head [KT]", pCtrl->BGNET.SPEED.STW.Counter.iCounter, t-pCtrl->BGNET.SPEED.STW.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.STW.source), pCtrl->BGNET.SPEED.STW.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED: Speed MAX", "Maximum Speed (reset with DRD reset) [KT]", pCtrl->BGNET.SPEED.SpeedMAX.Counter.iCounter, t-pCtrl->BGNET.SPEED.SpeedMAX.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.SpeedMAX.source), pCtrl->BGNET.SPEED.SpeedMAX.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED: Speed AVG", "Average Speed (calculated from DRD and time since reset) [KT]", pCtrl->BGNET.SPEED.SpeedAVG.Counter.iCounter, t-pCtrl->BGNET.SPEED.SpeedAVG.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.SpeedAVG.source), pCtrl->BGNET.SPEED.SpeedAVG.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "SPEED: TIMER", "5/10 minute count-down or count-up timer [HH:MM:SS]", pCtrl->BGNET.SPEED.TIMER.Counter.iCounter, t-pCtrl->BGNET.SPEED.TIMER.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.TIMER.source), strTimerCalc(pCtrl, asciibuffer));
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "SPEED/SETUP/DMP", "Speed Damping [sec]", pCtrl->BGNET.SPEED.SETUP.DMP.Counter.iCounter, t-pCtrl->BGNET.SPEED.SETUP.DMP.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.SETUP.DMP.source), pCtrl->BGNET.SPEED.SETUP.DMP.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED/SETUP/CAL", "Speed Calibration Offset", pCtrl->BGNET.SPEED.SETUP.CAL_OFFSET.Counter.iCounter, t-pCtrl->BGNET.SPEED.SETUP.CAL_OFFSET.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.SETUP.CAL_OFFSET.source), pCtrl->BGNET.SPEED.SETUP.CAL_OFFSET.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "SPEED/SETUP/CAL", "Speed Calibration Factor", pCtrl->BGNET.SPEED.SETUP.CAL_FACTOR.Counter.iCounter, t-pCtrl->BGNET.SPEED.SETUP.CAL_FACTOR.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.SPEED.SETUP.CAL_FACTOR.source), pCtrl->BGNET.SPEED.SETUP.CAL_FACTOR.value.dValue);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "PILOT/NMEA/VTG/SOG", "Speed Over Ground, usually from positioning device [KT]", pCtrl->BGNET.PILOT.NMEA.VTG.SOG.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.VTG.SOG.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.VTG.SOG.source), pCtrl->BGNET.PILOT.NMEA.VTG.SOG.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/NMEA/VTG", "VTG present (1= received/available, 0= not received/MANual speed selected)", pCtrl->BGNET.PILOT.NMEA.VTG.VTG_SEL.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.VTG.VTG_SEL.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.VTG.VTG_SEL.source), pCtrl->BGNET.PILOT.NMEA.VTG.VTG_SEL.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "PILOT/NMEA/RMB/XTE", "Cross Track Error, XTE< =Port(negative), XTE> =Starboard (positive) [NM]", pCtrl->BGNET.PILOT.NMEA.RMB.XTE.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.RMB.XTE.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.RMB.XTE.source), pCtrl->BGNET.PILOT.NMEA.RMB.XTE.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/NMEA/RMB/WPOID", "Origin WayPoint ID (ascii characters, <12/NMEA or 4/BGNET)", pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.source), pCtrl->BGNET.PILOT.NMEA.RMB.WPOID.value.cString);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSS, "PILOT/NMEA/RMB/WPID_TO", "Destination WayPoint ID (ascii characters, <12/NMEA or 4/BGNET)", pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.source), pCtrl->BGNET.PILOT.NMEA.RMB.WPDID.value.cString);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "PILOT/NMEA/RMB/WPD", "WayPoint Distance [NM]", pCtrl->BGNET.PILOT.NMEA.RMB.WPD.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.RMB.WPD.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.RMB.WPD.source), pCtrl->BGNET.PILOT.NMEA.RMB.WPD.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/NMEA/RMB/WPB", "WayPoint Bearing [0-359 DegT]", pCtrl->BGNET.PILOT.NMEA.RMB.WPB.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.RMB.WPB.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.RMB.WPB.source), pCtrl->BGNET.PILOT.NMEA.RMB.WPB.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "PILOT/NMEA/RMB", "RMB present (1= received/available, 0= not received/not available)", pCtrl->BGNET.PILOT.NMEA.RMB.RMB_SEL.Counter.iCounter, t-pCtrl->BGNET.PILOT.NMEA.RMB.RMB_SEL.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NMEA.RMB.RMB_SEL.source), pCtrl->BGNET.PILOT.NMEA.RMB.RMB_SEL.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSX, "PILOT/NMEA/NAV", "Navigation Source Selector (NAV1/NAV2) [PILOT address 0x50-0x5F]", pCtrl->BGNET.PILOT.NAV_SEL.Counter.iCounter, t-pCtrl->BGNET.PILOT.NAV_SEL.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.PILOT.NAV_SEL.source), pCtrl->BGNET.PILOT.NAV_SEL.value.nByte);
    strcat(Buffer, cLine);

    // ==== DEPTH

    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "DEPTH: Depth", "Depth (calibrated) [M]", pCtrl->BGNET.DEPTH.Depth.Counter.iCounter, t-pCtrl->BGNET.DEPTH.Depth.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.Depth.source), pCtrl->BGNET.DEPTH.Depth.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "DEPTH/SETUP/CAL:", "Depth calibration (0= sensor, >0= waterline, <0= keel) [M]", pCtrl->BGNET.DEPTH.SETUP.CAL.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.CAL.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.CAL.source), pCtrl->BGNET.DEPTH.SETUP.CAL.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "DEPTH/SETUP/SHALLOW ALARM:", "Alarm depth [M]", pCtrl->BGNET.DEPTH.SETUP.SA_M.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.SA_M.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.SA_M.source), pCtrl->BGNET.DEPTH.SETUP.SA_M.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "DEPTH/SETUP/SHALLOW ALARM:", "Alarm status (1=On, 0=Off)", pCtrl->BGNET.DEPTH.SETUP.SA_STAT.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.SA_STAT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.SA_STAT.source), pCtrl->BGNET.DEPTH.SETUP.SA_STAT.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "DEPTH/SETUP/DEEP ALARM:", "Alarm depth [M]", pCtrl->BGNET.DEPTH.SETUP.DA_M.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.DA_M.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.DA_M.source), pCtrl->BGNET.DEPTH.SETUP.DA_M.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "DEPTH/SETUP/DEEP ALARM:", "Alarm status (1=On, 0=Off)", pCtrl->BGNET.DEPTH.SETUP.DA_STAT.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.DA_STAT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.DA_STAT.source), pCtrl->BGNET.DEPTH.SETUP.DA_STAT.value.nByte);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "DEPTH/SETUP/ANCHOR ALARM/SHALLOW:", "Alarm Shallow/Fall level [M]", pCtrl->BGNET.DEPTH.SETUP.ASA_M.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.ASA_M.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.ASA_M.source), pCtrl->BGNET.DEPTH.SETUP.ASA_M.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "DEPTH/SETUP/ANCHOR ALARM/DEEP:", " Alarm Deep/Rise level [M]", pCtrl->BGNET.DEPTH.SETUP.ADA_M.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.ADA_M.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.ADA_M.source), pCtrl->BGNET.DEPTH.SETUP.ADA_M.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "DEPTH/SETUP/ANCHOR ALARM:", " Alarm Reference depth [M]", pCtrl->BGNET.DEPTH.SETUP.AMA_M.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.AMA_M.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.AMA_M.source), pCtrl->BGNET.DEPTH.SETUP.AMA_M.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "DEPTH/SETUP/ANCHOR ALARM:", "Alarm status (1=On, 0=Off)", pCtrl->BGNET.DEPTH.SETUP.AA_STAT.Counter.iCounter, t-pCtrl->BGNET.DEPTH.SETUP.AA_STAT.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.DEPTH.SETUP.AA_STAT.source), pCtrl->BGNET.DEPTH.SETUP.AA_STAT.value.nByte);
    strcat(Buffer, cLine);

    // ==== WIND

    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "WIND: AWS", "Appearent Wind Speed [KT]", pCtrl->BGNET.WIND.AWS.Counter.iCounter, t-pCtrl->BGNET.WIND.AWS.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.AWS.source), pCtrl->BGNET.WIND.AWS.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "WIND: AWA", "Appearent Wind Angle [-180/+180 Deg]", pCtrl->BGNET.WIND.AWA.Counter.iCounter, t-pCtrl->BGNET.WIND.AWA.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.AWA.source), pCtrl->BGNET.WIND.AWA.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "WIND: TWS", "True Wind Speed [KT]", pCtrl->BGNET.WIND.TWS.Counter.iCounter, t-pCtrl->BGNET.WIND.TWS.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.TWS.source), pCtrl->BGNET.WIND.TWS.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "WIND: TWA", "True Wind Angle [-180/+180 Deg]", pCtrl->BGNET.WIND.TWA.Counter.iCounter, t-pCtrl->BGNET.WIND.TWA.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.TWA.source), pCtrl->BGNET.WIND.TWA.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSF, "WIND: VMG", "Velocity Made Good [KT]", pCtrl->BGNET.WIND.VMG.Counter.iCounter, t-pCtrl->BGNET.WIND.VMG.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.VMG.source), pCtrl->BGNET.WIND.VMG.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "WIND/VOLTS:", "Battery Voltage [V, x10]", pCtrl->BGNET.WIND.BATTERY.Counter.iCounter, t-pCtrl->BGNET.WIND.BATTERY.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.BATTERY.source), pCtrl->BGNET.WIND.BATTERY.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "WIND/SETUP/DS: Damping", "Wind Speed damping [{1|2|4|8} sec]", pCtrl->BGNET.WIND.SETUP.DS.Counter.iCounter, t-pCtrl->BGNET.WIND.SETUP.DS.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.SETUP.DS.source), pCtrl->BGNET.WIND.SETUP.DS.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "WIND/SETUP/DA: Damping", "Wind Angle damping [{1|2|4|8} sec]", pCtrl->BGNET.WIND.SETUP.DA.Counter.iCounter, t-pCtrl->BGNET.WIND.SETUP.DA.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.SETUP.DA.source), pCtrl->BGNET.WIND.SETUP.DA.value.nLong);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cACPRowSSDSD, "WIND/SETUP/OF: Offset", "Masttopunit alignment [0-359 Deg]", pCtrl->BGNET.WIND.SETUP.OF.Counter.iCounter, t-pCtrl->BGNET.WIND.SETUP.OF.Counter.tTimestamp, strSource(cSource, pCtrl->BGNET.WIND.SETUP.OF.source), pCtrl->BGNET.WIND.SETUP.OF.value.nLong);
    strcat(Buffer, cLine);

    return(Buffer);
}
static char* html_ACP_end(char *Buffer) { 
    const char *cACPEnd =
        "</table>\r\n";
    strcpy(Buffer, cACPEnd);
    return(Buffer);
}

static char* html_NMEA_top(char *Buffer) {
    const char *cNMEATop =
        "<h3>API/SignalK/NMEA variables</h3>"
        "<table>\r\n"
        "<tr><th rowspan='2'>Parameter</th><th rowspan='2'>Nomenclature</th><th rowspan='2'>NMEA 2000 PGN</th><th rowspan='2'>NMEA 0183 sentence<br>(retransmit to PILOT)</th><th colspan='4'>Display</th></tr>\r\n"
        "<tr><th>Count</th><th>Sec</th><th>Source</th><th>Value</th></tr>\r\n";
    strcpy(Buffer, cNMEATop);
    return(Buffer);
}
static char* html_NMEA_row(char *Buffer) {
    char cLine[512];
    char cSource[32];

    time_t t;
    const char *cNMEARowD2 = "<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%.2f</td></tr>\r\n";
    const char *cNMEARowD6 = "<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%010.6f</td></tr>\r\n";
    const char *cNMEARowS  = "<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%s</td></tr>\r\n";
 
    strcpy(cLine, "");
    strcpy(Buffer, "");
    time(&t);


    snprintf(cLine, sizeof(cLine), cNMEARowS, "NMEA2000 bus", "Messages received", "-", "-", g_n2kdata.sys.nmea2000.iCounter, (t - g_n2kdata.sys.nmea2000.tTimestamp), strSource(cSource, BGN_SOURCE_NMEA), "");
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowS, "NMEA2000 bus", "Supported PGN's received", "-", "-", g_n2kdata.sys.pgn.iCounter, (t - g_n2kdata.sys.pgn.tTimestamp), strSource(cSource, BGN_SOURCE_NMEA), "");
    strcat(Buffer, cLine);

    struct tm *ptmInfo;
    char asciibuffer[BGNET_DATETIME_FMT_SIZE];
    ptmInfo =gmtime(&g_n2kdata.boat.datetime.value.tTime);
    strftime(asciibuffer, BGNET_DATETIME_FMT_SIZE, BGNET_DATETIME_FMT, ptmInfo);
    snprintf(cLine, sizeof(cLine), cNMEARowS, "System Time", "Timestamp [UTC]", "126992", "-", g_n2kdata.boat.datetime.Counter.iCounter, (t - g_n2kdata.boat.datetime.Counter.tTimestamp), strSource(cSource, g_n2kdata.boat.datetime.source), asciibuffer);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowS, "Heartbeat", "Heartbeat counter", "126993", "-", g_n2kdata.sys.heartbeat.iCounter, (t - g_n2kdata.sys.heartbeat.tTimestamp), strSource(cSource, BGN_SOURCE_NMEA), "");
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cNMEARowD6, "LAT", "DD.MMMMMM North/+ or South/- of the equator [0-90 Deg]", "129029, 129025", "-", g_n2kdata.pos.lat.Counter.iCounter, (t - g_n2kdata.pos.lat.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.lat.source), g_n2kdata.pos.lat.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD6, "LON", "DDD.MMMMMM East/+ or West/- of the prime meridian [0-180 Deg]", "129029, 129025", "-", g_n2kdata.pos.lon.Counter.iCounter, (t - g_n2kdata.pos.lon.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.lon.source), g_n2kdata.pos.lon.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "ALT", "Altitude, Distance above 'Mean Sea Level' [M]", "129029", "-", g_n2kdata.pos.alt.Counter.iCounter, (t - g_n2kdata.pos.alt.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.alt.source), g_n2kdata.pos.alt.value.dValue);

    strcat(Buffer, cLine);
    ptmInfo =gmtime(&g_n2kdata.pos.datetime.value.tTime);
    strftime(asciibuffer, BGNET_DATETIME_FMT_SIZE, BGNET_DATETIME_FMT, ptmInfo);
    snprintf(cLine, sizeof(cLine), cNMEARowS, "Position Time", "Timestamp [UTC]", "129029", "-", g_n2kdata.pos.datetime.Counter.iCounter, (t - g_n2kdata.pos.datetime.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.datetime.source), asciibuffer);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "COG", "Course Over Ground [0-359 DegT]", "129026", "-", g_n2kdata.pos.cog.Counter.iCounter, (t - g_n2kdata.pos.cog.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.cog.source), g_n2kdata.pos.cog.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "SOG", "Speed Over Ground [KT]", "129026", "VTG", g_n2kdata.pos.sog.Counter.iCounter, (t - g_n2kdata.pos.sog.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.sog.source), g_n2kdata.pos.sog.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "XTE", "Cross Track Error (Steer LEFT/+, Steer RIGHT/- [NM]", "129283", "APA, APB, RMB, XTE", g_n2kdata.pos.xte.Counter.iCounter, (t - g_n2kdata.pos.xte.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.xte.source), g_n2kdata.pos.xte.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowS,  "WPOID", "Waypoint Origin ID [<12 characters]", "129284", "-", g_n2kdata.pos.wpoid.Counter.iCounter, (t - g_n2kdata.pos.wpoid.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.wpoid.source), g_n2kdata.pos.wpoid.value.cString);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowS,  "WPDID", "Waypoint Destination ID [<12 characters]", "129284", "APA, APB, BWC, BWR, RMB", g_n2kdata.pos.wpdid.Counter.iCounter, (t - g_n2kdata.pos.wpdid.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.wpdid.source), g_n2kdata.pos.wpdid.value.cString);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "WPB", "Waypoint Bearing (from current position) [DegT]", "129284", "APA, APB, BWC, BWR, RMB", g_n2kdata.pos.wpb.Counter.iCounter, (t - g_n2kdata.pos.wpb.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.wpb.source), g_n2kdata.pos.wpb.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "WPD", "Waypoint Distance (from current position) [NM] ", "129284", "BWC, BWR, RMB", g_n2kdata.pos.wpd.Counter.iCounter, (t - g_n2kdata.pos.wpd.Counter.tTimestamp), strSource(cSource, g_n2kdata.pos.wpd.source), g_n2kdata.pos.wpd.value.dValue);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cNMEARowD2, "AWS", "Appearent Wind Speed [KT]", "130306", "-", g_n2kdata.wind.aws.Counter.iCounter, (t - g_n2kdata.wind.aws.Counter.tTimestamp), strSource(cSource, g_n2kdata.wind.aws.source), g_n2kdata.wind.aws.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "AWA", "Appearent Wind Angle [Deg]", "130306", "-", g_n2kdata.wind.awa.Counter.iCounter, (t - g_n2kdata.wind.awa.Counter.tTimestamp), strSource(cSource, g_n2kdata.wind.awa.source), g_n2kdata.wind.awa.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "TWS", "True Wind Speed [KT]", "130306", "-", g_n2kdata.wind.tws.Counter.iCounter, (t - g_n2kdata.wind.tws.Counter.tTimestamp), strSource(cSource, g_n2kdata.wind.tws.source), g_n2kdata.wind.tws.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "TWA", "True Wind Angle [Deg]", "130306", "-", g_n2kdata.wind.twa.Counter.iCounter, (t - g_n2kdata.wind.twa.Counter.tTimestamp), strSource(cSource, g_n2kdata.wind.twa.source), g_n2kdata.wind.twa.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "AIRTEMP", "Air Temperature [C]", "130316", "-", g_n2kdata.wind.airtemp.Counter.iCounter, (t - g_n2kdata.wind.airtemp.Counter.tTimestamp), strSource(cSource, g_n2kdata.wind.airtemp.source), g_n2kdata.wind.airtemp.value.dValue);
    strcat(Buffer, cLine);

    snprintf(cLine, sizeof(cLine), cNMEARowD2, "RUDDER", "Rudder position (LEFT turn/-, RIGHT turn/+) [Deg]", "127245", "-", g_n2kdata.boat.rudderpos.Counter.iCounter, (t - g_n2kdata.boat.rudderpos.Counter.tTimestamp), strSource(cSource, g_n2kdata.boat.rudderpos.source), g_n2kdata.boat.rudderpos.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "COMPASS", "Compass [0-359 DegM]", "127250", "-", g_n2kdata.boat.compass.Counter.iCounter, (t - g_n2kdata.boat.compass.Counter.tTimestamp), strSource(cSource, g_n2kdata.boat.compass.source), g_n2kdata.boat.compass.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "STW", "Speed Through Water (speedsensor) [KT]", "128259", "-", g_n2kdata.boat.stw.Counter.iCounter, (t - g_n2kdata.boat.stw.Counter.tTimestamp), strSource(cSource, g_n2kdata.boat.stw.source), g_n2kdata.boat.stw.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "DEPTH", "Water Depth (corrected for the sensor depth) [M]", "128267", "-", g_n2kdata.boat.depth.Counter.iCounter, (t - g_n2kdata.boat.depth.Counter.tTimestamp), strSource(cSource, g_n2kdata.boat.depth.source), g_n2kdata.boat.depth.value.dValue);
    strcat(Buffer, cLine);
    snprintf(cLine, sizeof(cLine), cNMEARowD2, "SEATEMP", "Sea Temperature [C]", "130316", "-", g_n2kdata.boat.seatemp.Counter.iCounter, (t - g_n2kdata.boat.seatemp.Counter.tTimestamp), strSource(cSource, g_n2kdata.boat.seatemp.source), g_n2kdata.boat.seatemp.value.dValue);
    strcat(Buffer, cLine);

    return(Buffer);
}
static char* html_NMEA_end(char *Buffer) { 
    const char *cNMEAEnd =
        "</table>\r\n";
    strcpy(Buffer, cNMEAEnd);
    return(Buffer);
}

static char* html_command_top(char *Buffer) {
    const char *cDevTop =
        "<h3>Commands</h3>\r\n"
        "<table>\r\n"
        "<tr><th colspan='2'>Command</th><th colspan='3'>Rx (input FROM node)</th><th colspan='3'>Tx (output TO node)</th></tr>\r\n"
        "<tr><th>ID</th><th>Label</th><th>Count</th><th>Sec</th><th>LastRaw</th><th>Count</th><th>Sec</th><th>LastRaw</th></tr>\r\n";
    strcpy(Buffer, cDevTop);
    return(Buffer);
}
static char* html_command_row(char *Buffer, BGNET_CTRL *pCtrl) {
    int i;
    time_t t;
    char cLine[512], asciibufRx[BGN_CMD_ASCII], asciibufTx[BGN_CMD_ASCII], asciibufCMD[BGNET_CMD_LABEL_MAX];
    const char *cDevRow =
        "<tr><td>0x%02X</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td></tr>\r\n";

    strcpy(cLine, "");
    strcpy(Buffer, "");
    time(&t);
    for (i=0; i<BGNET_COMMAND_MAX; i++) {
        if ((pCtrl->CMD[i].CounterRx.iCounter < 1) & (pCtrl->CMD[i].CounterTx.iCounter < 1)) {
            // it was never touched
        } else {
            CommandToAscii(asciibufRx, sizeof(asciibufRx), &pCtrl->CMD[i].Rx.FH);
            CommandToAscii(asciibufTx, sizeof(asciibufTx), &pCtrl->CMD[i].Tx.FH);
            snprintf(cLine, sizeof(cLine), cDevRow,
                                                    i,
                                                    strCommandLabel(pCtrl, asciibufCMD, i),
                                                    pCtrl->CMD[i].CounterRx.iCounter,
                                                    t - pCtrl->CMD[i].CounterRx.tTimestamp,
                                                    asciibufRx,
                                                    pCtrl->CMD[i].CounterTx.iCounter,
                                                    t - pCtrl->CMD[i].CounterTx.tTimestamp,
                                                    asciibufTx
                                                );
            strcat(Buffer, cLine);
        }
    }
    return(Buffer);
}
static char* html_command_end(char *Buffer) {
    const char *cDevTop =
        "</table>\r\n";
    strcpy(Buffer, cDevTop);
    return(Buffer);
}

static char* html_channel_top(char *Buffer, BGNET_CTRL *pCtrl) {
    char cLine[1024], asciibuf01[24], asciibuf02[24], asciibuf06[24];
    const char *cChnTop =
        "<h3>Channel Information</h3>\r\n"
        "<table>\r\n"
        "<tr><th colspan='3'>Channel</th>"
            "<th colspan='5'>Command 0x01<br>%s [Tx/Rx]</th>"
            "<th colspan='4'>Command 0x02<br>%s [Rx]</th>"
            "<th colspan='3'>Command 0x06<br>%s [Rx]</th>"
            "<th colspan='7'>Various Commands<br>BUTTONS, ALARMS, RESETS [Tx/Rx]</th>"
            "</tr>\r\n"
        "<tr><th>ID</th><th>Label</th><th>Source</th>"
            "<th>Count</th><th>Sec</th><th>LastRaw</th><th>Node</th><th>Display</th>"
            "<th>Count</th><th>Sec</th><th>LastRaw</th><th>Label</th>"
            "<th>Count</th><th>Sec</th><th>LastRaw</th>"
            "<th>Count</th><th>Sec</th><th>LastRaw</th><th>TO</th><th>FROM</th><th>CMD</th><th>Display</th>"
            "</tr>\r\n";
    snprintf(cLine, sizeof(cLine), cChnTop, strCommandLabel(pCtrl, asciibuf01, BGNET_CMD_01_DATA), strCommandLabel(pCtrl, asciibuf02, BGNET_CMD_02_LABEL), strCommandLabel(pCtrl, asciibuf06, BGNET_CMD_06_SUBSCRIBE));
    strcpy(Buffer, cLine);
    return(Buffer);
}
static char* html_channel_row(char *Buffer, BGNET_CTRL *pCtrl) {
    int i,y, InUse;
    time_t t;
    char cLine[2048], bufferCHN[BGNET_CMD_LABEL_MAX];
    char cLine01[1024], cLine02[1024], cLine06[1024], cLine00[1024];
    char asciibuf01[256], asciibuf02[256], asciibuf06[256], asciibuf00[256];

    const char *cDevRow_Start = "\r<tr %s><td>0x%02X</td><td>%s</td><td>0x%02X</td>";
    const char *cDevRow_End = "</tr>";

    const char *cDevRow01 = "<td>%d</td><td>%d</td><td>%s</td><td>0x%02X</td><td>%s</td>";
    const char *cDevRow02 = "<td>%d</td><td>%d</td><td>%s</td><td>%s</td>";
    const char *cDevRow06 = "<td>%d</td><td>%d</td><td>%s</td>";
    const char *cDevRow00 = "<td>%d</td><td>%d</td><td>%s</td><td>0x%02X</td><td>0x%02X</td><td>0x%02X</td><td>%s</td>";

    const char *cDevRow01E = "<td></td><td></td><td></td><td></td><td></td>";
    const char *cDevRow02E = "<td></td><td></td><td></td><td></td>";
    const char *cDevRow06E = "<td></td><td></td><td></td>";
    const char *cDevRow00E = "<td></td><td></td><td></td><td></td><td></td><td></td><td></td>";

    strcpy(cLine01, "");
    strcpy(cLine02, "");
    strcpy(cLine06, "");
    strcpy(cLine00, "");
    strcpy(Buffer, "");
    time(&t);

    for (i=0; i<BGNET_CHANNEL_MAX; i++) {
        InUse = 0;
        if ((pCtrl->CHN[i].x01.CounterRx.iCounter < 1)) {
            strcpy(cLine01, cDevRow01E);
        } else {
            InUse++;
            y = bgnet_sizeof_channel(pCtrl, (union CH*)pCtrl->CHN[i].x01.ucRAW);
            byte2ascii(asciibuf01, sizeof(asciibuf01), pCtrl->CHN[i].x01.ucRAW, y, BYTE2ASCII_PLAIN);
            snprintf(cLine01, sizeof(cLine01), cDevRow01,
                                                    pCtrl->CHN[i].x01.CounterRx.iCounter,
                                                    (t - pCtrl->CHN[i].x01.CounterRx.tTimestamp),
                                                    asciibuf01,
                                                    pCtrl->CHN[i].x01.ucFROM,
                                                    pCtrl->CHN[i].x01.cValue);
        }
        if ((pCtrl->CHN[i].x02.CounterRx.iCounter < 1)) {
            strcpy(cLine02, cDevRow02E);
        } else {
            InUse++;
            // to save some space we exclude the text portion of the frame (the whole frame was stored, but we
            // only show the first portion)
            y = BGNET_FRAME_HEAD + 4; // only show frame + 4 bytes payload (the label part is displayed in the next column)
            byte2ascii(asciibuf02, sizeof(asciibuf02), pCtrl->CHN[i].x02.ucRAW, y, BYTE2ASCII_PLAIN);
            snprintf(cLine02, sizeof(cLine02), cDevRow02,
                                                    pCtrl->CHN[i].x02.CounterRx.iCounter,
                                                    (t - pCtrl->CHN[i].x02.CounterRx.tTimestamp),
                                                    asciibuf02,
                                                    pCtrl->CHN[i].x02.cValue);
        }
        if (pCtrl->CHN[i].x06.CounterRx.iCounter < 1) {
            strcpy(cLine06, cDevRow06E);
        } else {
            InUse++;
            y = bgnet_sizeof_frame((FRAME_H *)(pCtrl->CHN[i].x06.ucRAW));
            byte2ascii(asciibuf06, sizeof(asciibuf06), pCtrl->CHN[i].x06.ucRAW, y, BYTE2ASCII_PLAIN);
            snprintf(cLine06, sizeof(cLine06), cDevRow06,
                                                    pCtrl->CHN[i].x06.CounterRx.iCounter,
                                                    (t - pCtrl->CHN[i].x06.CounterRx.tTimestamp),
                                                    asciibuf06,
                                                    pCtrl->CHN[i].x06.ucTO,
                                                    pCtrl->CHN[i].x06.ucFROM);
        }
        if (pCtrl->CHN[i].x00.CounterRx.iCounter < 1) {
            strcpy(cLine00, cDevRow00E);
        } else {
            InUse++;
            y = bgnet_sizeof_channel(pCtrl, (union CH*)pCtrl->CHN[i].x00.ucRAW);
            byte2ascii(asciibuf00, sizeof(asciibuf00), pCtrl->CHN[i].x00.ucRAW, y, BYTE2ASCII_PLAIN);
            snprintf(cLine00, sizeof(cLine00), cDevRow00,
                                                    pCtrl->CHN[i].x00.CounterRx.iCounter,
                                                    (t - pCtrl->CHN[i].x00.CounterRx.tTimestamp),
                                                    asciibuf00,
                                                    pCtrl->CHN[i].x00.ucTO,
                                                    pCtrl->CHN[i].x00.ucFROM,
                                                    pCtrl->CHN[i].x00.ucCMD,
                                                    pCtrl->CHN[i].x00.cValue);
        }
        if (InUse>0) {
            snprintf(cLine, sizeof(cLine), cDevRow_Start,
                                                    ((pCtrl->CHN[i].iNewChannel == BGN_NEW_RESET)?"":"bgcolor='lightblue'"),
                                                    i,
                                                    strChannelLabel(pCtrl, bufferCHN, i),
                                                    pCtrl->pCHNDT[i].ucFROM);
            strcat(cLine, cLine01);
            strcat(cLine, cLine02);
            strcat(cLine, cLine06);
            strcat(cLine, cLine00);
            strcat(cLine, cDevRow_End);
        
            strcat(Buffer, cLine);  // warning: this could overflow the buffer; you might wanna check the pagesize
            //log_debug("webserver/channel: strlen(Buffer)= %d, strlen(cLine)=%d", strlen(Buffer), strlen(cLine));
        }
    }
    return(Buffer);
}
static char* html_channel_end(char *Buffer) {
    const char *cDevTop =
        "</table>";
    strcpy(Buffer, cDevTop);
    return(Buffer);
}

static void handle_root_html(int client_fd, BGNET_CTRL *pCtrl)
{
    char htmlbuffer[4096], workbuffer[4096];

    strcpy(htmlbuffer, ""); // initialize the empty buffer

    strcat(htmlbuffer, html_head(pCtrl, workbuffer, sizeof(workbuffer)));
    strcat(htmlbuffer, html_title(workbuffer, sizeof(workbuffer)));

    strcat(htmlbuffer, html_help(workbuffer, sizeof(workbuffer), pCtrl->pCfg->webserver.web_port));

    strcat(htmlbuffer, html_tail(workbuffer, sizeof(workbuffer)));
    //log_debug("webserver: / page size: %d, %d", strlen(htmlbuffer), strlen(workbuffer));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);
}

// warning: if you make changes to the report, realise that output might get larger, overflowing the buffers
// 
static void handle_bgnet_html(int client_fd, BGNET_CTRL *pCtrl)
{
    char htmlbuffer[16384], workbuffer[16384];

    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_head(pCtrl, workbuffer, sizeof(workbuffer)));
    strcat(htmlbuffer, html_title(workbuffer, sizeof(workbuffer)));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);

    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_interface_top(workbuffer));
    strcat(htmlbuffer, html_interface_row(workbuffer, pCtrl));
    strcat(htmlbuffer, html_interface_end(workbuffer));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);

    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_device_top(workbuffer));
    strcat(htmlbuffer, html_device_row(workbuffer, pCtrl));
    strcat(htmlbuffer, html_device_end(workbuffer));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);

    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_ACP_top(workbuffer));
    strcat(htmlbuffer, html_ACP_row(workbuffer, pCtrl));
    strcat(htmlbuffer, html_ACP_end(workbuffer));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);

    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_NMEA_top(workbuffer));
    strcat(htmlbuffer, html_NMEA_row(workbuffer));
    strcat(htmlbuffer, html_NMEA_end(workbuffer));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);

    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_command_top(workbuffer));
    strcat(htmlbuffer, html_command_row(workbuffer, pCtrl));
    strcat(htmlbuffer, html_command_end(workbuffer));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);
    
    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_channel_top(workbuffer, pCtrl));
    strcat(htmlbuffer, html_channel_row(workbuffer, pCtrl));
    strcat(htmlbuffer, html_channel_end(workbuffer));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);

    strcpy(htmlbuffer, ""); // initialize the empty buffer
    strcat(htmlbuffer, html_tail(workbuffer, sizeof(workbuffer)));
    send(client_fd, htmlbuffer, strlen(htmlbuffer), 0);
    log_debug("webserver: /bgnet page size: %d, %d", strlen(htmlbuffer), strlen(workbuffer));

}

void *webserver_thread(void *arg)
{
    BGNET_CTRL *pCtrl= (BGNET_CTRL *)arg;

    // warning: server should be in non-blocking mode SOCK_NONBLOCK
    // at present, the thread will not close when the application exits

    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        log_error("webserver: Web socket: %s", strerror(errno));
        return NULL;
    }
    // make listerner socket non-blocking
    int flags = fcntl(server_fd, F_GETFL, 0);
    fcntl(server_fd, F_SETFL, flags | O_NONBLOCK);

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(pCtrl->pCfg->webserver.web_port);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        log_error("webserver: Web bind: %s", strerror(errno));
        close(server_fd);
        return NULL;
    }

    if (listen(server_fd, 5) < 0) {
        log_error("webserver: Web listen: %s", strerror(errno));
        close(server_fd);
        return NULL;
    }

    log_info("webserver: Web listening on http://localhost:%d", pCtrl->pCfg->webserver.web_port);

    while (g_running) {
        int client_fd = accept(server_fd, NULL, NULL);
        if (client_fd < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                usleep(MSEC10);
                continue;
            }
            if (!g_running) break;
            log_error("Web accept: %s", strerror(errno));
            continue;
        }
        // make client socket non-blocking
        int cflags = fcntl(client_fd, F_GETFL, 0);
        fcntl(client_fd, F_SETFL, cflags | O_NONBLOCK);

        // make recv non-blocking
        char req[2048];
        ssize_t n = recv(client_fd, req, sizeof(req) - 1, 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // No data yet — try again later
                continue;
            }
            close(client_fd);
            continue;
        }
        if (n == 0) {
            // Client closed connection
            close(client_fd);
            continue;
        }
        req[n] = BGNET_ASC_NULL;

        if (strstr(req, "Upgrade: websocket")) {
            if (handle_ws_handshake(client_fd, req) != 0) {
                close(client_fd);
            }
            continue;
        }

        char method[8], path[256], Xmethod[8], Xpath[256];
        if (sscanf(req, "%7s %255s", method, path) != 2) {
            log_error("webserver: req=%s, does not have the 'method' and 'path'", req);
            handle_root_html(client_fd, pCtrl);
            close(client_fd);
            continue;
        }

        if ((strcmp(method,Xmethod) == 0) & (strcmp(path,Xpath) == 0)) {
            // no change, no log
        } else {
            //log_debug("webserver: req=%s, method= %s, path= %s", req, method, path);
            strcpy(Xpath, path);
            strcpy(Xmethod, method);
        }

        if (strcmp(method, "GET") == 0 && strcmp(path, "/api/state") == 0) {
            handle_api_state(client_fd);
        } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/signalk") == 0) {
            handle_api_signalk(client_fd);
        } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/update") == 0) {
            char *body = strstr(req, "\r\n\r\n");
            if (body) {
                body += 4;
                handle_api_update(pCtrl, client_fd, body);
            } else {
                const char *err = "HTTP/1.1 400 Bad Request\r\n\r\n";
                send(client_fd, err, strlen(err), 0);
            }
        } else {
            if (strcmp(path,"/bgnet/") == 0) {
                handle_bgnet_html(client_fd, pCtrl);
            } else {
                handle_root_html(client_fd, pCtrl);
            }
        }
        usleep(MSEC100);
        close(client_fd);
    }

    close(server_fd);
    log_info("webserver: thread exiting");
    return NULL;
}

/* Call this from anywhere to push latest SK delta to WS clients */
void webserver_broadcast_signalk(void)
{
    char delta[1024];
    pthread_mutex_lock(&g_data_mutex);
    snprintf(delta, sizeof(delta), "%s", g_last_signalk_delta);
    pthread_mutex_unlock(&g_data_mutex);

    if (delta[0]) {
        ws_broadcast_text(delta);
    }
}
