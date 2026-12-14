#include <string.h>
#include <math.h>
#include <stdlib.h>

#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#if CONFIG_USING_CAMERA
#include "esp_camera.h"
#endif

#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"
#include "lwip/sys.h"
#include "lwip/netdb.h"

#include "queuemonitor.h"
#include "wifi_esp32.h"
#include "commander.h"
#include "crtp_commander.h"
#include "position_estimator.h"
#include "poshold_state.h"
#include "pm_esplane.h"
#include "remote_id.h"
#include "web_ota.h"
#include "stm32_legacy.h"
#define DEBUG_MODULE  "WIFI_UDP"
#include "debug_cf.h"

/* Set to 1 to enable the browser remote, WebSocket control and HTTP video.
 * Keep this switch local and simple so the original UDP path can be tested
 * without changing sdkconfig or CMake. */
#define WIFI_WEB_REMOTE_ENABLE 1
/* Experimental transport: carry joystick state and an optional JPEG chunk
 * in every WebSocket packet. Set to 0 to restore control WS + HTTP MJPEG. */
#define WIFI_WEB_COMBINED_WS_ENABLE 0
#define WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE 1
#define WIFI_WEB_DIRECT_CAMERA_FB_ENABLE 0


#ifdef CONFIG_TARGET_TINY_DRONE_V1_0  
extern bool pwm_timmer_set_clock(uint16_t hz); 
#endif

#define SW_PRINT_WIFI 1

#if SW_PRINT_WIFI 
    #include "esp_log.h"
    static const char * TAG = "wifi_app";
    #define PRINT_WIFI(fmt, args...)  do{printf("%s: ", TAG); printf(fmt, ##args); printf("\r\n");} while(0)
#else
    #define PRINT_WIFI(...)
#endif


#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 4, 0)
#include "esp_mac.h"
#endif 

#define UDP_SERVER_PORT         2390
#define UDP_SERVER_BUFSIZE      64

static struct sockaddr_storage source_addr;

static char WIFI_SSID[32] = "";
static char WIFI_PWD[64] = CONFIG_WIFI_PASSWORD;
static uint8_t WIFI_CH = CONFIG_WIFI_CHANNEL;
#define WIFI_MAX_STA_CONN CONFIG_WIFI_MAX_STA_CONN

#ifndef MAC2STR
#define MAC2STR(a) (a)[0], (a)[1], (a)[2], (a)[3], (a)[4], (a)[5]
#define MACSTR "%02x:%02x:%02x:%02x:%02x:%02x"
#endif

static int sock_ctl;
static xQueueHandle udpDataRx;
static xQueueHandle udpDataTx;

static bool isInit = false;
static bool isUDPInit = false;
static volatile bool isUDPConnected = false;
static volatile TickType_t lastUdpControlTick = 0;
static volatile uint32_t s_ramDiagHtmlCount = 0U;
static TaskHandle_t s_udpRxTaskHandle = NULL;
static TaskHandle_t s_udpTxTaskHandle = NULL;
#if CONFIG_USING_CAMERA
static TaskHandle_t s_webVideoTaskHandle = NULL;
static TaskHandle_t s_udpVideoTaskHandle = NULL;
#endif

#define WEB_HTML_SEND_CHUNK_SIZE      2048U
#define WEB_FRAME_FIXED_CAP           11264U
#define WIFI_UDP_RX_STACK_OPT         2560U
#define WIFI_UDP_TX_STACK_OPT         2048U
#define WIFI_WEB_VIDEO_WS_STACK_OPT   2560U
#define WIFI_UDP_VIDEO_TX_STACK_OPT   4096U

/* The physical controller sends control packets continuously. If they stop,
 * retire its video destination instead of sending JPEG fragments forever to
 * a stale IP and exhausting lwIP pbufs (sendto errno=ENOMEM). */
#define UDP_CONTROLLER_TIMEOUT_MS 1000U

static esp_err_t udp_server_create(void *arg);
static void web_remote_register_handlers(httpd_handle_t server);
#if CONFIG_USING_CAMERA
static httpd_handle_t web_stream_server_start(void);
#if WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
static esp_err_t web_video_ws_handler(httpd_req_t *req);
#endif
#endif
bool e_wifi_ap_any_connected(void);

#if CONFIG_USING_CAMERA
static esp_err_t camera_init_res = ESP_FAIL;

bool camera_init_ok(void)
{
    return (ESP_OK == camera_init_res);
}
#endif

static uint8_t calculate_cksum(void *data, size_t len)
{
    unsigned char *c = data;
    int i;
    unsigned char cksum = 0;

    for (i = 0; i < len; i++) {
        cksum += *(c++);
    }

    return cksum;
}


static httpd_handle_t ota_server = NULL;
#if CONFIG_USING_CAMERA
static httpd_handle_t stream_server = NULL;

static SemaphoreHandle_t webFrameMutex;
#if WIFI_WEB_COMBINED_WS_ENABLE && WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
static camera_fb_t *webFrameFb;
static TickType_t webFrameLastUseTick;
static bool webFrameConsumerActive;
#endif
static uint8_t *webFrameData;
static size_t webFrameCapacity;
static size_t webFrameLength;
static uint32_t webFrameId;
static volatile uint32_t webStreamClients;
#endif
static SemaphoreHandle_t webControlMutex;

typedef struct __attribute__((packed))
{
    float roll;
    float pitch;
    float yaw;
    uint16_t thrust;
    uint8_t carefree;
} web_control_packet_t;

#define WEB_POSHOLD_WS_MAGIC 0x4C485054UL /* "TPHL" little-endian */

typedef struct __attribute__((packed))
{
    uint32_t magic;
    uint32_t uptimeMs;
    uint8_t flightMode;
    uint8_t phase;
    uint8_t reason;
    uint8_t ridState;
    uint8_t altitudeHolding;
    uint8_t tofRawStatus;
    uint8_t tofOk;
    uint8_t flowMotion;
    uint8_t flowSqual;
    uint8_t cmdAck;
    uint16_t m1;
    uint16_t m2;
    uint16_t m3;
    uint16_t m4;
    uint16_t tofMm;
    int16_t tofRawMm;
    uint16_t tofPollAgeMs;
    uint16_t tofValidAgeMs;
    uint16_t tofEkfAgeMs;
    uint16_t flowShutter;
    int16_t flowDx;
    int16_t flowDy;
    uint16_t flowPollAgeMs;
    uint16_t flowMotionAgeMs;
    uint16_t linkAgeMs;
    float batteryV;
    float relativeHeightM;
    float targetX;
    float targetY;
    float targetZ;
    float estX;
    float estY;
    float estZ;
    float estVx;
    float estVy;
    float estVz;
    float roll;
    float pitch;
    float yaw;
    float cmdThrust;
    float cmdRoll;
    float cmdPitch;
    float cmdYaw;
} web_poshold_ws_telemetry_t;

_Static_assert(sizeof(web_poshold_ws_telemetry_t) == 120U,
               "web_poshold_ws_telemetry_t must be 120 bytes");

static inline float finite_or_zero(float v)
{
    return isfinite(v) ? v : 0.0f;
}

static void web_fill_poshold_ws_telemetry(web_poshold_ws_telemetry_t *pkt,
                                          uint8_t cmdAck)
{
    float relativeHeightM = 0.0f;
    const uint8_t flightMode =
        (uint8_t)crtpCommanderRpytGetFlightTelemetry(&relativeHeightM);
    poshold_log_sample_t s = {0};
    posholdRuntimeGetLatestSample(&s);

    memset(pkt, 0, sizeof(*pkt));
    pkt->magic = WEB_POSHOLD_WS_MAGIC;
    pkt->uptimeMs = s.uptimeMs;
    pkt->flightMode = flightMode;
    pkt->phase = s.phase;
    pkt->reason = s.reason;
    pkt->ridState = remoteIdGetOperationState();
    {
        const uint32_t armedIdleRemMs = posholdRuntimeGetArmedIdleRemainMs();
        if (armedIdleRemMs > 0U)
        {
            const uint32_t clampedRem = (armedIdleRemMs > 5000U) ? 5000U : armedIdleRemMs;
            pkt->altitudeHolding = (uint8_t)(100U + ((clampedRem + 99U) / 100U));
        }
        else
        {
            pkt->altitudeHolding = crtpCommanderRpytIsAltitudeHoldActive() ? 1U : 0U;
        }
    }
    pkt->tofRawStatus = s.tofRawStatus;
    pkt->tofOk = s.tofOk;
    pkt->flowMotion = s.flowMotion;
    pkt->flowSqual = s.flowSqual;
    pkt->cmdAck = cmdAck;
    pkt->m1 = s.m1;
    pkt->m2 = s.m2;
    pkt->m3 = s.m3;
    pkt->m4 = s.m4;
    pkt->tofMm = s.tofMm;
    pkt->tofRawMm = s.tofRawMm;
    pkt->tofPollAgeMs = s.tofPollAgeMs;
    pkt->tofValidAgeMs = s.tofValidAgeMs;
    pkt->tofEkfAgeMs = s.tofEkfAgeMs;
    pkt->flowShutter = s.flowShutter;
    pkt->flowDx = s.flowDx;
    pkt->flowDy = s.flowDy;
    pkt->flowPollAgeMs = s.flowPollAgeMs;
    pkt->flowMotionAgeMs = s.flowMotionAgeMs;
    pkt->linkAgeMs = s.linkAgeMs;
    pkt->batteryV = finite_or_zero(pmGetBatteryVoltage());
    pkt->relativeHeightM = finite_or_zero(relativeHeightM);
    pkt->targetX = finite_or_zero(s.targetX);
    pkt->targetY = finite_or_zero(s.targetY);
    pkt->targetZ = finite_or_zero(s.targetZ);
    pkt->estX = finite_or_zero(s.estX);
    pkt->estY = finite_or_zero(s.estY);
    pkt->estZ = finite_or_zero(s.estZ);
    pkt->estVx = finite_or_zero(s.estVx);
    pkt->estVy = finite_or_zero(s.estVy);
    pkt->estVz = finite_or_zero(s.estVz);
    pkt->roll = finite_or_zero(s.roll);
    pkt->pitch = finite_or_zero(s.pitch);
    pkt->yaw = finite_or_zero(s.yaw);
    pkt->cmdThrust = finite_or_zero(s.cmdThrust);
    pkt->cmdRoll = finite_or_zero(s.cmdRoll);
    pkt->cmdPitch = finite_or_zero(s.cmdPitch);
    pkt->cmdYaw = finite_or_zero(s.cmdYaw);
}

#if CONFIG_USING_CAMERA
static volatile uint32_t s_vidDiagCapFrames = 0U;
static volatile uint32_t s_vidDiagCapBytes = 0U;
static volatile uint32_t s_vidDiagCapMaxDtMs = 0U;
static volatile uint32_t s_vidDiagCapOver40Ms = 0U;
static volatile uint32_t s_vidDiagUdpFrames = 0U;
static volatile uint32_t s_vidDiagUdpErrs = 0U;
static volatile uint32_t s_vidDiagWebFrames = 0U;
static volatile uint32_t s_vidDiagWebSuperseded = 0U;
static volatile uint32_t s_vidDiagWebErrs = 0U;
#endif

#if (WIFI_WEB_COMBINED_WS_ENABLE || WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE) && CONFIG_USING_CAMERA
#define WEB_WS_PACKET_MAGIC      0x44575654UL /* "TWVD" little-endian */
#define WEB_WS_VACK_MAGIC        0x4B434156UL /* "VACK" little-endian */
#define WEB_WS_VIDEO_CHUNK_SIZE  1366U
#define WEB_WS_MAX_INFLIGHT      2U
#define WEB_DIRECT_FB_TIMEOUT_MS 1500U

typedef struct __attribute__((packed))
{
    uint32_t magic;
    web_control_packet_t control;
    uint8_t accepted;
    uint32_t frame_id;
    uint32_t total_size;
    uint32_t offset;
    uint16_t data_len;
} web_ws_packet_header_t;

typedef struct __attribute__((packed))
{
    uint32_t magic;
    uint32_t ack_frame_id;
} web_ws_vack_packet_t;

#if WIFI_WEB_COMBINED_WS_ENABLE
static size_t webWsFrameOffset;
static uint32_t webWsFrameId = UINT32_MAX;
#endif
#if WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
static SemaphoreHandle_t webVideoClientMutex;
static volatile int webVideoClientFd = -1;
static volatile uint32_t webVideoClientGeneration;
static volatile uint32_t s_webSentSeq = 0U;
static volatile uint32_t s_webAckedSeq = 0U;
static volatile bool s_webVackSeen = false;
static uint32_t webStagedConsumedId = UINT32_MAX;
static volatile size_t s_webSendPacketCap = 0U;

typedef struct
{
    TaskHandle_t ownerTask;
    volatile esp_err_t result;
    volatile int sendErrno;
    uint8_t *packetData;
} web_video_async_send_t;

static web_video_async_send_t webVideoAsyncSend;
#endif
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
static void web_frame_release_locked(void)
{
    if (webFrameFb)
    {
        esp_camera_fb_return(webFrameFb);
        webFrameFb = NULL;
    }
    webFrameLength = 0U;
    webWsFrameOffset = 0U;
    webWsFrameId = UINT32_MAX;
}
#endif
#endif

extern const uint8_t web_remote_html_start[]
    asm("_binary_web_remote_html_start");
extern const uint8_t web_remote_html_end[]
    asm("_binary_web_remote_html_end");

static void web_ensure_stream_server(void)
{
#if CONFIG_USING_CAMERA && !WIFI_WEB_COMBINED_WS_ENABLE
    if (camera_init_ok() && NULL == stream_server)
    {
        stream_server = web_stream_server_start();
    }
#endif
}

static void web_configure_bulk_http_socket(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    if (fd >= 0)
    {
        int nodelay = 1;
        struct timeval sendTimeout = {.tv_sec = 8, .tv_usec = 0};
        (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
        (void)setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &sendTimeout, sizeof(sendTimeout));
    }
}
static esp_err_t web_remote_page_handler(httpd_req_t *req)
{
    web_configure_bulk_http_socket(req);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");

    /* Stream the 108 KB HTML in 2 KB chunks (stripping EMBED_TXTFILES trailing NUL)
     * so lwIP never allocates a large contiguous pbuf chain or hits send errno=11. */
    const char *htmlPtr = (const char *)web_remote_html_start;
    size_t htmlLen = (size_t)(web_remote_html_end - web_remote_html_start);
    while (htmlLen > 0U && htmlPtr[htmlLen - 1U] == '\0')
    {
        htmlLen--;
    }

    esp_err_t err = ESP_OK;
    for (size_t offset = 0U; offset < htmlLen && err == ESP_OK;)
    {
        size_t remaining = htmlLen - offset;
        size_t chunk = (remaining > WEB_HTML_SEND_CHUNK_SIZE)
                           ? WEB_HTML_SEND_CHUNK_SIZE
                           : remaining;
        err = httpd_resp_send_chunk(req, htmlPtr + offset, chunk);
        offset += chunk;
    }
    if (err == ESP_OK)
    {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }
    if (err == ESP_OK)
    {
        __atomic_fetch_add(&s_ramDiagHtmlCount, 1U, __ATOMIC_RELAXED);
        web_ensure_stream_server();
    }
    return err;
}

static esp_err_t web_favicon_handler(httpd_req_t *req)
{
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=86400");
    return httpd_resp_send(req, NULL, 0);
}

#if CONFIG_USING_CAMERA
static esp_err_t web_camera_status_handler(httpd_req_t *req)
{
    web_ensure_stream_server();
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req,
                           camera_init_ok() ? "1" : "0",
                           HTTPD_RESP_USE_STRLEN);
}
#endif

static esp_err_t web_features_handler(httpd_req_t *req)
{
    web_ensure_stream_server();
    char response[224];
#if CONFIG_USING_CAMERA
    const char *camera = "true";
#else
    const char *camera = "false";
#endif
#if CONFIG_USING_CAMERA && (WIFI_WEB_COMBINED_WS_ENABLE || WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE)
    const char *ws_video = "true";
#else
    const char *ws_video = "false";
#endif
    snprintf(response, sizeof(response),
             "{\"camera\":%s,\"wsVideo\":%s,\"version\":\"%s\",\"flightMode\":%u,"
             "\"altSensorCfg\":%u,\"pdcaLearning\":%s,\"pdcaHasNvs\":%s}",
             camera, ws_video, CONFIG_FIRMWARE_VERSION,
             (unsigned int)get_flight_mode(),
             (unsigned int)positionEstimatorAltitudeGetSensorConfig(),
             posholdPdcaIsLearningEnabled() ? "true" : "false",
             posholdPdcaHasStoredNvsCalib() ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t web_battery_handler(httpd_req_t *req)
{
    char voltage[16];
    snprintf(voltage, sizeof(voltage), "%.3f", (double)pmGetBatteryVoltage());
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, voltage, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t web_telemetry_handler(httpd_req_t *req)
{
    web_ensure_stream_server();
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen > 0 && qlen < 64)
    {
        char qbuf[64] = {0};
        if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK &&
            strstr(qbuf, "log=1") != NULL)
        {
            static const char csvHeader[] =
                "uptime_ms,mode,phase,reason,tgt_x,tgt_y,tgt_z,"
                "est_x,est_y,est_z,est_vx,est_vy,est_vz,roll,pitch,yaw,"
                "cmd_thrust,cmd_roll,cmd_pitch,cmd_yaw,m1,m2,m3,m4,"
                "tof_mm,tof_raw_mm,tof_status,tof_ok,tof_poll_ms,tof_valid_ms,tof_ekf_ms,"
                "flow_mot,flow_squal,flow_shutter,flow_dx,flow_dy,flow_poll_ms,flow_mot_ms,"
                "battery_v,link_age_ms\n";
            httpd_resp_set_type(req, "text/csv; charset=utf-8");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            httpd_resp_set_hdr(req, "Content-Disposition",
                               "attachment; filename=\"tiny-drone-fc20hz.csv\"");
            esp_err_t err = httpd_resp_send_chunk(req, csvHeader, sizeof(csvHeader) - 1U);
            uint32_t total = posholdRuntimeGetRingLogCount();
            char row[288];
            for (uint32_t i = 0; err == ESP_OK && i < total; i++)
            {
                poshold_log_sample_t s;
                if (!posholdRuntimeGetRingLogEntry(i, &s))
                {
                    break;
                }
                int n = snprintf(
                    row, sizeof(row),
                    "%lu,%u,%u,%u,%.3f,%.3f,%.3f,"
                    "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,"
                    "%.0f,%.0f,%.0f,%.0f,%u,%u,%u,%u,"
                    "%u,%d,%u,%u,%u,%u,%u,"
                    "0x%02X,%u,%u,%d,%d,%u,%u,%.3f,%u\n",
                    (unsigned long)s.uptimeMs, (unsigned)s.flightMode,
                    (unsigned)s.phase, (unsigned)s.reason,
                    (double)finite_or_zero(s.targetX), (double)finite_or_zero(s.targetY), (double)finite_or_zero(s.targetZ),
                    (double)finite_or_zero(s.estX), (double)finite_or_zero(s.estY), (double)finite_or_zero(s.estZ),
                    (double)finite_or_zero(s.estVx), (double)finite_or_zero(s.estVy), (double)finite_or_zero(s.estVz),
                    (double)finite_or_zero(s.roll), (double)finite_or_zero(s.pitch), (double)finite_or_zero(s.yaw),
                    (double)finite_or_zero(s.cmdThrust), (double)finite_or_zero(s.cmdRoll),
                    (double)finite_or_zero(s.cmdPitch), (double)finite_or_zero(s.cmdYaw),
                    (unsigned)s.m1, (unsigned)s.m2, (unsigned)s.m3, (unsigned)s.m4,
                    (unsigned)s.tofMm, (int)s.tofRawMm, (unsigned)s.tofRawStatus,
                    (unsigned)s.tofOk, (unsigned)s.tofPollAgeMs,
                    (unsigned)s.tofValidAgeMs, (unsigned)s.tofEkfAgeMs,
                    (unsigned)s.flowMotion, (unsigned)s.flowSqual,
                    (unsigned)s.flowShutter, (int)s.flowDx, (int)s.flowDy,
                    (unsigned)s.flowPollAgeMs, (unsigned)s.flowMotionAgeMs,
                    (double)finite_or_zero(s.batteryV), (unsigned)s.linkAgeMs);
                if (n > 0)
                {
                    err = httpd_resp_send_chunk(req, row, (size_t)n);
                }
            }
            if (err == ESP_OK)
            {
                err = httpd_resp_send_chunk(req, NULL, 0);
            }
            return err;
        }
    }

    float relativeHeightM = 0.0f;
    const uint8_t flightMode = (uint8_t)
        crtpCommanderRpytGetFlightTelemetry(&relativeHeightM);
    const uint8_t ridState = remoteIdGetOperationState();
    const bool altitudeHolding = crtpCommanderRpytIsAltitudeHoldActive();
    const uint32_t armedIdleMs = posholdRuntimeGetArmedIdleRemainMs();
    const uint8_t altSensorCfg = (uint8_t)positionEstimatorAltitudeGetSensorConfig();
    poshold_log_sample_t s = {0};
    posholdRuntimeGetLatestSample(&s);
    char telemetry[736];
    snprintf(telemetry, sizeof(telemetry),
             "{\"battery\":%.3f,\"relativeHeight\":%.3f,"
             "\"flightMode\":%u,\"altSensorCfg\":%u,\"altitudeHolding\":%s,\"armedIdleMs\":%lu,\"ridState\":%u,"
             "\"uptimeMs\":%lu,\"posholdPhase\":%u,\"posholdReason\":%u,"
             "\"posholdTargetX\":%.3f,\"posholdTargetY\":%.3f,\"posholdTargetZ\":%.3f,"
             "\"estX\":%.3f,\"estY\":%.3f,\"estZ\":%.3f,"
             "\"estVx\":%.3f,\"estVy\":%.3f,\"estVz\":%.3f,"
             "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
             "\"cmdThrust\":%.0f,\"cmdRoll\":%.0f,\"cmdPitch\":%.0f,\"cmdYaw\":%.0f,"
             "\"m1\":%u,\"m2\":%u,\"m3\":%u,\"m4\":%u,"
             "\"tofMm\":%u,\"tofRawMm\":%d,\"tofRawStatus\":%u,\"tofOk\":%u,"
             "\"tofPollAgeMs\":%u,\"tofValidAgeMs\":%u,\"tofEkfAgeMs\":%u,"
             "\"flowMotion\":%u,\"flowSqual\":%u,\"flowShutter\":%u,"
             "\"flowDx\":%d,\"flowDy\":%d,\"flowPollAgeMs\":%u,\"flowMotionAgeMs\":%u,"
             "\"linkAgeMs\":%u}",
             (double)finite_or_zero(pmGetBatteryVoltage()), (double)finite_or_zero(relativeHeightM),
             (unsigned int)flightMode, (unsigned int)altSensorCfg, altitudeHolding ? "true" : "false",
             (unsigned long)armedIdleMs, (unsigned int)ridState,
             (unsigned long)s.uptimeMs, (unsigned)s.phase, (unsigned)s.reason,
             (double)finite_or_zero(s.targetX), (double)finite_or_zero(s.targetY), (double)finite_or_zero(s.targetZ),
             (double)finite_or_zero(s.estX), (double)finite_or_zero(s.estY), (double)finite_or_zero(s.estZ),
             (double)finite_or_zero(s.estVx), (double)finite_or_zero(s.estVy), (double)finite_or_zero(s.estVz),
             (double)finite_or_zero(s.roll), (double)finite_or_zero(s.pitch), (double)finite_or_zero(s.yaw),
             (double)finite_or_zero(s.cmdThrust), (double)finite_or_zero(s.cmdRoll),
             (double)finite_or_zero(s.cmdPitch), (double)finite_or_zero(s.cmdYaw),
             (unsigned)s.m1, (unsigned)s.m2, (unsigned)s.m3, (unsigned)s.m4,
             (unsigned)s.tofMm, (int)s.tofRawMm, (unsigned)s.tofRawStatus, (unsigned)s.tofOk,
             (unsigned)s.tofPollAgeMs, (unsigned)s.tofValidAgeMs, (unsigned)s.tofEkfAgeMs,
             (unsigned)s.flowMotion, (unsigned)s.flowSqual, (unsigned)s.flowShutter,
             (int)s.flowDx, (int)s.flowDy, (unsigned)s.flowPollAgeMs, (unsigned)s.flowMotionAgeMs,
             (unsigned)s.linkAgeMs);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, telemetry, HTTPD_RESP_USE_STRLEN);
}

static bool web_queue_control(const web_control_packet_t *command)
{
    CRTPPacket crtpPacket = {0};
    crtpPacket.port = CRTP_PORT_SETPOINT;
    crtpPacket.channel = 0;
    crtpPacket.reserved = command->carefree == 1U ? 1U : 0U;
    crtpPacket.size = sizeof(command->roll) + sizeof(command->pitch) +
                      sizeof(command->yaw) + sizeof(command->thrust);
    memcpy(crtpPacket.data, command, crtpPacket.size);

    UDPPacket inPacket = {0};
    inPacket.size = crtpPacket.size + 1U;
    memcpy(inPacket.data, crtpPacket.raw, inPacket.size);

    if (xQueueSend(udpDataRx, &inPacket, M2T(10)) != pdTRUE)
    {
        return false;
    }

    if (!isUDPConnected)
    {
        isUDPConnected = true;
    }
    return true;
}

static bool web_apply_control(const web_control_packet_t *command)
{
    if (!isfinite(command->roll) || !isfinite(command->pitch) ||
        !isfinite(command->yaw) || fabsf(command->roll) > 30.0f ||
        fabsf(command->pitch) > 30.0f || fabsf(command->yaw) > 360.0f)
    {
        return false;
    }

    if (!webControlMutex ||
        xSemaphoreTake(webControlMutex, M2T(10)) != pdTRUE)
    {
        return false;
    }

    if (!web_queue_control(command))
    {
        xSemaphoreGive(webControlMutex);
        return false;
    }

    xSemaphoreGive(webControlMutex);
    return true;
}

#if WIFI_WEB_REMOTE_ENABLE

static esp_err_t web_control_ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
    {
        web_ensure_stream_server();
#if WIFI_WEB_COMBINED_WS_ENABLE && CONFIG_USING_CAMERA
        /* A refreshed page is a new video consumer. Do not resume the old
         * socket's partially transmitted JPEG on this connection. */
        if (webFrameMutex && xSemaphoreTake(webFrameMutex, M2T(100)) == pdTRUE)
        {
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
            web_frame_release_locked();
            webFrameConsumerActive = true;
#else
            webWsFrameOffset = 0U;
            webWsFrameId = UINT32_MAX;
#endif
            xSemaphoreGive(webFrameMutex);
        }

        int socketFd = httpd_req_to_sockfd(req);
        int enabled = 1;
        int sendBufferSize = 2 * 1024;
        struct timeval sendTimeout = {
            .tv_sec = 0,
            .tv_usec = 250000,
        };
        setsockopt(socketFd, IPPROTO_TCP, TCP_NODELAY,
                   &enabled, sizeof(enabled));
        setsockopt(socketFd, SOL_SOCKET, SO_SNDBUF,
                   &sendBufferSize, sizeof(sendBufferSize));
        setsockopt(socketFd, SOL_SOCKET, SO_SNDTIMEO,
                   &sendTimeout, sizeof(sendTimeout));
#endif
        return ESP_OK;
    }

    httpd_ws_frame_t frame = {0};
    esp_err_t result = httpd_ws_recv_frame(req, &frame, 0);
    if (result != ESP_OK)
    {
        return result;
    }

    if (frame.type == HTTPD_WS_TYPE_CLOSE)
    {
        /* Do not cut the motors on a transient WebSocket disconnect. The
         * WebSocket-only watchdog below first levels the aircraft and gives
         * the browser a short reconnect window. */
        return ESP_OK;
    }

#if WIFI_WEB_COMBINED_WS_ENABLE && CONFIG_USING_CAMERA
    uint8_t accepted = 1U;
#endif
    web_control_packet_t command = {0};
    bool validControlPacket = false;

    if (frame.type == HTTPD_WS_TYPE_BINARY && frame.len == 4U)
    {
        uint8_t cmdBuf[4] = {0};
        frame.payload = cmdBuf;
        result = httpd_ws_recv_frame(req, &frame, sizeof(cmdBuf));
        if (result != ESP_OK)
        {
            return result;
        }
        if (cmdBuf[0] == 'P' && cmdBuf[1] == 'H' && cmdBuf[2] == 1U)
        {
            uint8_t cmdAck = 0U;
            if (cmdBuf[3] == POSHOLD_CMD_PDCA_LEARN_OFF ||
                cmdBuf[3] == POSHOLD_CMD_PDCA_LEARN_ON)
            {
                posholdPdcaSetLearningEnabled(cmdBuf[3] == POSHOLD_CMD_PDCA_LEARN_ON);
                cmdAck = 1U;
            }
            else if ((cmdBuf[3] >= POSHOLD_CMD_TAKEOFF &&
                      cmdBuf[3] <= POSHOLD_CMD_CLEAR_ESTOP) ||
                     cmdBuf[3] == POSHOLD_CMD_ARM_IDLE)
            {
                const uint8_t curMode = get_flight_mode();
                if ((cmdBuf[3] == POSHOLD_CMD_TAKEOFF ||
                     cmdBuf[3] == POSHOLD_CMD_ARM_IDLE) &&
                    (curMode == POSHOLD_MODE || curMode == ALTHOLD_MODE) &&
                    (curMode == POSHOLD_MODE || commanderGetInactivityTime() > M2T(250)))
                {
                    const web_control_packet_t neutral = {
                        .roll = 0.0f,
                        .pitch = 0.0f,
                        .yaw = 0.0f,
                        .thrust = 32767U,
                        .carefree = 0U,
                    };
                    (void)web_apply_control(&neutral);
                }
                const bool ok =
                    posholdRuntimeRequestCommand((poshold_cmd_t)cmdBuf[3]);
                cmdAck = ok ? 1U : 2U;
            }
            web_poshold_ws_telemetry_t telem;
            web_fill_poshold_ws_telemetry(&telem, cmdAck);
            httpd_ws_frame_t reply = {
                .final = true,
                .fragmented = false,
                .type = HTTPD_WS_TYPE_BINARY,
                .payload = (uint8_t *)&telem,
                .len = sizeof(telem),
            };
            return httpd_ws_send_frame(req, &reply);
        }
        return ESP_OK;
    }

    if (frame.type == HTTPD_WS_TYPE_BINARY &&
        frame.len == sizeof(web_control_packet_t))
    {
        frame.payload = (uint8_t *)&command;
        result = httpd_ws_recv_frame(req, &frame, sizeof(command));
        if (result != ESP_OK)
        {
            return result;
        }
        validControlPacket = true;
    }
#if WIFI_WEB_COMBINED_WS_ENABLE && CONFIG_USING_CAMERA
    else if (frame.type == HTTPD_WS_TYPE_BINARY &&
             frame.len == sizeof(web_ws_packet_header_t))
    {
        web_ws_packet_header_t requestPacket;
        frame.payload = (uint8_t *)&requestPacket;
        result = httpd_ws_recv_frame(req, &frame, sizeof(requestPacket));
        if (result != ESP_OK)
        {
            return result;
        }
        if (requestPacket.magic == WEB_WS_PACKET_MAGIC &&
            requestPacket.data_len == 0U)
        {
            command = requestPacket.control;
            validControlPacket = true;
        }
    }
#endif

    if (validControlPacket)
    {
        #if 0
        static TickType_t lastControlLogTick;
        TickType_t now = xTaskGetTickCount();
        if ((now - lastControlLogTick) >= pdMS_TO_TICKS(1000))
        {
            lastControlLogTick = now;
            DEBUG_PRINTW("Web control: yaw=%.2f pitch=%.2f roll=%.2f thrust=%u carefree=%u\n",
                         (double)command.yaw,
                         (double)command.pitch,
                         (double)command.roll,
                         (unsigned int)command.thrust,
                         (unsigned int)command.carefree);
        }
        #endif
#if WIFI_WEB_COMBINED_WS_ENABLE && CONFIG_USING_CAMERA
        accepted = web_apply_control(&command) ? 0U : 1U;
#else
        (void)web_apply_control(&command);
        {
            static TickType_t lastWsTelemTick = 0;
            const TickType_t now = xTaskGetTickCount();
            const uint8_t curFlightMode = get_flight_mode();
            const TickType_t telemInterval =
                (curFlightMode == POSHOLD_MODE || curFlightMode == ALTHOLD_MODE)
                    ? pdMS_TO_TICKS(50)
                    : pdMS_TO_TICKS(200);
            if ((now - lastWsTelemTick) >= telemInterval)
            {
                lastWsTelemTick = now;
                web_poshold_ws_telemetry_t telem;
                web_fill_poshold_ws_telemetry(&telem, 0U);
                httpd_ws_frame_t reply = {
                    .final = true,
                    .fragmented = false,
                    .type = HTTPD_WS_TYPE_BINARY,
                    .payload = (uint8_t *)&telem,
                    .len = sizeof(telem),
                };
                (void)httpd_ws_send_frame(req, &reply);
            }
        }
#endif
    }

#if WIFI_WEB_COMBINED_WS_ENABLE && CONFIG_USING_CAMERA
    if (validControlPacket)
    {
        uint8_t packetData[sizeof(web_ws_packet_header_t) +
                           WEB_WS_VIDEO_CHUNK_SIZE];
        size_t packetLength = sizeof(web_ws_packet_header_t);
        size_t chunkLength = 0U;
        size_t chunkOffset = 0U;
        uint32_t chunkFrameId = UINT32_MAX;
        web_ws_packet_header_t *packet =
            (web_ws_packet_header_t *)packetData;
        *packet = (web_ws_packet_header_t){
            .magic = WEB_WS_PACKET_MAGIC,
            .control = command,
            .accepted = accepted,
            .frame_id = UINT32_MAX,
        };

        if (webFrameMutex &&
            xSemaphoreTake(webFrameMutex, M2T(10)) == pdTRUE)
        {
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
            webFrameConsumerActive = true;
            webFrameLastUseTick = xTaskGetTickCount();
#endif
            if ((webWsFrameId == UINT32_MAX ||
                 webWsFrameOffset >= webFrameLength) &&
                webFrameLength > 0U && webFrameId != webWsFrameId)
            {
                webWsFrameOffset = 0U;
                webWsFrameId = webFrameId;
            }

            size_t remaining = webWsFrameOffset < webFrameLength
                                   ? webFrameLength - webWsFrameOffset
                                   : 0U;
            chunkLength = remaining > WEB_WS_VIDEO_CHUNK_SIZE
                              ? WEB_WS_VIDEO_CHUNK_SIZE
                              : remaining;
            packetLength += chunkLength;
            chunkOffset = webWsFrameOffset;
            chunkFrameId = webWsFrameId;

            *packet = (web_ws_packet_header_t){
                .magic = WEB_WS_PACKET_MAGIC,
                .control = command,
                .accepted = accepted,
                .frame_id = webWsFrameId,
                .total_size = webFrameLength,
                .offset = webWsFrameOffset,
                .data_len = (uint16_t)chunkLength,
            };
            if (chunkLength > 0U)
            {
                memcpy(packetData + sizeof(*packet),
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
                       webFrameFb->buf + webWsFrameOffset,
#else
                       webFrameData + webWsFrameOffset,
#endif
                       chunkLength);
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
                webFrameLastUseTick = xTaskGetTickCount();
#endif
            }
            xSemaphoreGive(webFrameMutex);
        }

        httpd_ws_frame_t reply = {
            .final = true,
            .fragmented = false,
            .type = HTTPD_WS_TYPE_BINARY,
            .payload = packetData,
            .len = packetLength,
        };
        result = httpd_ws_send_frame(req, &reply);
        if (webFrameMutex && xSemaphoreTake(webFrameMutex, M2T(10)) == pdTRUE)
        {
            if (result == ESP_OK && webWsFrameId == chunkFrameId &&
                webWsFrameOffset == chunkOffset)
            {
                webWsFrameOffset += chunkLength;
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
                webFrameLastUseTick = xTaskGetTickCount();
                if (webWsFrameOffset >= webFrameLength)
                {
                    web_frame_release_locked();
                }
#endif
            }
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
            else if (result != ESP_OK)
            {
                web_frame_release_locked();
                webFrameConsumerActive = false;
            }
#endif
            xSemaphoreGive(webFrameMutex);
        }
        return result;
    }
#endif

    return ESP_OK;
}


static esp_err_t web_control_handler(httpd_req_t *req)
{
    if (req->content_len == 4)
    {
        uint8_t cmdBuf[4] = {0};
        size_t got = 0;
        while (got < sizeof(cmdBuf))
        {
            int len = httpd_req_recv(req, (char *)cmdBuf + got, sizeof(cmdBuf) - got);
            if (len <= 0)
            {
                return ESP_FAIL;
            }
            got += (size_t)len;
        }
        if (cmdBuf[0] != 'P' || cmdBuf[1] != 'H' || cmdBuf[2] != 1U ||
            cmdBuf[3] < POSHOLD_CMD_TAKEOFF || cmdBuf[3] > POSHOLD_CMD_ARM_IDLE)
        {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid poshold cmd");
            return ESP_FAIL;
        }
        if (cmdBuf[3] == POSHOLD_CMD_PDCA_LEARN_OFF ||
            cmdBuf[3] == POSHOLD_CMD_PDCA_LEARN_ON)
        {
            posholdPdcaSetLearningEnabled(cmdBuf[3] == POSHOLD_CMD_PDCA_LEARN_ON);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_send(req,
                            posholdPdcaIsLearningEnabled()
                                ? "{\"ok\":true,\"pdcaLearning\":true}"
                                : "{\"ok\":true,\"pdcaLearning\":false}",
                            HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        }
        const uint8_t curMode = get_flight_mode();
        if ((cmdBuf[3] == POSHOLD_CMD_TAKEOFF ||
             cmdBuf[3] == POSHOLD_CMD_ARM_IDLE) &&
            (curMode == POSHOLD_MODE || curMode == ALTHOLD_MODE) &&
            (curMode == POSHOLD_MODE || commanderGetInactivityTime() > M2T(250)))
        {
            const web_control_packet_t neutral = {
                .roll = 0.0f,
                .pitch = 0.0f,
                .yaw = 0.0f,
                .thrust = 32767U,
                .carefree = 0U,
            };
            (void)web_apply_control(&neutral);
        }
        const bool ok = posholdRuntimeRequestCommand((poshold_cmd_t)cmdBuf[3]);
        if (!ok)
        {
            httpd_resp_set_status(req, "409 Conflict");
            httpd_resp_send(req, "{\"ok\":false,\"reason\":\"not_poshold\"}",
                            HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        }
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    if (req->content_len != sizeof(web_control_packet_t))
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid control packet");
        return ESP_FAIL;
    }

    web_control_packet_t command;
    size_t received = 0;
    while (received < sizeof(command))
    {
        int len = httpd_req_recv(req,
                                 ((char *)&command) + received,
                                 sizeof(command) - received);
        if (len <= 0)
        {
            return ESP_FAIL;
        }
        received += len;
    }

    if (!web_apply_control(&command))
    {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_send(req, "control rejected", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    httpd_resp_send(req, "ok", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}


#if CONFIG_USING_CAMERA
static esp_err_t web_stream_handler(httpd_req_t *req)
{
    static const char boundary[] = "\r\n--frame\r\n";
    char header[96];
    uint32_t lastFrameId = UINT32_MAX;
    uint8_t *sendFrame = NULL;
    size_t sendFrameCapacity = 0;

    /* Keep TCP from accumulating several old JPEG frames. If the browser
     * cannot consume one frame promptly, close the stream and let it
     * reconnect instead of displaying seconds of stale video. */
    int socketFd = httpd_req_to_sockfd(req);
    int enabled = 1;
    int sendBufferSize = 8 * 1024;
    struct timeval sendTimeout = {
        .tv_sec = 1,
        .tv_usec = 500000,
    };
    setsockopt(socketFd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
    setsockopt(socketFd, SOL_SOCKET, SO_SNDBUF,
               &sendBufferSize, sizeof(sendBufferSize));
    setsockopt(socketFd, SOL_SOCKET, SO_SNDTIMEO,
               &sendTimeout, sizeof(sendTimeout));

    httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "X-Accel-Buffering", "no");
    webStreamClients++;

    esp_err_t result = ESP_OK;
    while (result == ESP_OK)
    {
        if (!webFrameMutex ||
            xSemaphoreTake(webFrameMutex, pdMS_TO_TICKS(100)) != pdTRUE)
        {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (webFrameLength == 0 || webFrameId == lastFrameId)
        {
            xSemaphoreGive(webFrameMutex);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (webFrameLength > sendFrameCapacity)
        {
            uint8_t *newBuffer = realloc(sendFrame, webFrameLength);
            if (!newBuffer)
            {
                xSemaphoreGive(webFrameMutex);
                result = ESP_ERR_NO_MEM;
                break;
            }
            sendFrame = newBuffer;
            sendFrameCapacity = webFrameLength;
        }

        size_t sendFrameLength = webFrameLength;
        uint32_t sendFrameId = webFrameId;
        memcpy(sendFrame, webFrameData, sendFrameLength);
        xSemaphoreGive(webFrameMutex);

        int headerLength = snprintf(header,
                                    sizeof(header),
                                    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                                    (unsigned int)sendFrameLength);
        result = httpd_resp_send_chunk(req, boundary, sizeof(boundary) - 1);
        if (result == ESP_OK)
            result = httpd_resp_send_chunk(req, header, headerLength);
        if (result == ESP_OK)
            result = httpd_resp_send_chunk(req,
                                           (const char *)sendFrame,
                                           sendFrameLength);

        lastFrameId = sendFrameId;
    }

    webStreamClients--;
    free(sendFrame);
    return result;
}
#endif
 
static void web_remote_register_handlers(httpd_handle_t server)
{
#define REGISTER_WEB_URI(handlerDef) do {                               \
        esp_err_t registerResult =                                     \
            httpd_register_uri_handler(server, &(handlerDef));          \
        if (registerResult != ESP_OK)                                   \
            ESP_LOGE(TAG, "Failed to register URI %s: %s",             \
                     (handlerDef).uri, esp_err_to_name(registerResult));\
    } while (0)
    static const httpd_uri_t root = {
        .uri = "/", .method = HTTP_GET,
        .handler = web_remote_page_handler, .user_ctx = NULL};
    static const httpd_uri_t page = {
        .uri = "/control", .method = HTTP_GET,
        .handler = web_remote_page_handler, .user_ctx = NULL};
    static const httpd_uri_t favicon = {
        .uri = "/favicon.ico", .method = HTTP_GET,
        .handler = web_favicon_handler, .user_ctx = NULL};
    static const httpd_uri_t features = {
        .uri = "/api/features", .method = HTTP_GET,
        .handler = web_features_handler, .user_ctx = NULL};
    static const httpd_uri_t battery = {
        .uri = "/api/battery", .method = HTTP_GET,
        .handler = web_battery_handler, .user_ctx = NULL};
    static const httpd_uri_t telemetry = {
        .uri = "/api/telemetry", .method = HTTP_GET,
        .handler = web_telemetry_handler, .user_ctx = NULL};
    static const httpd_uri_t control = {
        .uri = "/api/control", .method = HTTP_POST,
        .handler = web_control_handler, .user_ctx = NULL};
    static const httpd_uri_t controlWs = {
        .uri = "/ws/control", .method = HTTP_GET,
        .handler = web_control_ws_handler, .user_ctx = NULL,
        .is_websocket = true};

    REGISTER_WEB_URI(root);
    REGISTER_WEB_URI(page);
    REGISTER_WEB_URI(favicon);
#if CONFIG_USING_CAMERA
    static const httpd_uri_t camera = {
        .uri = "/api/camera", .method = HTTP_GET,
        .handler = web_camera_status_handler, .user_ctx = NULL};
    REGISTER_WEB_URI(camera);
#endif
    REGISTER_WEB_URI(features);
    REGISTER_WEB_URI(battery);
    REGISTER_WEB_URI(telemetry);
    REGISTER_WEB_URI(control);
    REGISTER_WEB_URI(controlWs);
#undef REGISTER_WEB_URI
}


#if CONFIG_USING_CAMERA
static httpd_handle_t web_stream_server_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 81;
    config.ctrl_port = 32769;
    config.max_uri_handlers = 1;
    /* Only one browser video stream is supported. Keep the remaining lwIP
     * descriptors available to the control/OTA server and UDP transport. */
    config.max_open_sockets = 2;
#if !CONFIG_FREERTOS_UNICORE
    config.core_id = 0;
#endif
    config.lru_purge_enable = true;

    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) != ESP_OK)
    {
        return NULL;
    }

    static const httpd_uri_t videoWs = {
        .uri = "/ws/video", .method = HTTP_GET,
        .handler = web_video_ws_handler, .user_ctx = NULL,
        .is_websocket = true};
    if (httpd_register_uri_handler(server, &videoWs) != ESP_OK)
    {
        httpd_stop(server);
        return NULL;
    }
    return server;
}
#endif

#endif

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *) event_data;
        DEBUG_PRINT_LOCAL("station" MACSTR "join, AID=%d", MAC2STR(event->mac), event->aid);

        if (NULL == ota_server)
        {
            ota_server = start_web_ota_server();
#if WIFI_WEB_REMOTE_ENABLE
            if (ota_server)
            {
                web_remote_register_handlers(ota_server);
            }
#endif
        }
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *) event_data;
        DEBUG_PRINT_LOCAL("station" MACSTR "leave, AID=%d", MAC2STR(event->mac), event->aid);
        if (ota_server && !e_wifi_ap_any_connected())
        {
            stop_web_ota_server(ota_server);

            ota_server = NULL;
        }
#if CONFIG_USING_CAMERA
        if (!e_wifi_ap_any_connected())
        {
            if (stream_server)
            {
                httpd_handle_t srv = stream_server;
                stream_server = NULL;
#if WIFI_WEB_REMOTE_ENABLE && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
                if (webVideoClientMutex &&
                    xSemaphoreTake(webVideoClientMutex, M2T(50)) == pdTRUE)
                {
                    webVideoClientFd = -1;
                    webVideoClientGeneration++;
                    xSemaphoreGive(webVideoClientMutex);
                }
#endif
                httpd_stop(srv);
            }
            if (webFrameMutex && xSemaphoreTake(webFrameMutex, M2T(100)) == pdTRUE)
            {
                if (webFrameData != NULL)
                {
                    free(webFrameData);
                    webFrameData = NULL;
                    webFrameCapacity = 0U;
                    webFrameLength = 0U;
                }
                xSemaphoreGive(webFrameMutex);
            }
            if (s_webVideoTaskHandle)
            {
                xTaskNotifyGive(s_webVideoTaskHandle);
            }
        }
#endif
    }
}

bool wifiTest(void)
{
    return isInit;
};

bool wifiGetDataBlocking(UDPPacket *in)
{
    /* command step - receive  
      from udp rx queue */
    while (xQueueReceive(udpDataRx, in, portMAX_DELAY) != pdTRUE) {
        vTaskDelay(M2T(10));
    }; // Don't return until we get some data on the UDP

    return true;
};

bool wifiSendData(uint32_t size, uint8_t *data)
{
    UDPPacket outStage = {0};
    outStage.size = size;
    memcpy(outStage.data, data, size);
    // Dont' block when sending
    return (xQueueSend(udpDataTx, &outStage, M2T(100)) == pdTRUE);
};

static esp_err_t udp_server_create(void *arg)
{
    if (isUDPInit){
        return ESP_OK;
    }

    static struct sockaddr_in dest_addr = {0};
    dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(UDP_SERVER_PORT);

    sock_ctl = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock_ctl < 0) {
        DEBUG_PRINT_LOCAL("Unable to create socket: errno %d", errno);
        return ESP_FAIL;
    }
    DEBUG_PRINT_LOCAL("Socket created");

    int err = bind(sock_ctl, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err < 0) {
        DEBUG_PRINT_LOCAL("Socket unable to bind: errno %d", errno);
    }
    DEBUG_PRINT_LOCAL("Socket bound, port %d", UDP_SERVER_PORT);

    isUDPInit = true;
    return ESP_OK;
}
 


#define VIDEO_PORT         5000

#if CONFIG_USING_CAMERA
typedef struct
{
    struct in_addr addr;
    uint32_t tick;
    bool valid;
} video_client_info_t;

static xQueueHandle video_client_queue = NULL;

static struct sockaddr_in last_video_client = {0};
static bool last_video_client_valid = false;
#endif


static void udp_server_rx_task(void *pvParameters)
{
    socklen_t socklen = sizeof(source_addr);
    char rx_buffer[UDP_SERVER_BUFSIZE];
    UDPPacket inPacket = {0};

    while (true) {
        if(isUDPInit == false) {
            vTaskDelay(20);
            continue;
        }
        int len = recvfrom(sock_ctl, rx_buffer, sizeof(rx_buffer), 0, (struct sockaddr *)&source_addr, &socklen);
        /* command step - receive  01 from Wi-Fi UDP */
        if (len < 0) {
            DEBUG_PRINT_LOCAL("recvfrom failed: errno %d", errno);
            continue;
        } else if(len > WIFI_RX_TX_PACKET_SIZE) {
            DEBUG_PRINT_LOCAL("Received data length = %d > %d", len, WIFI_RX_TX_PACKET_SIZE);
            continue;
        } else {
            uint8_t cksum = rx_buffer[len - 1];
            //remove cksum, do not belong to CRTP
            //check packet
            if (cksum == calculate_cksum(rx_buffer, len - 1)) 
            {
                //PRINT_WIFI("cksum:%02x", cksum);

                #if CONFIG_USING_CAMERA
                struct sockaddr_in *src =  (struct sockaddr_in *)&source_addr;

                bool ip_changed = false;

                if (!last_video_client_valid)
                {
                    ip_changed = true;
                }
                else
                {
                    if (src->sin_addr.s_addr !=
                        last_video_client.sin_addr.s_addr)
                    {
                        ip_changed = true;
                    }
                } 

                if (ip_changed)
                {
                    video_client_info_t client =
                    {
                        .addr = src->sin_addr,
                        .valid = true,
                    };

                    xQueueOverwrite(
                        video_client_queue,
                        &client);

                    last_video_client = *src;
                    last_video_client_valid = true;

                    PRINT_WIFI("New video client: %s", inet_ntoa(src->sin_addr));
                }
                #endif

                //copy part of the UDP packet, the size not include cksum
                inPacket.size = len - 1;
                memcpy(inPacket.data, rx_buffer, inPacket.size);
                xQueueSend(udpDataRx, &inPacket, M2T(10));
                lastUdpControlTick = xTaskGetTickCount();
                if(!isUDPConnected) isUDPConnected = true;
            }else{
                PRINT_WIFI("udp packet cksum unmatched");
            }

#ifdef DEBUG_UDP
            printf("\nReceived size = %d cksum = %02X\n", inPacket.size, cksum);
            for (size_t i = 0; i < inPacket.size; i++) {
                printf("%02X ", inPacket.data[i]);
            }
            printf("\n");
#endif
        }
    }
}

static void udp_server_tx_task(void *pvParameters)
{
    UDPPacket outPacket = {0};
    while (TRUE) {
        if(isUDPInit == false) {
            vTaskDelay(20);
            continue;
        }
        if ((xQueueReceive(udpDataTx, &outPacket, portMAX_DELAY) == pdTRUE) && isUDPConnected) {
            // append cksum to the packet
            outPacket.data[outPacket.size] = calculate_cksum(outPacket.data, outPacket.size);
            outPacket.size += 1;

            int err = sendto(sock_ctl, outPacket.data, outPacket.size, 0, (struct sockaddr *)&source_addr, sizeof(source_addr));
            if (err < 0) {
                //DEBUG_PRINT_LOCAL("Error occurred during sending: errno %d", errno);
                continue;
            }
#ifdef DEBUG_UDP
            printf("\nSend size = %d checksum = %02X\n", outPacket.size, outPacket.data[outPacket.size - 1]);
            for (size_t i = 0; i < outPacket.size; i++) {
                printf("%02X ", outPacket.data[i]);
            }
            printf("\n");
#endif
        }
    }
}
 
#if CONFIG_USING_CAMERA
#include "esp_camera.h"

// OV2640标准引脚配置
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET 43   //software reset will be performed
#define CAM_PIN_VSYNC 44
#define CAM_PIN_HREF 2
#define CAM_PIN_PCLK 16
#define CAM_PIN_XCLK 6//-1
#define CAM_PIN_SIOD 38
#define CAM_PIN_SIOC 39
#define CAM_PIN_D0 18
#define CAM_PIN_D1 9
#define CAM_PIN_D2 46
#define CAM_PIN_D3 8
#define CAM_PIN_D4 17
#define CAM_PIN_D5 15
#define CAM_PIN_D6 7
#define CAM_PIN_D7 48

static camera_config_t camera_config = {
    .pin_pwdn = CAM_PIN_PWDN,
    .pin_reset = CAM_PIN_RESET,
    .pin_xclk = CAM_PIN_XCLK,
    .pin_sccb_sda = CAM_PIN_SIOD,
    .pin_sccb_scl = CAM_PIN_SIOC,

    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,
    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href = CAM_PIN_HREF,
    .pin_pclk = CAM_PIN_PCLK,

    .xclk_freq_hz = 13333333,
    .ledc_timer = LEDC_TIMER_1,
    .ledc_channel = LEDC_CHANNEL_1,
    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_QVGA,
    .jpeg_quality = 18,
    .fb_count = 2,
    .fb_location = CAMERA_FB_IN_DRAM,
    .grab_mode = CAMERA_GRAB_LATEST,
};


esp_err_t camera_init(void)
{
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Camera Init Failed");
        return -1;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL)
    {
        /* Prevent indoor/low-light auto-exposure dummy-line insertion (aec2)
         * from dropping hardware VSYNC rate below 30 FPS; allow 32x AGC gain
         * instead so 35-38 FPS cadence stays rock-solid indoors. */
        if (s->set_gainceiling)
        {
            s->set_gainceiling(s, GAINCEILING_32X);
        }
        if (s->set_aec2)
        {
            s->set_aec2(s, 0);
        }
    }

    return err;
}

/*
 * The JPEG-over-UDP framing and packet transmission approach below is based
 * in part on esp-image-transmission-car by bob521yang:
 * https://gitee.com/bob521yang/esp-image-transmission-car
 *
 * Copyright (c) 2025 bob521yang
 * Licensed under the MIT License. See THIRD_PARTY_NOTICES.md in the project
 * root for the complete copyright and permission notice.
 */
typedef struct __attribute__((packed))
{
    uint32_t frame_id;      // 帧ID
    uint32_t total_size;    // JPEG总大小
    uint16_t total_packets; // 总包数
    uint16_t seq_num;       // 当前包序号
    uint16_t data_len;      // 当前包数据长度
} packet_header_t;
 
#define MAX_PACKET_SIZE    1400
#endif
 

static void ram_log_boot_stage(const char *stage)
{
    const size_t dramFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dramMin = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dramBlk = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dramTot = heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dmaFree = heap_caps_get_free_size(MALLOC_CAP_DMA);
    const size_t dmaBlk = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
    const size_t iram32Free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_32BIT);
    const unsigned dramUsed = (dramTot >= dramFree) ? (unsigned)(dramTot - dramFree) : 0U;
    ESP_LOGI(TAG,
             "[RAM_BOOT] %-14s | dram=%u(min=%u,blk=%u,tot=%u,used=%u) | dma=%u(blk=%u) iram32=%u",
             stage,
             (unsigned)dramFree, (unsigned)dramMin, (unsigned)dramBlk,
             (unsigned)dramTot, dramUsed,
             (unsigned)dmaFree, (unsigned)dmaBlk, (unsigned)iram32Free);
}

#if CONFIG_USING_CAMERA
static void ram_diag_periodic_log(TickType_t *lastLogTick)
{
    const TickType_t now = xTaskGetTickCount();
    if (*lastLogTick == 0)
    {
        *lastLogTick = now;
        return;
    }
    const uint32_t elapsedMs = (uint32_t)T2M(now - *lastLogTick);
    if (elapsedMs < 3000U)
    {
        return;
    }
    *lastLogTick = now;

    const size_t dramFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dramMin = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dramBlk = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dramTot = heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dmaFree = heap_caps_get_free_size(MALLOC_CAP_DMA);
    const size_t dmaBlk = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
    const size_t iram32Free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_32BIT);
    const unsigned dramUsed = (dramTot >= dramFree) ? (unsigned)(dramTot - dramFree) : 0U;
    const unsigned fragPct = (dramFree > 0U && dramBlk <= dramFree)
                                 ? (unsigned)(100U - (unsigned)(((uint64_t)dramBlk * 100ULL) / (uint64_t)dramFree))
                                 : 0U;

    unsigned staNum = 0U;
    wifi_sta_list_t staList;
    if (esp_wifi_ap_get_sta_list(&staList) == ESP_OK && staList.num > 0)
    {
        staNum = (unsigned)staList.num;
    }

    int wsFd = -1;
#if WIFI_WEB_REMOTE_ENABLE && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
    wsFd = webVideoClientFd;
#endif

    const unsigned stkVid = s_udpVideoTaskHandle
                                ? (unsigned)(uxTaskGetStackHighWaterMark(s_udpVideoTaskHandle) * sizeof(StackType_t))
                                : 0U;
    const unsigned stkWs = s_webVideoTaskHandle
                               ? (unsigned)(uxTaskGetStackHighWaterMark(s_webVideoTaskHandle) * sizeof(StackType_t))
                               : 0U;
    const unsigned stkRx = s_udpRxTaskHandle
                               ? (unsigned)(uxTaskGetStackHighWaterMark(s_udpRxTaskHandle) * sizeof(StackType_t))
                               : 0U;
    const unsigned stkTx = s_udpTxTaskHandle
                               ? (unsigned)(uxTaskGetStackHighWaterMark(s_udpTxTaskHandle) * sizeof(StackType_t))
                               : 0U;

    const uint32_t capCnt = __atomic_exchange_n(&s_vidDiagCapFrames, 0U, __ATOMIC_RELAXED);
    const uint32_t capBytes = __atomic_exchange_n(&s_vidDiagCapBytes, 0U, __ATOMIC_RELAXED);
    const uint32_t capMaxDt = __atomic_exchange_n(&s_vidDiagCapMaxDtMs, 0U, __ATOMIC_RELAXED);
    const uint32_t capOver40 = __atomic_exchange_n(&s_vidDiagCapOver40Ms, 0U, __ATOMIC_RELAXED);
    const uint32_t udpCnt = __atomic_exchange_n(&s_vidDiagUdpFrames, 0U, __ATOMIC_RELAXED);
    const uint32_t udpErr = __atomic_exchange_n(&s_vidDiagUdpErrs, 0U, __ATOMIC_RELAXED);
    const uint32_t webCnt = __atomic_exchange_n(&s_vidDiagWebFrames, 0U, __ATOMIC_RELAXED);
    const uint32_t webSup = __atomic_exchange_n(&s_vidDiagWebSuperseded, 0U, __ATOMIC_RELAXED);
    const uint32_t webErr = __atomic_exchange_n(&s_vidDiagWebErrs, 0U, __ATOMIC_RELAXED);

    const unsigned capFps10 = (elapsedMs > 0U) ? (unsigned)((capCnt * 10000ULL + elapsedMs / 2U) / elapsedMs) : 0U;
    const unsigned webFps10 = (elapsedMs > 0U) ? (unsigned)((webCnt * 10000ULL + elapsedMs / 2U) / elapsedMs) : 0U;
    const unsigned udpFps10 = (elapsedMs > 0U) ? (unsigned)((udpCnt * 10000ULL + elapsedMs / 2U) / elapsedMs) : 0U;
    const unsigned avgJpg = (capCnt > 0U) ? (unsigned)(capBytes / capCnt) : 0U;
    unsigned webInflight = 0U;
    unsigned webVack = 0U;
#if WIFI_WEB_REMOTE_ENABLE && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
    webInflight = (unsigned)(s_webSentSeq - s_webAckedSeq);
    webVack = s_webVackSeen ? 1U : 0U;
#endif

    ESP_LOGI(TAG,
             "[RAM_DIAG] up=%us sta=%u html=%u srv=%u/%u ws_fd=%d | "
             "dram=%u(min=%u,blk=%u,tot=%u,used=%u,frag=%u%%) dma=%u | "
             "cap=%u.%ufps(max=%ums,>40ms=%u,jpg=%uB) "
             "web=%u.%ufps(inf=%u,ack=%u,sup=%u,err=%u) "
             "udp=%u.%ufps(err=%u) | "
             "web_buf=%u+%uB stk=%u/%u/%u/%u",
             (unsigned)(T2M(now) / 1000U),
             staNum,
             (unsigned)__atomic_load_n(&s_ramDiagHtmlCount, __ATOMIC_RELAXED),
             (ota_server != NULL) ? 1U : 0U,
             (stream_server != NULL) ? 1U : 0U,
             wsFd,
             (unsigned)dramFree, (unsigned)dramMin, (unsigned)dramBlk,
             (unsigned)dramTot, dramUsed, fragPct,
             (unsigned)dmaFree,
             capFps10 / 10U, capFps10 % 10U, (unsigned)capMaxDt, (unsigned)capOver40, avgJpg,
             webFps10 / 10U, webFps10 % 10U, webInflight, webVack, (unsigned)webSup, (unsigned)webErr,
             udpFps10 / 10U, udpFps10 % 10U, (unsigned)udpErr,
             (unsigned)webFrameCapacity,
#if WIFI_WEB_REMOTE_ENABLE && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
             (unsigned)s_webSendPacketCap,
#else
             0U,
#endif
             stkVid, stkWs, stkRx, stkTx);
    (void)dmaBlk;
    (void)iram32Free;
}
#endif

bool e_wifi_ap_any_connected(void)
{
    wifi_mode_t r_mode;
    esp_wifi_get_mode(&r_mode);

    if ((r_mode != WIFI_MODE_APSTA) && (r_mode != WIFI_MODE_AP)) 
    {
        return false;
    }

    esp_err_t ret;
    wifi_sta_list_t list;
    
    ret = esp_wifi_ap_get_sta_list(&list);

    if (ret == ESP_OK) 
    {
        return list.num ? true : false;
    }  

    return false;
}

#if CONFIG_USING_CAMERA

static bool web_frame_publish(camera_fb_t *fb, uint32_t frameId)
{
#if WIFI_WEB_COMBINED_WS_ENABLE && WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
    if (!webFrameMutex || !fb || !fb->buf || fb->len == 0U)
#else
    const uint8_t *data = fb ? fb->buf : NULL;
    size_t length = fb ? fb->len : 0U;
#if WIFI_WEB_COMBINED_WS_ENABLE
    if (!webFrameMutex || !data || length == 0)
#elif WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
    if (!webFrameMutex || !data || length == 0 || length > 65535U || webVideoClientFd < 0)
#else
    if (webStreamClients == 0 || !webFrameMutex || !data || length == 0)
#endif
#endif
    {
        return false;
    }

    if (xSemaphoreTake(webFrameMutex, 0) != pdTRUE)
    {
        return false;
    }

#if WIFI_WEB_COMBINED_WS_ENABLE
#if WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
    if (!webFrameConsumerActive ||
        (webWsFrameId != UINT32_MAX && webWsFrameOffset < webFrameLength))
#else
    if (webWsFrameId != UINT32_MAX && webWsFrameOffset < webFrameLength)
#endif
    {
        xSemaphoreGive(webFrameMutex);
        return false;
    }
#endif

#if WIFI_WEB_COMBINED_WS_ENABLE && WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
    webFrameFb = fb;
    webFrameLength = fb->len;
    webFrameId = frameId;
    webFrameLastUseTick = xTaskGetTickCount();
#else
    if (length > webFrameCapacity)
    {
        const size_t targetCap = (length > WEB_FRAME_FIXED_CAP) ? length : WEB_FRAME_FIXED_CAP;
        uint8_t *newBuffer = (webFrameData == NULL)
                                 ? (uint8_t *)heap_caps_malloc(targetCap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
                                 : (uint8_t *)realloc(webFrameData, targetCap);
        if (!newBuffer)
        {
            xSemaphoreGive(webFrameMutex);
            return false;
        }
        webFrameData = newBuffer;
        webFrameCapacity = targetCap;
    }

#if WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
    /* Decoupled double-buffer staging: web_video_ws_task transmits from its
     * dedicated webVideoAsyncSend.packetData buffer, so webFrameData is NEVER
     * locked during TCP send(). If a prior staged frame was not yet consumed
     * because 2 frames are already in flight, overwrite it cleanly at source
     * so stale frames never pile up into a burst ("fake FPS"). */
    if (webFrameLength > 0U && webFrameId != webStagedConsumedId)
    {
        __atomic_fetch_add(&s_vidDiagWebSuperseded, 1U, __ATOMIC_RELAXED);
    }
#endif

    memcpy(webFrameData, data, length);
    webFrameLength = length;
    webFrameId = frameId;
#endif
    xSemaphoreGive(webFrameMutex);

#if WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
    if (s_webVideoTaskHandle)
    {
        xTaskNotifyGive(s_webVideoTaskHandle);
    }
#endif

#if WIFI_WEB_COMBINED_WS_ENABLE && WIFI_WEB_DIRECT_CAMERA_FB_ENABLE
    return true;
#else
    return false;
#endif
}

#if CONFIG_USING_CAMERA && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
static esp_err_t web_video_ws_handler(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    if (req->method == HTTP_GET)
    {
        int enabled = 1;
        /* Match CONFIG_LWIP_TCP_SND_BUF_DEFAULT (24 KB >= 2 * max QVGA JPEG),
         * guaranteeing 2 VACK-gated frames fit completely inside TCP_SND_BUF
         * with headroom for 3-DupACK Fast Retransmit and zero EAGAIN overflows. */
        int sendBufferSize = 24 * 1024;
        struct timeval sendTimeout = {.tv_sec = 0, .tv_usec = 200000};
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
        setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sendBufferSize, sizeof(sendBufferSize));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &sendTimeout, sizeof(sendTimeout));

        int oldFd = -1;
        if (webVideoClientMutex &&
            xSemaphoreTake(webVideoClientMutex, M2T(100)) == pdTRUE)
        {
            oldFd = webVideoClientFd;
            webVideoClientFd = fd;
            webVideoClientGeneration++;
            s_webSentSeq = 0U;
            s_webAckedSeq = 0U;
            s_webVackSeen = false;
            xSemaphoreGive(webVideoClientMutex);
        }
        if (oldFd >= 0 && oldFd != fd)
        {
            httpd_sess_trigger_close(req->handle, oldFd);
        }
        if (s_webVideoTaskHandle)
        {
            xTaskNotifyGive(s_webVideoTaskHandle);
        }
        return ESP_OK;
    }

    httpd_ws_frame_t frame = {0};
    esp_err_t result = httpd_ws_recv_frame(req, &frame, 0);
    if (result != ESP_OK)
    {
        return result;
    }

    if (frame.type == HTTPD_WS_TYPE_BINARY &&
        frame.len == sizeof(web_ws_vack_packet_t))
    {
        web_ws_vack_packet_t vack = {0};
        frame.payload = (uint8_t *)&vack;
        result = httpd_ws_recv_frame(req, &frame, sizeof(vack));
        if (result == ESP_OK && vack.magic == WEB_WS_VACK_MAGIC)
        {
            const uint32_t curAck = s_webAckedSeq;
            if ((int32_t)(vack.ack_frame_id - curAck) > 0)
            {
                s_webAckedSeq = vack.ack_frame_id;
            }
            s_webVackSeen = true;
            if (s_webVideoTaskHandle)
            {
                xTaskNotifyGive(s_webVideoTaskHandle);
            }
        }
        return result;
    }

    if (frame.len > 0U && frame.len <= 64U)
    {
        uint8_t discard[64];
        frame.payload = discard;
        (void)httpd_ws_recv_frame(req, &frame, sizeof(discard));
    }

    if (frame.type == HTTPD_WS_TYPE_CLOSE &&
        webVideoClientMutex &&
        xSemaphoreTake(webVideoClientMutex, M2T(10)) == pdTRUE)
    {
        bool closedActive = false;
        if (webVideoClientFd == fd)
        {
            webVideoClientFd = -1;
            webVideoClientGeneration++;
            closedActive = true;
        }
        xSemaphoreGive(webVideoClientMutex);
        if (closedActive)
        {
            if (webFrameMutex && xSemaphoreTake(webFrameMutex, M2T(20)) == pdTRUE)
            {
                if (webFrameData != NULL)
                {
                    free(webFrameData);
                    webFrameData = NULL;
                    webFrameCapacity = 0U;
                    webFrameLength = 0U;
                }
                xSemaphoreGive(webFrameMutex);
            }
            if (s_webVideoTaskHandle)
            {
                xTaskNotifyGive(s_webVideoTaskHandle);
            }
        }
    }
    return result;
}
#endif

#if WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
static void web_video_async_send_complete(esp_err_t result, int socket, void *arg)
{
    (void)socket;
    web_video_async_send_t *send = (web_video_async_send_t *)arg;
    send->result = result;
    send->sendErrno = errno;
    xSemaphoreGive((SemaphoreHandle_t)send->ownerTask);
}

static esp_err_t web_video_async_send_wait(httpd_handle_t server,
                                           int clientFd,
                                           httpd_ws_frame_t *frame,
                                           int *sendErrno)
{
    /* Use a dedicated binary semaphore for send completion so asynchronous
     * capture/VACK task notifications never collide with HTTPD completion. */
    static SemaphoreHandle_t s_asyncDoneSem = NULL;
    if (s_asyncDoneSem == NULL)
    {
        s_asyncDoneSem = xSemaphoreCreateBinary();
        if (s_asyncDoneSem == NULL)
        {
            *sendErrno = ENOMEM;
            return ESP_ERR_NO_MEM;
        }
    }
    (void)xSemaphoreTake(s_asyncDoneSem, 0);
    webVideoAsyncSend.ownerTask = (TaskHandle_t)s_asyncDoneSem;
    webVideoAsyncSend.result = ESP_FAIL;
    webVideoAsyncSend.sendErrno = 0;

    esp_err_t result = httpd_ws_send_data_async(server,
                                                clientFd,
                                                frame,
                                                web_video_async_send_complete,
                                                &webVideoAsyncSend);
    if (result != ESP_OK)
    {
        *sendErrno = 0;
        return result;
    }

    (void)xSemaphoreTake(s_asyncDoneSem, portMAX_DELAY);
    *sendErrno = webVideoAsyncSend.sendErrno;
    return webVideoAsyncSend.result;
}

static void web_video_ws_task(void *arg)
{
    (void)arg;
    uint32_t lastCapturedId = UINT32_MAX;
    uint32_t activeGeneration = 0U;
    TickType_t lastSendTick = 0;
    TickType_t lastSendErrorLogTick = 0;
    TickType_t lastRamDiagTick = xTaskGetTickCount();
    size_t sendPacketCap = 0U;

    while (true)
    {
        if (!camera_init_ok())
        {
            ram_diag_periodic_log(&lastRamDiagTick);
        }

        int clientFd = -1;
        uint32_t generation = 0U;
        if (webVideoClientMutex && xSemaphoreTake(webVideoClientMutex, M2T(10)) == pdTRUE)
        {
            clientFd = webVideoClientFd;
            generation = webVideoClientGeneration;
            xSemaphoreGive(webVideoClientMutex);
        }

        httpd_handle_t server = stream_server;
        if (clientFd < 0 || !server)
        {
            if (webVideoAsyncSend.packetData != NULL)
            {
                free(webVideoAsyncSend.packetData);
                webVideoAsyncSend.packetData = NULL;
                sendPacketCap = 0U;
                s_webSendPacketCap = 0U;
            }
            lastCapturedId = UINT32_MAX;
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(25));
            continue;
        }

        if (generation != activeGeneration)
        {
            activeGeneration = generation;
            lastCapturedId = UINT32_MAX;
            lastSendTick = xTaskGetTickCount();
        }

        /* Enforce 2-frame VACK sliding credit window so TCP_SND_BUF never
         * overflows (errno=11) and stale frames never queue into a burst. */
        uint32_t inflight = s_webSentSeq - s_webAckedSeq;
        if (inflight >= WEB_WS_MAX_INFLIGHT)
        {
            const TickType_t now = xTaskGetTickCount();
            const TickType_t fallbackWait = s_webVackSeen ? pdMS_TO_TICKS(140) : pdMS_TO_TICKS(32);
            if ((now - lastSendTick) >= fallbackWait)
            {
                /* Fallback credit release for legacy cached pages or after a
                 * prolonged 140 ms Wi-Fi stall so the stream self-recovers. */
                s_webAckedSeq = s_webSentSeq - 1U;
            }
            else
            {
                (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(12));
                continue;
            }
        }

        if (!webFrameMutex || xSemaphoreTake(webFrameMutex, M2T(10)) != pdTRUE)
        {
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
            continue;
        }

        if (webFrameLength == 0U || webFrameId == lastCapturedId || webFrameData == NULL)
        {
            xSemaphoreGive(webFrameMutex);
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(15));
            continue;
        }

        const size_t neededCap = sizeof(web_ws_packet_header_t) +
                                 ((webFrameLength > WEB_FRAME_FIXED_CAP) ? webFrameLength : WEB_FRAME_FIXED_CAP);
        if (neededCap > sendPacketCap)
        {
            uint8_t *newBuf = (webVideoAsyncSend.packetData == NULL)
                                  ? (uint8_t *)heap_caps_malloc(neededCap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
                                  : (uint8_t *)realloc(webVideoAsyncSend.packetData, neededCap);
            if (newBuf == NULL)
            {
                xSemaphoreGive(webFrameMutex);
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            webVideoAsyncSend.packetData = newBuf;
            sendPacketCap = neededCap;
            s_webSendPacketCap = neededCap;
        }

        const uint32_t capturedId = webFrameId;
        const size_t sendFrameLength = webFrameLength;
        const uint32_t wsSeq = s_webSentSeq + 1U;
        webStagedConsumedId = capturedId;

        web_ws_packet_header_t header = {
            .magic = WEB_WS_PACKET_MAGIC,
            .frame_id = wsSeq,
            .total_size = (uint32_t)sendFrameLength,
            .offset = 0U,
            .data_len = (uint16_t)sendFrameLength,
        };
        memcpy(webVideoAsyncSend.packetData, &header, sizeof(header));
        memcpy(webVideoAsyncSend.packetData + sizeof(header), webFrameData, sendFrameLength);
        xSemaphoreGive(webFrameMutex);

        s_webSentSeq = wsSeq;
        lastSendTick = xTaskGetTickCount();

        httpd_ws_frame_t wsFrame = {
            .final = true,
            .fragmented = false,
            .type = HTTPD_WS_TYPE_BINARY,
            .payload = webVideoAsyncSend.packetData,
            .len = sizeof(header) + sendFrameLength,
        };

        int sendErrno = 0;
        const esp_err_t result = web_video_async_send_wait(server, clientFd, &wsFrame, &sendErrno);
        if (result == ESP_OK)
        {
            lastCapturedId = capturedId;
            __atomic_fetch_add(&s_vidDiagWebFrames, 1U, __ATOMIC_RELAXED);
        }
        else
        {
            __atomic_fetch_add(&s_vidDiagWebErrs, 1U, __ATOMIC_RELAXED);
            if (webVideoClientMutex && xSemaphoreTake(webVideoClientMutex, M2T(10)) == pdTRUE)
            {
                bool closeCurrentClient = false;
                const TickType_t now = xTaskGetTickCount();
                if ((now - lastSendErrorLogTick) >= pdMS_TO_TICKS(1000))
                {
                    lastSendErrorLogTick = now;
                    DEBUG_PRINTW("VIDEO_WS send failed, retire client: fd=%d seq=%lu errno=%d result=%s\n",
                                 clientFd, (unsigned long)wsSeq, sendErrno, esp_err_to_name(result));
                }
                if (webVideoClientGeneration == generation && webVideoClientFd == clientFd)
                {
                    webVideoClientFd = -1;
                    webVideoClientGeneration++;
                    closeCurrentClient = true;
                }
                xSemaphoreGive(webVideoClientMutex);
                if (closeCurrentClient)
                {
                    httpd_sess_trigger_close(server, clientFd);
                }
            }
        }
    }
}
#endif

static uint8_t s_udpVideoPacket[MAX_PACKET_SIZE];

static void udp_send_camera_fb_task(void *pvParameters)
{
    int sock = -1;
    uint32_t frame_id = 0;
    TickType_t lastRamDiagTick = xTaskGetTickCount();

    struct sockaddr_in dest_addr = {0}; 
    
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(VIDEO_PORT);

    video_client_info_t current_client =
    {
        .valid = false
    }; 

    while (1)
    { 
        ram_diag_periodic_log(&lastRamDiagTick);
        video_client_info_t new_client;

        if (xQueueReceive(
                video_client_queue,
                &new_client,
                0) == pdTRUE)
        {
            
            current_client = new_client;

            ESP_LOGI(TAG, "Switch video client");

            if (sock >= 0)
            {
                shutdown(sock, 0);
                close(sock);
                sock = -1;
            }
        }

        if (!e_wifi_ap_any_connected())
        {
            current_client.valid = false;
            last_video_client_valid = false;
            isUDPConnected = false;

            if (sock >= 0)
            {
                shutdown(sock, 0);
                close(sock);
                sock = -1;
            }

            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (current_client.valid &&
            T2M(xTaskGetTickCount() - lastUdpControlTick) >=
                UDP_CONTROLLER_TIMEOUT_MS)
        {
            ESP_LOGW(TAG, "UDP controller timeout, wait for reconnect");

            current_client.valid = false;
            last_video_client_valid = false;
            isUDPConnected = false;

            if (sock >= 0)
            {
                shutdown(sock, 0);
                close(sock);
                sock = -1;
            }
        }
 
        if (current_client.valid && sock < 0)
        {
            if (!e_wifi_ap_any_connected())
            {
                vTaskDelay(pdMS_TO_TICKS(100));

                continue;
            }

            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

            if (sock < 0)
            {
                ESP_LOGE(TAG,
                         "socket create failed errno=%d",
                         errno);

                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }

            struct timeval timeout = {
                .tv_sec = 1,
                .tv_usec = 0};

            setsockopt(sock,
                       SOL_SOCKET,
                       SO_SNDTIMEO,
                       &timeout,
                       sizeof(timeout));

            ESP_LOGI(TAG, "UDP socket created");
        }

        bool hasWebConsumer = (webStreamClients > 0U);
#if WIFI_WEB_REMOTE_ENABLE && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
        if (webVideoClientFd >= 0)
        {
            hasWebConsumer = true;
        }
#endif
        const bool hasUdpConsumer = current_client.valid && (sock >= 0);
        if (!hasUdpConsumer && !hasWebConsumer)
        {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        camera_fb_t *fb = esp_camera_fb_get();

        if (fb == NULL)
        {
            ESP_LOGE(TAG, "Camera capture failed");
 
            packet_header_t header =
            {
                .frame_id = -1,
                .total_size = 0,
                .total_packets = 0,
                .seq_num = 0,
                .data_len = 0,
            };

            memcpy(s_udpVideoPacket,
                   &header,
                   sizeof(header)); 

            dest_addr.sin_addr = current_client.addr;   

            if (current_client.valid && sock >= 0)
            {
                int ret =
                    sendto(sock,
                           s_udpVideoPacket,
                           sizeof(header) + header.data_len,
                           0,
                           (struct sockaddr *)&dest_addr,
                           sizeof(dest_addr));

                if (ret < 0)
                {
                    ESP_LOGE(TAG,
                             "VIDEO: send failed errno=%d",
                             errno);
                }
            } 

            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        /*
         * 检查JPEG头
         */
        if ((fb->len < 2) ||
            (fb->buf[0] != 0xFF) ||
            (fb->buf[1] != 0xD8))
        {
            ESP_LOGW(TAG, "Invalid JPEG");

            esp_camera_fb_return(fb);

            continue;
        }

        size_t max_data_per_packet =
            MAX_PACKET_SIZE -
            sizeof(packet_header_t);

        uint16_t total_packets =
            (fb->len + max_data_per_packet - 1) /
            max_data_per_packet;

        bool send_failed = false;
        int send_errno = 0;

        if (current_client.valid && sock >= 0)
        {
            for (uint16_t seq = 0;
                 seq < total_packets;
                 seq++)
            {
                packet_header_t header =
                {
                    .frame_id = frame_id,
                    .total_size = fb->len,
                    .total_packets = total_packets,
                    .seq_num = seq,
                    .data_len = (seq == (total_packets - 1)) ? (fb->len - seq * max_data_per_packet) : max_data_per_packet,
                };

                memcpy(s_udpVideoPacket,
                       &header,
                       sizeof(header));

                memcpy(s_udpVideoPacket + sizeof(header),
                       fb->buf + seq * max_data_per_packet,
                       header.data_len);

            #if 1
            dest_addr.sin_addr = current_client.addr; 
            #else
            dest_addr.sin_addr.s_addr = inet_addr("192.168.43.43");
            #endif

            //PRINT_WIFI("sendto : %s", inet_ntoa(dest_addr.sin_addr));

                int ret =
                    sendto(sock,
                           s_udpVideoPacket,
                           sizeof(header) + header.data_len,
                           0,
                           (struct sockaddr *)&dest_addr,
                           sizeof(dest_addr));

                if (ret < 0)
                {
                    send_errno = errno;
                    __atomic_fetch_add(&s_vidDiagUdpErrs, 1U, __ATOMIC_RELAXED);
                    ESP_LOGE(TAG,
                             "VIDEO: send failed errno=%d",
                             send_errno);

                    send_failed = true;
                    break;
                }

                /* Standard 4-5 KB QVGA frames fit in 3-4 packets and transmit
                 * immediately without extra tick latency; yield only on large
                 * multi-packet bursts (>8 packets). */
                if (total_packets > 8U && (seq & 3U) == 3U)
                {
                    vTaskDelay(1);
                }
            }
            if (!send_failed)
            {
                __atomic_fetch_add(&s_vidDiagUdpFrames, 1U, __ATOMIC_RELAXED);
            }
        }

        {
            static TickType_t s_prevCapTick = 0;
            const TickType_t capNow = xTaskGetTickCount();
            if (s_prevCapTick != 0)
            {
                const uint32_t dtMs = (uint32_t)T2M(capNow - s_prevCapTick);
                if (dtMs < 500U)
                {
                    uint32_t curMax = __atomic_load_n(&s_vidDiagCapMaxDtMs, __ATOMIC_RELAXED);
                    if (dtMs > curMax)
                    {
                        __atomic_store_n(&s_vidDiagCapMaxDtMs, dtMs, __ATOMIC_RELAXED);
                    }
                    if (dtMs > 40U)
                    {
                        __atomic_fetch_add(&s_vidDiagCapOver40Ms, 1U, __ATOMIC_RELAXED);
                    }
                }
            }
            s_prevCapTick = capNow;
            __atomic_fetch_add(&s_vidDiagCapFrames, 1U, __ATOMIC_RELAXED);
            __atomic_fetch_add(&s_vidDiagCapBytes, (uint32_t)fb->len, __ATOMIC_RELAXED);
        }

#if WIFI_WEB_REMOTE_ENABLE
        bool webOwnsFrame = false;
        if (!current_client.valid)
        {
            webOwnsFrame = web_frame_publish(fb, frame_id);
        }
#else
        bool webOwnsFrame = false;
#endif
        if (!webOwnsFrame)
        {
            esp_camera_fb_return(fb);
        }

        if (send_failed)
        {
            if (send_errno == ENOMEM || send_errno == EAGAIN ||
                send_errno == EWOULDBLOCK)
            {
                vTaskDelay(pdMS_TO_TICKS(8));
            }
            else if (sock >= 0)
            {
                ESP_LOGW(TAG, "Recreate UDP socket");

                shutdown(sock, 0);
                close(sock);

                sock = -1;
                vTaskDelay(pdMS_TO_TICKS(2000));
            }

            continue;
        }

        frame_id++;
        /* No artificial 50 ms (20 FPS) software delay: esp_camera_fb_get()
         * blocks directly on the OV2640 hardware VSYNC queue (~37.5 FPS =
         * 26.7 ms), eliminating timer beat-frequency micro-stutters. */
    }

    if (sock >= 0)
    {
        shutdown(sock, 0);
        close(sock);
    }

    //end_task:
    
    vTaskDelete(NULL);
} 

#endif

#if CONFIG_USING_CAMERA && !CONFIG_FREERTOS_UNICORE
static void camera_init_core0_task(void *arg)
{
    SemaphoreHandle_t doneSem = (SemaphoreHandle_t)arg;
    camera_init_res = camera_init();
    xSemaphoreGive(doneSem);
    vTaskDelete(NULL);
}
#endif

void wifiInit(void)
{
    if (isInit) {
        return;
    }
    ram_log_boot_stage("1_pre_wifi");
    // This should probably be reduced to a CRTP packet size
    udpDataRx = xQueueCreate(16, sizeof(UDPPacket));
    DEBUG_QUEUE_MONITOR_REGISTER(udpDataRx);
    udpDataTx = xQueueCreate(16, sizeof(UDPPacket));
    DEBUG_QUEUE_MONITOR_REGISTER(udpDataTx);
#if CONFIG_USING_CAMERA
    video_client_queue = xQueueCreate(1,sizeof(video_client_info_t));
#if WIFI_WEB_REMOTE_ENABLE
    webFrameMutex = xSemaphoreCreateMutex();
#if WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
    webVideoClientMutex = xSemaphoreCreateMutex();
    ASSERT(webVideoClientMutex);
#endif
#endif
#endif
#if WIFI_WEB_REMOTE_ENABLE
    webControlMutex = xSemaphoreCreateMutex();
    ASSERT(webControlMutex);
    /* Commander WDT is the single source of truth for control loss.
     * Each accepted setpoint refreshes its timestamp; do not run a second
     * Wi-Fi-layer watchdog that can inject an independent zero-throttle packet. */
#endif

    esp_netif_t *ap_netif = NULL;
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ap_netif = esp_netif_create_default_wifi_ap();
    uint8_t mac[6];

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    /* Tiny-Drone operates purely as a SoftAP whose RX traffic during flight is
     * <1.5 KB/s of 15-32 B control packets. Right-size RX DMA & Block-ACK reorder
     * buffers while keeping TX buffers untouched for full video throughput. */
    if (cfg.static_rx_buf_num > 6)
    {
        cfg.static_rx_buf_num = 6;
    }
    if (cfg.dynamic_rx_buf_num > 16)
    {
        cfg.dynamic_rx_buf_num = 16;
    }
    if (cfg.rx_ba_win > 4)
    {
        cfg.rx_ba_win = 4;
    }
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                    ESP_EVENT_ANY_ID,
                    &wifi_event_handler,
                    NULL,
                    NULL));

    ESP_ERROR_CHECK(esp_wifi_get_mac(ESP_IF_WIFI_AP, mac));
    sprintf(WIFI_SSID, "%s_%02X%02X%02X%02X%02X%02X", CONFIG_WIFI_BASE_SSID, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    wifi_config_t wifi_config = {
        .ap = {
            .channel = WIFI_CH,
            .max_connection = WIFI_MAX_STA_CONN,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK,
        },
    };

    memcpy(wifi_config.ap.ssid, WIFI_SSID, strlen(WIFI_SSID) + 1) ;
    wifi_config.ap.ssid_len = strlen(WIFI_SSID);
    memcpy(wifi_config.ap.password, WIFI_PWD, strlen(WIFI_PWD) + 1) ;

    if (strlen(WIFI_PWD) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(ESP_IF_WIFI_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_channel(WIFI_CH, WIFI_SECOND_CHAN_NONE);   
    esp_netif_ip_info_t ip_info = {
        .ip.addr = ipaddr_addr("192.168.26.28"),
        .netmask.addr = ipaddr_addr("255.255.255.0"),
        .gw.addr      = ipaddr_addr("192.168.26.28"),
    };
    ESP_ERROR_CHECK(esp_netif_dhcps_stop(ap_netif));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(ap_netif, &ip_info));
    ESP_ERROR_CHECK(esp_netif_dhcps_start(ap_netif));
    DEBUG_PRINT_LOCAL("wifi_init_softap complete.SSID:%s password:%s", WIFI_SSID, WIFI_PWD);

    if (udp_server_create(NULL) == ESP_FAIL) {
        DEBUG_PRINT_LOCAL("UDP server create socket failed");
    } else {
        DEBUG_PRINT_LOCAL("UDP server create socket succeed");
    }
  
    const uint32_t udpRxStack = (UDP_RX_TASK_STACKSIZE > WIFI_UDP_RX_STACK_OPT) ? WIFI_UDP_RX_STACK_OPT : UDP_RX_TASK_STACKSIZE;
    const uint32_t udpTxStack = (UDP_TX_TASK_STACKSIZE > WIFI_UDP_TX_STACK_OPT) ? WIFI_UDP_TX_STACK_OPT : UDP_TX_TASK_STACKSIZE;
    xTaskCreate(udp_server_rx_task, UDP_RX_TASK_NAME, udpRxStack, NULL, UDP_RX_TASK_PRI, &s_udpRxTaskHandle);
    xTaskCreate(udp_server_tx_task, UDP_TX_TASK_NAME, udpTxStack, NULL, UDP_TX_TASK_PRI, &s_udpTxTaskHandle);
    ram_log_boot_stage("2_post_wifi");
       
    #if CONFIG_USING_CAMERA
#if !CONFIG_FREERTOS_UNICORE
    /* Execute esp_camera_init() on Core 0 so LCD_CAM VSYNC and GDMA RX EOF
     * hardware interrupts are allocated on Core 0 instead of Core 1. */
    if (xPortGetCoreID() != 0)
    {
        SemaphoreHandle_t camInitSem = xSemaphoreCreateBinary();
        if (camInitSem != NULL &&
            xTaskCreatePinnedToCore(camera_init_core0_task, "cam_init0", 3072U,
                                    camInitSem, 5, NULL, 0) == pdPASS)
        {
            xSemaphoreTake(camInitSem, portMAX_DELAY);
            vSemaphoreDelete(camInitSem);
        }
        else
        {
            if (camInitSem != NULL)
            {
                vSemaphoreDelete(camInitSem);
            }
            camera_init_res = camera_init();
        }
    }
    else
    {
        camera_init_res = camera_init();
    }
#else
    camera_init_res = camera_init();
#endif

    if (ESP_OK == camera_init_res)
    {
#if WIFI_WEB_REMOTE_ENABLE && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
#if !CONFIG_FREERTOS_UNICORE
        xTaskCreatePinnedToCore(web_video_ws_task, "web_video_ws", WIFI_WEB_VIDEO_WS_STACK_OPT, NULL, 4, &s_webVideoTaskHandle, 0);
#else
        xTaskCreate(web_video_ws_task, "web_video_ws", WIFI_WEB_VIDEO_WS_STACK_OPT, NULL, 4, &s_webVideoTaskHandle);
#endif
#endif
        /* Pin camera capture + UDP/Web staging to Core 0 at priority 4
         * (below flight sensors 5-6 & 1 kHz stabilizer 7 on Core 1, above
         * background tasks, co-located with cam_task, lwIP & Wi-Fi on Core 0). */
#if !CONFIG_FREERTOS_UNICORE
        xTaskCreatePinnedToCore(udp_send_camera_fb_task, "udp_send_camera", WIFI_UDP_VIDEO_TX_STACK_OPT, NULL, 4, &s_udpVideoTaskHandle, 0);
#else
        xTaskCreate(udp_send_camera_fb_task, "udp_send_camera", WIFI_UDP_VIDEO_TX_STACK_OPT, NULL, 4, &s_udpVideoTaskHandle);
#endif
    }
#if WIFI_WEB_REMOTE_ENABLE && WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE
    else
    {
#if !CONFIG_FREERTOS_UNICORE
        xTaskCreatePinnedToCore(web_video_ws_task, "web_video_ws", WIFI_WEB_VIDEO_WS_STACK_OPT, NULL, 3, &s_webVideoTaskHandle, 0);
#else
        xTaskCreate(web_video_ws_task, "web_video_ws", WIFI_WEB_VIDEO_WS_STACK_OPT, NULL, 3, &s_webVideoTaskHandle);
#endif
    }
#endif
    ram_log_boot_stage(camera_init_ok() ? "3_post_cam" : "3_cam_fail");

    #endif  
  
    isInit = true;
}
