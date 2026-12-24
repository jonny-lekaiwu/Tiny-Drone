#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <fcntl.h>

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
static TaskHandle_t s_udpVideoTaskHandle = NULL;
#endif

#define WEB_HTML_SEND_CHUNK_SIZE      2048U
#define WEB_FRAME_FIXED_CAP           13312U
#define WIFI_UDP_RX_STACK_OPT         2816U
#define WIFI_UDP_TX_STACK_OPT         2048U
#define WIFI_WEB_VIDEO_WS_STACK_OPT   3072U
#define WIFI_UDP_VIDEO_TX_STACK_OPT   5120U

/* The physical controller sends control packets continuously. If they stop,
 * retire its video destination instead of sending JPEG fragments forever to
 * a stale IP and exhausting lwIP pbufs (sendto errno=ENOMEM). */
#define UDP_CONTROLLER_TIMEOUT_MS 2000U

static esp_err_t udp_server_create(void *arg);
static void web_remote_register_handlers(httpd_handle_t server);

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
            const uint32_t clampedRem = (armedIdleRemMs > 6500U) ? 6500U : armedIdleRemMs;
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
static volatile uint32_t s_vidDiagUdpDrops = 0U;
static volatile uint32_t s_vidDiagUdpErrs = 0U;
static volatile uint32_t s_vidDiagWebFrames = 0U;
static volatile uint32_t s_vidDiagWebSuperseded = 0U;
static volatile uint32_t s_vidDiagWebErrs = 0U;
#endif

#if CONFIG_USING_CAMERA
#define WEB_WS_PACKET_MAGIC      0x44575654UL /* "TWVD" little-endian */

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

/* ============================================================================
 * 3-Lane Striped Non-Blocking Raw-Socket Port-81 RFC 6455 Video Engine
 *
 * Eliminates TCP Head-of-Line (HoL) Blocking & 1.5s TCP RTO freezes (0 FPS):
 *   - Browser videoWorker opens 3 parallel raw WebSocket lanes on port 81.
 *   - Each lane uses a compact 1-frame SO_SNDBUF (8,640 B = 6 * MSS) + global
 *     CONFIG_LWIP_TCP_RTO_TIME=200 ms.
 *   - Round-robin dispatch sends each VSYNC frame down the first immediately
 *     writable lane: if Lane k hits a Wi-Fi packet loss / TCP retransmission,
 *     subsequent frames immediately bypass Lane k via Lanes (k+1), (k+2) with
 *     ZERO stall and ZERO head-of-line blocking!
 *   - Any single lane stalled >= 240-260 ms (past one 200 ms TCP RTO attempt)
 *     is aborted cleanly via SO_LINGER={1,0} (0 us pbuf release) while
 *     surviving lanes keep streaming uninterrupted, and videoWorker
 *     transparently respawns the recycled lane in 80 ms.
 *   - Single shared 11.3 KB scratch buffer + small on-demand tail spill keeps
 *     steady free DRAM around ~72-88 KB.
 * ============================================================================ */
#define RAW_VIDEO_WS_PORT           81U
#define RAW_VIDEO_WS_LANES          3U
#define RAW_VIDEO_WS_SO_SNDBUF           11520
#define RAW_VIDEO_WS_TAIL_STALL_MS       320U
#define RAW_VIDEO_WS_IDLE_STALL_MS       340U
#define RAW_VIDEO_WS_ACK_DEADLINE_MS     380U
#define RAW_VIDEO_WS_SCRATCH_IDLE_FREE_MS 1500U
#define RAW_VIDEO_WS_FRAME_HDR           4U
#define RAW_VIDEO_WS_MIN_FREE_DRAM       8192U
#define VIDEO_STAGE_SCRATCH_BASE_CAP     14368U

typedef struct
{
    uint8_t stage;
    uint8_t opcode;
    uint8_t masked;
    uint8_t maskKey[4];
    uint8_t maskIdx;
    uint16_t extLenRem;
    uint32_t payloadLen;
    uint32_t payloadIdx;
    uint8_t pingPayload[125];
    uint8_t pingLen;
    bool pingPending;
    bool ackReceived;
} raw_ws_rx_parser_t;

typedef struct
{
    int fd;
    uint8_t *tailBuf;
    size_t tailLen;
    size_t tailOffset;
    uint8_t inFlight;
    TickType_t inFlightSinceTick;
    TickType_t lastProgressTick;
    TickType_t blockedSinceTick;
    raw_ws_rx_parser_t rx;
} raw_ws_lane_t;

static volatile bool s_webWantRawWsServer = false;
static volatile int s_rawWsListenFd = -1;
static raw_ws_lane_t s_rawWsLanes[RAW_VIDEO_WS_LANES];
static bool s_rawWsLanesInited = false;
static uint8_t *s_rawWsScratch = NULL;
static volatile size_t s_rawWsScratchCap = 0U;
static uint32_t s_rawWsSeq = 0U; /* Strictly monotonic across lane recycles */
static uint32_t s_rawWsRrCursor = 0U;
static volatile uint32_t s_vidDiagWebLaneRecycles = 0U;

static void raw_video_ws_init_lanes_once(void)
{
    if (!s_rawWsLanesInited)
    {
        for (size_t i = 0U; i < RAW_VIDEO_WS_LANES; i++)
        {
            memset(&s_rawWsLanes[i], 0, sizeof(s_rawWsLanes[i]));
            s_rawWsLanes[i].fd = -1;
        }
        s_rawWsLanesInited = true;
    }
}

static inline uint32_t ws_rol32(uint32_t v, unsigned int bits)
{
    return (v << bits) | (v >> (32U - bits));
}

static void ws_sha1_compute(const uint8_t *data, size_t len, uint8_t digest[20])
{
    uint32_t h0 = 0x67452301UL;
    uint32_t h1 = 0xEFCDAB89UL;
    uint32_t h2 = 0x98BADCFEUL;
    uint32_t h3 = 0x10325476UL;
    uint32_t h4 = 0xC3D2E1F0UL;

    const uint64_t bitLen = (uint64_t)len * 8ULL;
    const size_t rem = len & 63U;
    const size_t padBlocks = (rem < 56U) ? 1U : 2U;
    const size_t fullBlocks = (len >> 6);
    const size_t totalBlocks = fullBlocks + padBlocks;

    for (size_t blk = 0U; blk < totalBlocks; blk++)
    {
        uint8_t chunk[64];
        if (blk < fullBlocks)
        {
            memcpy(chunk, data + (blk << 6), 64U);
        }
        else
        {
            memset(chunk, 0, sizeof(chunk));
            if (blk == fullBlocks)
            {
                if (rem > 0U)
                {
                    memcpy(chunk, data + (fullBlocks << 6), rem);
                }
                chunk[rem] = 0x80U;
            }
            if (blk + 1U == totalBlocks)
            {
                for (int b = 0; b < 8; b++)
                {
                    chunk[56 + b] = (uint8_t)((bitLen >> ((7 - b) * 8)) & 0xFFU);
                }
            }
        }

        uint32_t w[80];
        for (int i = 0; i < 16; i++)
        {
            w[i] = ((uint32_t)chunk[i * 4] << 24) |
                   ((uint32_t)chunk[i * 4 + 1] << 16) |
                   ((uint32_t)chunk[i * 4 + 2] << 8) |
                   ((uint32_t)chunk[i * 4 + 3]);
        }
        for (int i = 16; i < 80; i++)
        {
            w[i] = ws_rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1U);
        }

        uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
        for (int i = 0; i < 80; i++)
        {
            uint32_t f, k;
            if (i < 20)
            {
                f = (b & c) | ((~b) & d);
                k = 0x5A827999UL;
            }
            else if (i < 40)
            {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1UL;
            }
            else if (i < 60)
            {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDCUL;
            }
            else
            {
                f = b ^ c ^ d;
                k = 0xCA62C1D6UL;
            }
            const uint32_t temp = ws_rol32(a, 5U) + f + e + k + w[i];
            e = d;
            d = c;
            c = ws_rol32(b, 30U);
            b = a;
            a = temp;
        }
        h0 += a;
        h1 += b;
        h2 += c;
        h3 += d;
        h4 += e;
    }

    const uint32_t hs[5] = {h0, h1, h2, h3, h4};
    for (int i = 0; i < 5; i++)
    {
        digest[i * 4]     = (uint8_t)((hs[i] >> 24) & 0xFFU);
        digest[i * 4 + 1] = (uint8_t)((hs[i] >> 16) & 0xFFU);
        digest[i * 4 + 2] = (uint8_t)((hs[i] >> 8) & 0xFFU);
        digest[i * 4 + 3] = (uint8_t)(hs[i] & 0xFFU);
    }
}

static void ws_base64_encode20(const uint8_t in[20], char out[29])
{
    static const char tbl[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int o = 0;
    for (int i = 0; i < 18; i += 3)
    {
        const uint32_t v = ((uint32_t)in[i] << 16) |
                           ((uint32_t)in[i + 1] << 8) |
                           ((uint32_t)in[i + 2]);
        out[o++] = tbl[(v >> 18) & 0x3FU];
        out[o++] = tbl[(v >> 12) & 0x3FU];
        out[o++] = tbl[(v >> 6) & 0x3FU];
        out[o++] = tbl[v & 0x3FU];
    }
    const uint32_t tail = ((uint32_t)in[18] << 16) | ((uint32_t)in[19] << 8);
    out[o++] = tbl[(tail >> 18) & 0x3FU];
    out[o++] = tbl[(tail >> 12) & 0x3FU];
    out[o++] = tbl[(tail >> 6) & 0x3FU];
    out[o++] = '=';
    out[o] = '\0';
}

static void ws_compute_accept_key(const char *clientKey, char outAccept[29])
{
    static const char guid[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    uint8_t concat[104];
    size_t klen = strlen(clientKey);
    if (klen > 64U)
    {
        klen = 64U;
    }
    memcpy(concat, clientKey, klen);
    memcpy(concat + klen, guid, sizeof(guid) - 1U);
    uint8_t digest[20];
    ws_sha1_compute(concat, klen + sizeof(guid) - 1U, digest);
    ws_base64_encode20(digest, outAccept);
}

static bool ws_ascii_prefix_icase(const char *s, const char *prefix)
{
    while (*prefix)
    {
        char a = *s++;
        char b = *prefix++;
        if (a >= 'A' && a <= 'Z')
        {
            a = (char)(a + ('a' - 'A'));
        }
        if (b >= 'A' && b <= 'Z')
        {
            b = (char)(b + ('a' - 'A'));
        }
        if (a != b)
        {
            return false;
        }
    }
    return true;
}

static void raw_video_ws_abort_close(int fd)
{
    if (fd >= 0)
    {
        struct linger lg = {.l_onoff = 1, .l_linger = 0};
        (void)setsockopt(fd, SOL_SOCKET, SO_LINGER, &lg, sizeof(lg));
        close(fd);
    }
}

static unsigned raw_video_ws_active_lanes(int *firstFdOut)
{
    raw_video_ws_init_lanes_once();
    unsigned cnt = 0U;
    int firstFd = -1;
    for (size_t i = 0U; i < RAW_VIDEO_WS_LANES; i++)
    {
        if (s_rawWsLanes[i].fd >= 0)
        {
            if (firstFd < 0)
            {
                firstFd = s_rawWsLanes[i].fd;
            }
            cnt++;
        }
    }
    if (firstFdOut)
    {
        *firstFdOut = firstFd;
    }
    return cnt;
}

static size_t raw_video_ws_pending_tail_bytes(void)
{
    raw_video_ws_init_lanes_once();
    size_t sum = 0U;
    for (size_t i = 0U; i < RAW_VIDEO_WS_LANES; i++)
    {
        if (s_rawWsLanes[i].fd >= 0 &&
            s_rawWsLanes[i].tailBuf != NULL &&
            s_rawWsLanes[i].tailLen > s_rawWsLanes[i].tailOffset)
        {
            sum += (s_rawWsLanes[i].tailLen - s_rawWsLanes[i].tailOffset);
        }
    }
    return sum;
}

static void raw_video_ws_close_lane(size_t idx)
{
    raw_video_ws_init_lanes_once();
    if (idx >= RAW_VIDEO_WS_LANES)
    {
        return;
    }
    raw_ws_lane_t *ln = &s_rawWsLanes[idx];
    const int fd = ln->fd;
    ln->fd = -1;
    if (ln->tailBuf != NULL)
    {
        free(ln->tailBuf);
        ln->tailBuf = NULL;
    }
    ln->tailLen = 0U;
    ln->tailOffset = 0U;
    ln->inFlight = 0U;
    ln->inFlightSinceTick = 0;
    ln->blockedSinceTick = 0;
    memset(&ln->rx, 0, sizeof(ln->rx));
    if (fd >= 0)
    {
        raw_video_ws_abort_close(fd);
    }
    /* Do NOT free s_rawWsScratch here on transient 80ms lane reconnects!
     * Keeping the 13.3 KB scratch buffer pinned during active sessions
     * completely eliminates heap fragmentation (blk stays >= 31 KB). */
}

static uint8_t *video_stage_ensure_scratch(size_t requiredCap)
{
    const size_t targetCap = (requiredCap > VIDEO_STAGE_SCRATCH_BASE_CAP)
                                 ? requiredCap
                                 : VIDEO_STAGE_SCRATCH_BASE_CAP;
    if (targetCap > s_rawWsScratchCap || s_rawWsScratch == NULL)
    {
        uint8_t *newBuf = (s_rawWsScratch == NULL)
                              ? (uint8_t *)heap_caps_malloc(targetCap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
                              : (uint8_t *)realloc(s_rawWsScratch, targetCap);
        if (newBuf == NULL)
        {
            return NULL;
        }
        s_rawWsScratch = newBuf;
        s_rawWsScratchCap = targetCap;
    }
    return s_rawWsScratch;
}

static void raw_video_ws_free_scratch(void)
{
    if (s_rawWsScratch != NULL)
    {
        free(s_rawWsScratch);
        s_rawWsScratch = NULL;
        s_rawWsScratchCap = 0U;
    }
}

static void raw_video_ws_retire_all_clients(void)
{
    raw_video_ws_init_lanes_once();
    for (size_t i = 0U; i < RAW_VIDEO_WS_LANES; i++)
    {
        raw_video_ws_close_lane(i);
    }
}

static void raw_video_ws_stop_all(void)
{
    raw_video_ws_retire_all_clients();
    const int lfd = s_rawWsListenFd;
    s_rawWsListenFd = -1;
    if (lfd >= 0)
    {
        close(lfd);
    }
}

static void raw_video_ws_set_nonblock(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0)
    {
        flags = 0;
    }
    (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

static void raw_video_ws_ensure_listener_local(void)
{
    raw_video_ws_init_lanes_once();
    if (s_rawWsListenFd >= 0)
    {
        return;
    }
    int lfd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (lfd < 0)
    {
        return;
    }
    int reuse = 1;
    (void)setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(RAW_VIDEO_WS_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(lfd, (struct sockaddr *)&addr, sizeof(addr)) != 0 ||
        listen(lfd, 4) != 0)
    {
        close(lfd);
        return;
    }
    raw_video_ws_set_nonblock(lfd);
    s_rawWsListenFd = lfd;
}

static void raw_video_ws_try_accept(void)
{
    if (s_rawWsListenFd < 0)
    {
        return;
    }

    for (unsigned acceptIter = 0U; acceptIter < RAW_VIDEO_WS_LANES; acceptIter++)
    {
        struct sockaddr_in caddr;
        socklen_t clen = sizeof(caddr);
        int fd = accept(s_rawWsListenFd, (struct sockaddr *)&caddr, &clen);
        if (fd < 0)
        {
            break;
        }

        struct timeval tv = {.tv_sec = 0, .tv_usec = 120000};
        (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        (void)setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        char wsKey[64] = {0};
        char lineBuf[192];
        size_t lineLen = 0U;
        size_t totalRead = 0U;
        uint32_t endWin = 0U;
        bool headerDone = false;

        while (!headerDone && totalRead < 4096U)
        {
            char chunk[128];
            int n = recv(fd, chunk, sizeof(chunk), 0);
            if (n <= 0)
            {
                break;
            }
            totalRead += (size_t)n;
            for (int i = 0; i < n; i++)
            {
                const char ch = chunk[i];
                endWin = (endWin << 8) | (uint8_t)ch;
                if (ch == '\n')
                {
                    while (lineLen > 0U &&
                           (lineBuf[lineLen - 1U] == '\r' ||
                            lineBuf[lineLen - 1U] == ' ' ||
                            lineBuf[lineLen - 1U] == '\t'))
                    {
                        lineLen--;
                    }
                    lineBuf[lineLen] = '\0';
                    if (ws_ascii_prefix_icase(lineBuf, "Sec-WebSocket-Key:"))
                    {
                        const char *val = lineBuf + 18;
                        while (*val == ' ' || *val == '\t')
                        {
                            val++;
                        }
                        size_t vlen = strlen(val);
                        if (vlen > 0U && vlen < sizeof(wsKey))
                        {
                            memcpy(wsKey, val, vlen + 1U);
                        }
                    }
                    lineLen = 0U;
                }
                else if (ch != '\r' && lineLen + 1U < sizeof(lineBuf))
                {
                    lineBuf[lineLen++] = ch;
                }

                if (endWin == 0x0D0A0D0AUL)
                {
                    headerDone = true;
                    break;
                }
            }
        }

        if (!headerDone || wsKey[0] == '\0')
        {
            raw_video_ws_abort_close(fd);
            continue;
        }

        char acceptKey[29];
        ws_compute_accept_key(wsKey, acceptKey);

        char resp[160];
        const int respLen = snprintf(resp, sizeof(resp),
                                     "HTTP/1.1 101 Switching Protocols\r\n"
                                     "Upgrade: websocket\r\n"
                                     "Connection: Upgrade\r\n"
                                     "Sec-WebSocket-Accept: %s\r\n\r\n",
                                     acceptKey);
        if (respLen <= 0 || send(fd, resp, (size_t)respLen, 0) != respLen)
        {
            raw_video_ws_abort_close(fd);
            continue;
        }

        int nodelay = 1;
        int sndBuf = RAW_VIDEO_WS_SO_SNDBUF;
        (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
        (void)setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndBuf, sizeof(sndBuf));
        raw_video_ws_set_nonblock(fd);

        const TickType_t now = xTaskGetTickCount();
        size_t slot = RAW_VIDEO_WS_LANES;
        for (size_t i = 0U; i < RAW_VIDEO_WS_LANES; i++)
        {
            if (s_rawWsLanes[i].fd < 0)
            {
                slot = i;
                break;
            }
        }
        if (slot >= RAW_VIDEO_WS_LANES)
        {
            /* All 3 lanes occupied (e.g. browser refresh): evict the stalest lane */
            slot = 0U;
            uint32_t maxAge = 0U;
            for (size_t i = 0U; i < RAW_VIDEO_WS_LANES; i++)
            {
                const uint32_t age = (uint32_t)(now - s_rawWsLanes[i].lastProgressTick);
                if (s_rawWsLanes[i].tailBuf != NULL || age >= maxAge)
                {
                    maxAge = age;
                    slot = i;
                }
            }
            raw_video_ws_close_lane(slot);
        }

        s_rawWsLanes[slot].fd = fd;
        s_rawWsLanes[slot].inFlight = 0U;
        s_rawWsLanes[slot].inFlightSinceTick = 0;
        s_rawWsLanes[slot].lastProgressTick = now;
        s_rawWsLanes[slot].blockedSinceTick = 0;
    }
}

static bool raw_ws_rx_feed_bytes(raw_ws_rx_parser_t *p, const uint8_t *buf, size_t len)
{
    for (size_t i = 0U; i < len; i++)
    {
        const uint8_t b = buf[i];
        switch (p->stage)
        {
        case 0U:
            p->opcode = (uint8_t)(b & 0x0FU);
            p->stage = 1U;
            break;
        case 1U:
        {
            p->masked = (uint8_t)((b >> 7) & 1U);
            const uint8_t len7 = (uint8_t)(b & 0x7FU);
            p->payloadLen = 0U;
            p->payloadIdx = 0U;
            p->maskIdx = 0U;
            if (len7 < 126U)
            {
                p->payloadLen = len7;
                if (!p->masked && p->payloadLen == 0U)
                {
                    if (p->opcode == 0x1U || p->opcode == 0x2U)
                    {
                        p->ackReceived = true;
                    }
                    p->stage = 0U;
                }
                else
                {
                    p->stage = p->masked ? 3U : 4U;
                }
            }
            else if (len7 == 126U)
            {
                p->extLenRem = 2U;
                p->stage = 2U;
            }
            else
            {
                return false;
            }
            if (p->opcode == 0x8U)
            {
                return false;
            }
            break;
        }
        case 2U:
            p->payloadLen = (p->payloadLen << 8) | b;
            p->extLenRem--;
            if (p->extLenRem == 0U)
            {
                if (p->payloadLen > 256U)
                {
                    return false;
                }
                p->stage = p->masked ? 3U : (p->payloadLen ? 4U : 0U);
            }
            break;
        case 3U:
            p->maskKey[p->maskIdx++] = b;
            if (p->maskIdx == 4U)
            {
                if (p->payloadLen == 0U)
                {
                    if (p->opcode == 0x9U)
                    {
                        p->pingLen = 0U;
                        p->pingPending = true;
                    }
                    else if (p->opcode == 0x1U || p->opcode == 0x2U)
                    {
                        p->ackReceived = true;
                    }
                    p->stage = 0U;
                }
                else
                {
                    p->stage = 4U;
                }
            }
            break;
        case 4U:
        {
            const uint8_t unmasked = p->masked ? (uint8_t)(b ^ p->maskKey[p->payloadIdx & 3U]) : b;
            if (p->opcode == 0x9U && p->payloadIdx < sizeof(p->pingPayload))
            {
                p->pingPayload[p->payloadIdx] = unmasked;
            }
            p->payloadIdx++;
            if (p->payloadIdx >= p->payloadLen)
            {
                if (p->opcode == 0x9U && p->payloadLen <= sizeof(p->pingPayload))
                {
                    p->pingLen = (uint8_t)p->payloadLen;
                    p->pingPending = true;
                }
                else if (p->opcode == 0x1U || p->opcode == 0x2U)
                {
                    p->ackReceived = true;
                }
                p->stage = 0U;
            }
            break;
        }
        default:
            p->stage = 0U;
            break;
        }
    }
    return true;
}

static void raw_video_ws_flush_lane(size_t idx)
{
    raw_ws_lane_t *ln = &s_rawWsLanes[idx];
    if (ln->fd < 0 || ln->tailBuf == NULL || ln->tailOffset >= ln->tailLen)
    {
        return;
    }

    const TickType_t now = xTaskGetTickCount();
    const size_t rem = ln->tailLen - ln->tailOffset;
    const int sent = send(ln->fd, ln->tailBuf + ln->tailOffset, rem, MSG_DONTWAIT);
    if (sent > 0)
    {
        ln->tailOffset += (size_t)sent;
        ln->lastProgressTick = now;
        ln->blockedSinceTick = 0;
        if (ln->tailOffset >= ln->tailLen)
        {
            free(ln->tailBuf);
            ln->tailBuf = NULL;
            ln->tailLen = 0U;
            ln->tailOffset = 0U;
            __atomic_fetch_add(&s_vidDiagWebFrames, 1U, __ATOMIC_RELAXED);
        }
        return;
    }

    const int err = (sent < 0) ? errno : ECONNRESET;
    if (err == EAGAIN || err == EWOULDBLOCK || err == ENOMEM || err == EINTR)
    {
        if (ln->blockedSinceTick == 0)
        {
            ln->blockedSinceTick = now;
        }
        else if ((now - ln->blockedSinceTick) >= pdMS_TO_TICKS(RAW_VIDEO_WS_TAIL_STALL_MS))
        {
            /* Fast 240 ms stall recycle (after 200 ms TCP RTO window): free this
             * stalled lane's pbufs while sibling lanes stream uninterrupted! */
            __atomic_fetch_add(&s_vidDiagWebLaneRecycles, 1U, __ATOMIC_RELAXED);
            raw_video_ws_close_lane(idx);
        }
        return;
    }

    __atomic_fetch_add(&s_vidDiagWebErrs, 1U, __ATOMIC_RELAXED);
    raw_video_ws_close_lane(idx);
}

static void raw_video_ws_drain_all_lanes(void)
{
    raw_video_ws_init_lanes_once();
    for (size_t idx = 0U; idx < RAW_VIDEO_WS_LANES; idx++)
    {
        raw_ws_lane_t *ln = &s_rawWsLanes[idx];
        if (ln->fd < 0)
        {
            continue;
        }
        for (int iter = 0; iter < 3; iter++)
        {
            uint8_t rxBuf[128];
            int n = recv(ln->fd, rxBuf, sizeof(rxBuf), MSG_DONTWAIT);
            if (n == 0)
            {
                raw_video_ws_close_lane(idx);
                break;
            }
            if (n < 0)
            {
                const int err = errno;
                if (err != EAGAIN && err != EWOULDBLOCK && err != EINTR)
                {
                    raw_video_ws_close_lane(idx);
                }
                break;
            }
            if (!raw_ws_rx_feed_bytes(&ln->rx, rxBuf, (size_t)n))
            {
                raw_video_ws_close_lane(idx);
                break;
            }
        }

        if (ln->fd >= 0 && ln->rx.ackReceived)
        {
            ln->rx.ackReceived = false;
            ln->inFlight = 0U;
            ln->inFlightSinceTick = 0;
            ln->lastProgressTick = xTaskGetTickCount();
            if (ln->tailBuf == NULL)
            {
                ln->blockedSinceTick = 0;
            }
        }

        if (ln->fd >= 0 && ln->rx.pingPending && ln->tailBuf == NULL)
        {
            uint8_t pong[2 + sizeof(ln->rx.pingPayload)];
            pong[0] = 0x8AU;
            pong[1] = ln->rx.pingLen;
            if (ln->rx.pingLen > 0U)
            {
                memcpy(pong + 2, ln->rx.pingPayload, ln->rx.pingLen);
            }
            const size_t pongTotal = 2U + (size_t)ln->rx.pingLen;
            if (send(ln->fd, pong, pongTotal, MSG_DONTWAIT) == (int)pongTotal)
            {
                ln->rx.pingPending = false;
            }
        }

        if (ln->fd >= 0 && ln->tailBuf != NULL)
        {
            raw_video_ws_flush_lane(idx);
        }
    }
}

static void raw_video_ws_poll(bool allowWebServer)
{
    if (!allowWebServer)
    {
        raw_video_ws_stop_all();
        return;
    }
    raw_video_ws_ensure_listener_local();
    raw_video_ws_try_accept();
    raw_video_ws_drain_all_lanes();
}

static void raw_video_ws_send_camera_fb(const camera_fb_t *fb)
{
    if (!fb || !fb->buf || fb->len < 2U || fb->len > 65000U)
    {
        return;
    }
    if (raw_video_ws_active_lanes(NULL) == 0U)
    {
        return;
    }

    /* Protect flight-control / Wi-Fi / lwIP internal heap during severe RF retry
     * bursts (eliminates min=192 B transient dips while untouched at 45-75 KB steady). */
    if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) < RAW_VIDEO_WS_MIN_FREE_DRAM)
    {
        raw_video_ws_drain_all_lanes();
        if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) < RAW_VIDEO_WS_MIN_FREE_DRAM)
        {
            __atomic_fetch_add(&s_vidDiagWebSuperseded, 1U, __ATOMIC_RELAXED);
            return;
        }
    }

    const size_t wsPayloadLen = sizeof(web_ws_packet_header_t) + fb->len;
    if (wsPayloadLen < 126U || wsPayloadLen > 65535U)
    {
        return;
    }
    const size_t totalWsBytes = RAW_VIDEO_WS_FRAME_HDR + wsPayloadLen;
    const size_t targetCap = RAW_VIDEO_WS_FRAME_HDR + sizeof(web_ws_packet_header_t) +
                             ((fb->len > WEB_FRAME_FIXED_CAP) ? fb->len : WEB_FRAME_FIXED_CAP);
    if (video_stage_ensure_scratch(targetCap) == NULL)
    {
        return;
    }

    const uint32_t nextSeq = s_rawWsSeq + 1U;
    s_rawWsScratch[0] = 0x82U;
    s_rawWsScratch[1] = 126U;
    s_rawWsScratch[2] = (uint8_t)((wsPayloadLen >> 8) & 0xFFU);
    s_rawWsScratch[3] = (uint8_t)(wsPayloadLen & 0xFFU);

    const web_ws_packet_header_t twvd = {
        .magic = WEB_WS_PACKET_MAGIC,
        .frame_id = nextSeq,
        .total_size = (uint32_t)fb->len,
        .offset = 0U,
        .data_len = (uint16_t)fb->len,
    };
    memcpy(s_rawWsScratch + RAW_VIDEO_WS_FRAME_HDR, &twvd, sizeof(twvd));
    memcpy(s_rawWsScratch + RAW_VIDEO_WS_FRAME_HDR + sizeof(twvd), fb->buf, fb->len);

    const TickType_t now = xTaskGetTickCount();

    /* Try all active lanes round-robin with 1-Frame-In-Flight ACK flow control:
     *   - Only dispatch onto a lane whose previous frame has already been
     *     received & ACKed by videoWorker (ln->inFlight == 0 && ln->tailBuf == NULL).
     *   - Prevents stacking a 2nd frame into a retransmitting lane's lwIP
     *     TCP_SND_BUF, eliminating partial-send cascades & pbuf heap spikes! */
    for (size_t step = 0U; step < RAW_VIDEO_WS_LANES; step++)
    {
        const size_t idx = (s_rawWsRrCursor + step) % RAW_VIDEO_WS_LANES;
        raw_ws_lane_t *ln = &s_rawWsLanes[idx];
        if (ln->fd < 0)
        {
            continue;
        }
        if (ln->tailBuf != NULL)
        {
            raw_video_ws_flush_lane(idx);
            if (ln->fd < 0 || ln->tailBuf != NULL)
            {
                continue;
            }
        }
        if (ln->inFlight != 0U)
        {
            if ((now - ln->inFlightSinceTick) >= pdMS_TO_TICKS(RAW_VIDEO_WS_ACK_DEADLINE_MS))
            {
                __atomic_fetch_add(&s_vidDiagWebLaneRecycles, 1U, __ATOMIC_RELAXED);
                raw_video_ws_close_lane(idx);
            }
            continue;
        }

        const int sent = send(ln->fd, s_rawWsScratch, totalWsBytes, MSG_DONTWAIT);
        if (sent == (int)totalWsBytes)
        {
            s_rawWsSeq = nextSeq;
            s_rawWsRrCursor = (idx + 1U) % RAW_VIDEO_WS_LANES;
            ln->inFlight = 1U;
            ln->inFlightSinceTick = now;
            ln->lastProgressTick = now;
            ln->blockedSinceTick = 0;
            __atomic_fetch_add(&s_vidDiagWebFrames, 1U, __ATOMIC_RELAXED);
            return;
        }
        if (sent > 0)
        {
            const size_t rem = totalWsBytes - (size_t)sent;
            uint8_t *tail = (uint8_t *)heap_caps_malloc(rem, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            if (tail == NULL)
            {
                __atomic_fetch_add(&s_vidDiagWebLaneRecycles, 1U, __ATOMIC_RELAXED);
                raw_video_ws_close_lane(idx);
                continue;
            }
            memcpy(tail, s_rawWsScratch + (size_t)sent, rem);
            ln->tailBuf = tail;
            ln->tailLen = rem;
            ln->tailOffset = 0U;
            ln->inFlight = 1U;
            ln->inFlightSinceTick = now;
            ln->lastProgressTick = now;
            ln->blockedSinceTick = now;
            s_rawWsSeq = nextSeq;
            s_rawWsRrCursor = (idx + 1U) % RAW_VIDEO_WS_LANES;
            return;
        }

        const int err = (sent < 0) ? errno : ECONNRESET;
        if (err == EAGAIN || err == EWOULDBLOCK || err == ENOMEM || err == EINTR)
        {
            /* 0 bytes written to this lane (its 1-frame SO_SNDBUF is still waiting
             * on TCP ACK): immediately try the next sibling lane! */
            if (ln->blockedSinceTick == 0)
            {
                ln->blockedSinceTick = now;
            }
            else if ((now - ln->blockedSinceTick) >= pdMS_TO_TICKS(RAW_VIDEO_WS_IDLE_STALL_MS))
            {
                __atomic_fetch_add(&s_vidDiagWebLaneRecycles, 1U, __ATOMIC_RELAXED);
                raw_video_ws_close_lane(idx);
            }
            continue;
        }

        __atomic_fetch_add(&s_vidDiagWebErrs, 1U, __ATOMIC_RELAXED);
        raw_video_ws_close_lane(idx);
    }

    /* All open lanes had full 1-frame TCP buffers simultaneously (e.g. phone
     * completely off-channel): drop frame cleanly at source without stalling VSYNC. */
    __atomic_fetch_add(&s_vidDiagWebSuperseded, 1U, __ATOMIC_RELAXED);
}

/* ============================================================================
 * Dual-Profile Auto-Resolution Engine + Switchable Closed-Loop Adaptive QS
 *
 * 1. Dual-Profile Resolution Switching (Executed strictly on Core 0 video task):
 *    - Physical UDP Controller / App (current_client.valid == true):
 *        Automatically switches OV2640 back to standard 320x240 (FRAMESIZE_QVGA)
 *        before sending a single UDP port-5000 packet -> 100% hardware controller
 *        compatibility with zero side effects.
 *    - Web Remote (hasWebConsumer && !current_client.valid):
 *        Automatically switches OV2640 to 480x272 (16:9 widescreen) cropped &
 *        hardware-scaled inside OV2640 DSP from OV2640_MODE_SVGA (800x456 ->
 *        480x272 at 16 MHz clk_2x=1, pclk_div=8, ~35-38 FPS) when Web Widescreen
 *        is enabled (default: ON), or 320x240 when toggled OFF in Settings.
 *    - CRITICAL OV2640 Register Re-Latch:
 *        ov2640.c:set_window() re-runs set_pixformat(), resetting QS & GAINCEILING.
 *        Every profile switch immediately re-applies GAINCEILING_4X + active QS
 *        and flushes 1 transition frame from frame_buffer_queue.
 *
 * 2. Switchable Closed-Loop Adaptive JPEG Quality (Default: ON):
 *    - Only counts a lane as congested after >= 90 ms continuous TCP block
 *      (never on normal 15-35 ms 3-lane ACK rotation).
 *    - 320x240 profile: QS 10..18 (fixed HQ = 10).
 *    - 480x272 profile: QS 11..20 (fixed HQ = 11, with >13.6 KB FB-OVF guard).
 * ============================================================================ */
#define OV2640_RAW_MODE_SVGA        1
#define ADAPTIVE_QS_QVGA_MIN        10U
#define ADAPTIVE_QS_QVGA_INIT       10U
#define ADAPTIVE_QS_QVGA_MAX        18U
#define ADAPTIVE_QS_WIDE_MIN        11U
#define ADAPTIVE_QS_UDP_WIDE_MIN    12U
#define ADAPTIVE_QS_WIDE_INIT       11U
#define ADAPTIVE_QS_WIDE_MAX        20U
#define ADAPTIVE_QS_WIDE_FB_GUARD   15U
#define ADAPTIVE_LANE_STALL_MS      90U

static volatile bool s_adaptiveQsEnabled = true;
static volatile bool s_webWidescreenEnabled = true;
static volatile bool s_udpAppWidescreenEnabled = true;
static volatile bool s_udpAppWidescreenClient = false;
static volatile uint32_t s_lastVerifiedUdpAppIp = 0U;
static volatile bool s_activeCamWidescreen = false;
static struct sockaddr_in last_video_client = {0};
static volatile bool last_video_client_valid = false;
static volatile uint8_t s_adaptiveJpegQs = ADAPTIVE_QS_QVGA_INIT;
static TickType_t s_adaptiveLastStepTick = 0;
static uint8_t s_adaptiveHighStreak = 0U;
static uint8_t s_adaptiveClearStreak = 0U;
static uint32_t s_adaptivePrevRcy = 0U;
static uint32_t s_adaptivePrevSup = 0U;
static uint32_t s_adaptivePrevUdpDrop = 0U;

static void adaptive_video_quality_set_enabled(bool enable)
{
    __atomic_store_n(&s_adaptiveQsEnabled, enable, __ATOMIC_RELEASE);
}

static bool adaptive_video_quality_is_enabled(void)
{
    return __atomic_load_n(&s_adaptiveQsEnabled, __ATOMIC_ACQUIRE);
}

static void camera_web_widescreen_set_enabled(bool enable)
{
    __atomic_store_n(&s_webWidescreenEnabled, enable, __ATOMIC_RELEASE);
}

static bool camera_web_widescreen_is_enabled(void)
{
    return __atomic_load_n(&s_webWidescreenEnabled, __ATOMIC_ACQUIRE);
}

static void camera_udp_app_widescreen_set_enabled(bool enable)
{
    __atomic_store_n(&s_udpAppWidescreenEnabled, enable, __ATOMIC_RELEASE);
}

static bool camera_udp_app_widescreen_is_enabled(void)
{
    return __atomic_load_n(&s_udpAppWidescreenEnabled, __ATOMIC_ACQUIRE);
}

static void udp_app_widescreen_client_set_active(bool active)
{
    __atomic_store_n(&s_udpAppWidescreenClient, active, __ATOMIC_RELEASE);
}

static bool udp_app_widescreen_client_is_active(void)
{
    return __atomic_load_n(&s_udpAppWidescreenClient, __ATOMIC_ACQUIRE);
}

#define VQ_FLAG_ADAPTIVE_QS         0x01U
#define VQ_FLAG_WIDESCREEN          0x02U
#define VQ_FLAG_UDP_APP_CLIENT      0x04U
#define UDP_CRTP_PLATFORM_APP_HDR   0xD2U /* (CRTP_PORT_PLATFORM=0x0D << 4) | ch=2 */

static void video_apply_vq_command(uint8_t ver, uint8_t flags, bool allowMarkUdpClient)
{
    if (ver == 1U)
    {
        adaptive_video_quality_set_enabled(flags != 0U);
    }
    else if (ver == 2U)
    {
        adaptive_video_quality_set_enabled((flags & VQ_FLAG_ADAPTIVE_QS) != 0U);
        camera_web_widescreen_set_enabled((flags & VQ_FLAG_WIDESCREEN) != 0U);
    }
    else if (ver == 3U)
    {
        adaptive_video_quality_set_enabled((flags & VQ_FLAG_ADAPTIVE_QS) != 0U);
        camera_udp_app_widescreen_set_enabled((flags & VQ_FLAG_WIDESCREEN) != 0U);
        if (allowMarkUdpClient && ((flags & VQ_FLAG_UDP_APP_CLIENT) != 0U))
        {
            udp_app_widescreen_client_set_active(true);
            if (__atomic_load_n(&last_video_client_valid, __ATOMIC_ACQUIRE) &&
                last_video_client.sin_addr.s_addr != 0U)
            {
                __atomic_store_n(&s_lastVerifiedUdpAppIp,
                                 last_video_client.sin_addr.s_addr,
                                 __ATOMIC_RELEASE);
            }
        }
    }
}

static inline uint8_t adaptive_profile_min_qs_ex(bool widescreen, bool udpActive)
{
    if (!widescreen)
    {
        return ADAPTIVE_QS_QVGA_MIN;
    }
    return udpActive ? ADAPTIVE_QS_UDP_WIDE_MIN : ADAPTIVE_QS_WIDE_MIN;
}

static inline uint8_t adaptive_profile_min_qs(bool widescreen)
{
    return adaptive_profile_min_qs_ex(widescreen, isUDPConnected);
}

static inline uint8_t adaptive_profile_max_qs(bool widescreen)
{
    return widescreen ? ADAPTIVE_QS_WIDE_MAX : ADAPTIVE_QS_QVGA_MAX;
}

static bool s_camInStandby = false;

static void camera_apply_sensor_tuning(sensor_t *s, uint8_t qs)
{
    if (s == NULL)
    {
        return;
    }
    if (s->set_gainceiling != NULL)
    {
        /* Keep 2x analog gain ceiling (matching stable 01.00.04 baseline)
         * so Wi-Fi TX power-rail ripple is not amplified into horizontal bands. */
        (void)s->set_gainceiling(s, GAINCEILING_2X);
    }
    if (s->set_reg != NULL)
    {
        /* Select 50 Hz mains anti-banding (BD50=0xCA @ 24 MHz) in sensor bank
         * COM3 (0x0C): bit 2 = COM3_BAND_50Hz, bit 1 = COM3_BAND_AUTO (0). */
        (void)s->set_reg(s, 0x10C, 0x06, 0x04);
    }
    if (s->set_quality != NULL)
    {
        (void)s->set_quality(s, (int)qs);
    }
}

static bool camera_sync_resolution_profile(bool wantWidescreen)
{
    const bool curWide = __atomic_load_n(&s_activeCamWidescreen, __ATOMIC_ACQUIRE);
    if (curWide == wantWidescreen)
    {
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s == NULL)
    {
        return false;
    }

    int res = -1;
    if (wantWidescreen)
    {
        if (s->set_res_raw != NULL)
        {
            /* 16:9 optical center crop from SVGA (800x600 -> 800x456 at Y offset 72)
             * hardware-scaled in OV2640 DSP down to 480x272 at full ~35-38 FPS. */
            res = s->set_res_raw(s, OV2640_RAW_MODE_SVGA,
                                 0, 0, 0,
                                 0, 72,
                                 800, 456,
                                 480, 272,
                                 false, false);
        }
    }
    else
    {
        if (s->set_framesize != NULL)
        {
            res = s->set_framesize(s, FRAMESIZE_QVGA);
        }
    }

    if (res != 0)
    {
        return false;
    }

    __atomic_store_n(&s_activeCamWidescreen, wantWidescreen, __ATOMIC_RELEASE);
    const uint8_t baseQs = adaptive_profile_min_qs(wantWidescreen);
    s_adaptiveJpegQs = baseQs;
    s_adaptiveHighStreak = 0U;
    s_adaptiveClearStreak = 0U;
    s_adaptiveLastStepTick = xTaskGetTickCount();

    /* Mandatory re-latch: ov2640 set_window() invokes set_pixformat(), which
     * resets GAINCEILING, banding, and DSP QS registers to table defaults. */
    camera_apply_sensor_tuning(s, baseQs);

    /* Drain 1 pre-transition framebuffer if already queued in cam_hal so the
     * consumer immediately receives clean new-profile dimensions. */
    camera_fb_t *staleFb = esp_camera_fb_get();
    if (staleFb != NULL)
    {
        esp_camera_fb_return(staleFb);
    }

    ESP_LOGI(TAG, "Camera profile switched -> %s (qs=%u:%s)",
             wantWidescreen ? "480x272(16:9)" : "320x240(4:3)",
             (unsigned)s_adaptiveJpegQs,
             adaptive_video_quality_is_enabled() ? "auto" : "fix");
    return true;
}

static void adaptive_video_quality_sync_idle(void)
{
    const bool wide = __atomic_load_n(&s_activeCamWidescreen, __ATOMIC_ACQUIRE);
    const uint8_t fixedHq = adaptive_profile_min_qs(wide);
    if (!adaptive_video_quality_is_enabled() && s_adaptiveJpegQs != fixedHq)
    {
        s_adaptiveJpegQs = fixedHq;
        s_adaptiveHighStreak = 0U;
        s_adaptiveClearStreak = 0U;
        s_adaptiveLastStepTick = xTaskGetTickCount();
        sensor_t *s = esp_camera_sensor_get();
        if (s != NULL && s->set_quality)
        {
            (void)s->set_quality(s, (int)fixedHq);
        }
    }
}

static unsigned raw_video_ws_stalled_lanes(TickType_t now)
{
    raw_video_ws_init_lanes_once();
    unsigned stalled = 0U;
    for (size_t i = 0U; i < RAW_VIDEO_WS_LANES; i++)
    {
        if (s_rawWsLanes[i].fd < 0)
        {
            continue;
        }
        const bool sendBlocked =
            (s_rawWsLanes[i].blockedSinceTick != 0) &&
            ((now - s_rawWsLanes[i].blockedSinceTick) >= pdMS_TO_TICKS(ADAPTIVE_LANE_STALL_MS));
        const bool ackDelayed =
            (s_rawWsLanes[i].inFlight != 0U) &&
            ((now - s_rawWsLanes[i].inFlightSinceTick) >= pdMS_TO_TICKS(110U));
        if (sendBlocked || ackDelayed)
        {
            stalled++;
        }
    }
    return stalled;
}

static void adaptive_video_quality_update(size_t frameBytes, bool udpCongested, bool udpActive)
{
    const TickType_t now = xTaskGetTickCount();
    const uint32_t curRcy = __atomic_load_n(&s_vidDiagWebLaneRecycles, __ATOMIC_RELAXED);
    const uint32_t curSup = __atomic_load_n(&s_vidDiagWebSuperseded, __ATOMIC_RELAXED);
    const uint32_t curUdpDrop = __atomic_load_n(&s_vidDiagUdpDrops, __ATOMIC_RELAXED);

    const bool hadDropOrRecycle = (curRcy != s_adaptivePrevRcy) ||
                                  (curSup != s_adaptivePrevSup) ||
                                  (curUdpDrop != s_adaptivePrevUdpDrop);
    s_adaptivePrevRcy = curRcy;
    s_adaptivePrevSup = curSup;
    s_adaptivePrevUdpDrop = curUdpDrop;

    const bool wide = __atomic_load_n(&s_activeCamWidescreen, __ATOMIC_ACQUIRE);
    const uint8_t minQs = adaptive_profile_min_qs_ex(wide, udpActive);
    const uint8_t maxQs = adaptive_profile_max_qs(wide);
    const uint8_t curQs = s_adaptiveJpegQs;

    if (!adaptive_video_quality_is_enabled())
    {
        s_adaptiveHighStreak = 0U;
        s_adaptiveClearStreak = 0U;
        uint8_t targetFixedQs = minQs;
        /* Non-PSRAM 14 KB FB-OVF & UDP multi-packet safety guard on dense 480x272 textures */
        const size_t guardHighBytes = udpActive ? 10200U : 12100U;
        const size_t guardHoldBytes = udpActive ? 8600U : 10000U;
        if (wide && frameBytes > guardHighBytes)
        {
            const unsigned guarded = (unsigned)curQs + 2U;
            targetFixedQs = (uint8_t)((guarded > ADAPTIVE_QS_WIDE_FB_GUARD) ? ADAPTIVE_QS_WIDE_FB_GUARD : guarded);
        }
        else if (wide && curQs > minQs && frameBytes >= guardHoldBytes)
        {
            targetFixedQs = curQs;
        }
        if (curQs != targetFixedQs)
        {
            s_adaptiveJpegQs = targetFixedQs;
            s_adaptiveLastStepTick = now;
            sensor_t *s = esp_camera_sensor_get();
            if (s != NULL && s->set_quality)
            {
                (void)s->set_quality(s, (int)targetFixedQs);
            }
        }
        return;
    }

    /* UDP has no per-segment TCP retransmission: keeping 480x272 UDP JPEGs compact
     * (~6.8-8.4 KB = 5-6 packets instead of 8-10 packets) eliminates 14 KB cam_hal
     * FB-OVF and cuts air-collision whole-frame loss probability by >40%. */
    const size_t fastBytes = wide ? (udpActive ? 9400U : 11700U) : 8600U;
    const size_t burstBytes = wide ? (udpActive ? 10400U : 12400U) : 9600U;
    const size_t gentleBytes = wide ? (udpActive ? 8400U : 10900U) : 7900U;
    const size_t clearBytes = wide ? (udpActive ? 6800U : 9700U) : 6800U;

    const unsigned stalledLanes = raw_video_ws_stalled_lanes(now);
    uint8_t nextQs = curQs;

    if (udpCongested || hadDropOrRecycle || stalledLanes >= 2U || frameBytes > fastBytes)
    {
        s_adaptiveHighStreak = 0U;
        s_adaptiveClearStreak = 0U;
        if (s_adaptiveLastStepTick == 0 || (now - s_adaptiveLastStepTick) >= pdMS_TO_TICKS(80))
        {
            const uint8_t step = (hadDropOrRecycle || frameBytes > burstBytes) ? 3U : 2U;
            const unsigned cand = (unsigned)curQs + (unsigned)step;
            nextQs = (uint8_t)((cand > maxQs) ? maxQs : cand);
        }
    }
    else if (stalledLanes == 1U || frameBytes > gentleBytes)
    {
        s_adaptiveClearStreak = 0U;
        if (s_adaptiveHighStreak < 250U)
        {
            s_adaptiveHighStreak++;
        }
        if (s_adaptiveHighStreak >= 2U &&
            (s_adaptiveLastStepTick == 0 || (now - s_adaptiveLastStepTick) >= pdMS_TO_TICKS(140)))
        {
            const unsigned cand = (unsigned)curQs + 1U;
            nextQs = (uint8_t)((cand > maxQs) ? maxQs : cand);
            s_adaptiveHighStreak = 0U;
        }
    }
    else if (stalledLanes == 0U && frameBytes < clearBytes && curQs > minQs)
    {
        s_adaptiveHighStreak = 0U;
        if (s_adaptiveClearStreak < 250U)
        {
            s_adaptiveClearStreak++;
        }
        if (s_adaptiveClearStreak >= 8U &&
            (s_adaptiveLastStepTick == 0 || (now - s_adaptiveLastStepTick) >= pdMS_TO_TICKS(180)))
        {
            nextQs = (uint8_t)(curQs - 1U);
            s_adaptiveClearStreak = 0U;
        }
    }
    else
    {
        s_adaptiveHighStreak = 0U;
    }

    if (nextQs < minQs)
    {
        nextQs = minQs;
    }

    if (nextQs != curQs)
    {
        s_adaptiveJpegQs = nextQs;
        s_adaptiveLastStepTick = now;
        sensor_t *s = esp_camera_sensor_get();
        if (s != NULL && s->set_quality)
        {
            (void)s->set_quality(s, (int)nextQs);
        }
    }
}
#endif

extern const uint8_t web_remote_html_start[]
    asm("_binary_web_remote_html_start");
extern const uint8_t web_remote_html_end[]
    asm("_binary_web_remote_html_end");

#if CONFIG_USING_CAMERA
typedef struct
{
    struct in_addr addr;
    uint32_t tick;
    bool valid;
} video_client_info_t;

static xQueueHandle video_client_queue = NULL;

#if WIFI_WEB_REMOTE_ENABLE
static bool web_req_matches_active_udp_client(httpd_req_t *req)
{
    if (!isUDPConnected || !__atomic_load_n(&last_video_client_valid, __ATOMIC_ACQUIRE))
    {
        return false;
    }
    const int fd = httpd_req_to_sockfd(req);
    if (fd < 0)
    {
        return false;
    }
    struct sockaddr_in peer = {0};
    socklen_t peerLen = sizeof(peer);
    if (getpeername(fd, (struct sockaddr *)&peer, &peerLen) != 0)
    {
        return false;
    }
    return (peer.sin_family == AF_INET) &&
           (peer.sin_addr.s_addr == last_video_client.sin_addr.s_addr);
}
#endif
#endif

static void web_ensure_stream_server(void)
{
#if CONFIG_USING_CAMERA
    if (camera_init_ok())
    {
        __atomic_store_n(&s_webWantRawWsServer, true, __ATOMIC_RELEASE);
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
    char response[384];
#if CONFIG_USING_CAMERA
    const char *camera = "true";
    const char *adaptive_qs = adaptive_video_quality_is_enabled() ? "true" : "false";
    const char *web_widescreen = camera_web_widescreen_is_enabled() ? "true" : "false";
    const char *udp_app_widescreen = camera_udp_app_widescreen_is_enabled() ? "true" : "false";
#else
    const char *camera = "false";
    const char *adaptive_qs = "false";
    const char *web_widescreen = "false";
    const char *udp_app_widescreen = "false";
#endif
#if CONFIG_USING_CAMERA && (WIFI_WEB_COMBINED_WS_ENABLE || WIFI_WEB_SEPARATE_VIDEO_WS_ENABLE)
    const char *ws_video = "true";
#else
    const char *ws_video = "false";
#endif
    snprintf(response, sizeof(response),
             "{\"camera\":%s,\"wsVideo\":%s,\"version\":\"%s\",\"flightMode\":%u,"
             "\"altSensorCfg\":%u,\"pdcaLearning\":%s,\"pdcaHasNvs\":%s,"
             "\"adaptiveQs\":%s,\"webWidescreen\":%s,\"udpAppWidescreen\":%s}",
             camera, ws_video, CONFIG_FIRMWARE_VERSION,
             (unsigned int)get_flight_mode(),
             (unsigned int)positionEstimatorAltitudeGetSensorConfig(),
             posholdPdcaIsLearningEnabled() ? "true" : "false",
             posholdPdcaHasStoredNvsCalib() ? "true" : "false",
             adaptive_qs, web_widescreen, udp_app_widescreen);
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
    motor_check_result_t mc = {0};
    posholdRuntimeGetMotorCheckResult(&mc);
    char telemetry[928];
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
             "\"linkAgeMs\":%u,"
             "\"mcSeq\":%u,\"mcState\":%u,\"mcActive\":%u,\"mcFlags\":%u,"
             "\"mcVib\":[%u,%u,%u,%u],\"mcSag\":[%u,%u,%u,%u]}",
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
             (unsigned)s.linkAgeMs,
             (unsigned)mc.seq, (unsigned)mc.state, (unsigned)mc.activeMotor, (unsigned)mc.flags,
             (unsigned)mc.vibMg[0], (unsigned)mc.vibMg[1], (unsigned)mc.vibMg[2], (unsigned)mc.vibMg[3],
             (unsigned)mc.sagMv[0], (unsigned)mc.sagMv[1], (unsigned)mc.sagMv[2], (unsigned)mc.sagMv[3]);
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
#if CONFIG_USING_CAMERA
        if (cmdBuf[0] == 'V' && cmdBuf[1] == 'Q' &&
            (cmdBuf[2] >= 1U && cmdBuf[2] <= 3U))
        {
            video_apply_vq_command(cmdBuf[2], cmdBuf[3],
                                   web_req_matches_active_udp_client(req));
            return ESP_OK;
        }
#endif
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
                const bool udpStreamFresh =
                    isUDPConnected &&
                    (lastUdpControlTick != 0) &&
                    (T2M(xTaskGetTickCount() - lastUdpControlTick) < 120U) &&
                    (commanderGetInactivityTime() <= M2T(120));
                if (!udpStreamFresh &&
                    (cmdBuf[3] == POSHOLD_CMD_TAKEOFF ||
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
                (curFlightMode == POSHOLD_MODE || curFlightMode == ALTHOLD_MODE ||
                 command.thrust >= 1000U)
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
#if CONFIG_USING_CAMERA
        if (cmdBuf[0] == 'V' && cmdBuf[1] == 'Q' &&
            (cmdBuf[2] >= 1U && cmdBuf[2] <= 3U))
        {
            video_apply_vq_command(cmdBuf[2], cmdBuf[3],
                                   web_req_matches_active_udp_client(req));
            char vqResp[144];
            snprintf(vqResp, sizeof(vqResp),
                     "{\"ok\":true,\"adaptiveQs\":%s,\"webWidescreen\":%s,\"udpAppWidescreen\":%s}",
                     adaptive_video_quality_is_enabled() ? "true" : "false",
                     camera_web_widescreen_is_enabled() ? "true" : "false",
                     camera_udp_app_widescreen_is_enabled() ? "true" : "false");
            httpd_resp_set_type(req, "application/json");
            httpd_resp_send(req, vqResp, HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        }
#endif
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
        const bool udpStreamFresh =
            isUDPConnected &&
            (lastUdpControlTick != 0) &&
            (T2M(xTaskGetTickCount() - lastUdpControlTick) < 120U) &&
            (commanderGetInactivityTime() <= M2T(120));
        if (!udpStreamFresh &&
            (cmdBuf[3] == POSHOLD_CMD_TAKEOFF ||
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
            __atomic_store_n(&s_webWantRawWsServer, false, __ATOMIC_RELEASE);
            __atomic_store_n(&s_lastVerifiedUdpAppIp, 0U, __ATOMIC_RELEASE);
            udp_app_widescreen_client_set_active(false);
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
                    /* Preserve 480x272 across transient UDP pauses ONLY if the exact
                     * same previously VQ-v3-verified App IP resumes while still on AP.
                     * Any new/different IP (e.g. physical 320x240 Tiny-Drone-Controller)
                     * immediately clears verified state and starts in 320x240 QVGA. */
                    const uint32_t prevVerifiedIp =
                        __atomic_load_n(&s_lastVerifiedUdpAppIp, __ATOMIC_ACQUIRE);
                    const bool sameVerifiedApp =
                        (prevVerifiedIp != 0U) &&
                        (src->sin_addr.s_addr == prevVerifiedIp);
                    if (!sameVerifiedApp)
                    {
                        __atomic_store_n(&s_lastVerifiedUdpAppIp, 0U, __ATOMIC_RELEASE);
                    }
                    udp_app_widescreen_client_set_active(sameVerifiedApp);

                    video_client_info_t client =
                    {
                        .addr = src->sin_addr,
                        .valid = true,
                    };

                    xQueueOverwrite(
                        video_client_queue,
                        &client);

                    last_video_client = *src;
                    __atomic_store_n(&last_video_client_valid, true, __ATOMIC_RELEASE);

                    PRINT_WIFI("New video client: %s", inet_ntoa(src->sin_addr));
                }

                if ((len - 1) == 5 &&
                    (uint8_t)rx_buffer[0] == UDP_CRTP_PLATFORM_APP_HDR &&
                    (uint8_t)rx_buffer[1] == (uint8_t)'V' &&
                    (uint8_t)rx_buffer[2] == (uint8_t)'Q' &&
                    (uint8_t)rx_buffer[3] >= 1U &&
                    (uint8_t)rx_buffer[3] <= 3U)
                {
                    video_apply_vq_command((uint8_t)rx_buffer[3],
                                           (uint8_t)rx_buffer[4],
                                           true);
                    lastUdpControlTick = xTaskGetTickCount();
                    if (!isUDPConnected)
                    {
                        isUDPConnected = true;
                    }
                    continue;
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

    .xclk_freq_hz = 12000000,
    .ledc_timer = LEDC_TIMER_1,
    .ledc_channel = LEDC_CHANNEL_1,
    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_QVGA,
    .jpeg_quality = ADAPTIVE_QS_QVGA_INIT,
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
    __atomic_store_n(&s_activeCamWidescreen, false, __ATOMIC_RELEASE);
    s_camInStandby = false;
    s_adaptiveJpegQs = ADAPTIVE_QS_QVGA_INIT;
    camera_apply_sensor_tuning(s, s_adaptiveJpegQs);
    s_adaptiveLastStepTick = 0;
    s_adaptiveHighStreak = 0U;
    s_adaptiveClearStreak = 0U;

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
    if (elapsedMs < 30000U)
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

    int firstWsFd = -1;
    const unsigned wsLanes = raw_video_ws_active_lanes(&firstWsFd);
    const unsigned stkVid = s_udpVideoTaskHandle
                                ? (unsigned)(uxTaskGetStackHighWaterMark(s_udpVideoTaskHandle) * sizeof(StackType_t))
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
    const uint32_t udpDrop = __atomic_exchange_n(&s_vidDiagUdpDrops, 0U, __ATOMIC_RELAXED);
    const uint32_t udpErr = __atomic_exchange_n(&s_vidDiagUdpErrs, 0U, __ATOMIC_RELAXED);
    const uint32_t webCnt = __atomic_exchange_n(&s_vidDiagWebFrames, 0U, __ATOMIC_RELAXED);
    const uint32_t webSup = __atomic_exchange_n(&s_vidDiagWebSuperseded, 0U, __ATOMIC_RELAXED);
    const uint32_t webRcy = __atomic_exchange_n(&s_vidDiagWebLaneRecycles, 0U, __ATOMIC_RELAXED);
    const uint32_t webErr = __atomic_exchange_n(&s_vidDiagWebErrs, 0U, __ATOMIC_RELAXED);

    const unsigned capFps10 = (elapsedMs > 0U) ? (unsigned)((capCnt * 10000ULL + elapsedMs / 2U) / elapsedMs) : 0U;
    const unsigned webFps10 = (elapsedMs > 0U) ? (unsigned)((webCnt * 10000ULL + elapsedMs / 2U) / elapsedMs) : 0U;
    const unsigned udpFps10 = (elapsedMs > 0U) ? (unsigned)((udpCnt * 10000ULL + elapsedMs / 2U) / elapsedMs) : 0U;
    const unsigned avgJpg = (capCnt > 0U) ? (unsigned)(capBytes / capCnt) : 0U;
    const unsigned webPendBytes = (unsigned)raw_video_ws_pending_tail_bytes();

    ESP_LOGI(TAG,
             "[RAM_DIAG] up=%us sta=%u html=%u srv=%u/%u lanes=%u(fd=%d) | "
             "dram=%u(min=%u,blk=%u,tot=%u,used=%u,frag=%u%%) dma=%u | "
             "cap=%u.%ufps(max=%ums,>40ms=%u,jpg=%uB,res=%s,qs=%u:%s) "
             "web=%u.%ufps(pend=%uB,rcy=%u,sup=%u,err=%u) "
             "udp=%u.%ufps(drop=%u,err=%u,app=%u) | "
             "web_buf=%uB stk=%u/%u/%u",
             (unsigned)(T2M(now) / 1000U),
             staNum,
             (unsigned)__atomic_load_n(&s_ramDiagHtmlCount, __ATOMIC_RELAXED),
             (ota_server != NULL) ? 1U : 0U,
             (s_rawWsListenFd >= 0) ? 1U : 0U,
             wsLanes,
             firstWsFd,
             (unsigned)dramFree, (unsigned)dramMin, (unsigned)dramBlk,
             (unsigned)dramTot, dramUsed, fragPct,
             (unsigned)dmaFree,
             capFps10 / 10U, capFps10 % 10U, (unsigned)capMaxDt, (unsigned)capOver40, avgJpg,
             __atomic_load_n(&s_activeCamWidescreen, __ATOMIC_ACQUIRE) ? "480x272" : "320x240",
             (unsigned)s_adaptiveJpegQs, adaptive_video_quality_is_enabled() ? "auto" : "fix",
             webFps10 / 10U, webFps10 % 10U, webPendBytes, (unsigned)webRcy, (unsigned)webSup, (unsigned)webErr,
             udpFps10 / 10U, udpFps10 % 10U, (unsigned)udpDrop, (unsigned)udpErr,
             udp_app_widescreen_client_is_active() ? 1U : 0U,
             (unsigned)s_rawWsScratchCap,
             stkVid, stkRx, stkTx);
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

static uint8_t s_udpVideoPacket[MAX_PACKET_SIZE];

static void camera_enter_standby_if_needed(void)
{
    if (!s_camInStandby)
    {
        /* Reset to 320x240 while XCLK is still active so SCCB writes succeed,
         * then gate off VSYNC/GDMA and XCLK to eliminate idle EMI & heat. */
        (void)camera_sync_resolution_profile(false);
        esp_camera_set_standby(true);
        s_camInStandby = true;
    }
}

static void camera_exit_standby_if_needed(void)
{
    if (s_camInStandby)
    {
        esp_camera_set_standby(false);
        s_camInStandby = false;
        adaptive_video_quality_sync_idle();
    }
}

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
            if (current_client.valid)
            {
                /* Physical UDP controller or App active: immediately abort any
                 * browser video WS and release its 11 KB buffer in 0 us. */
                raw_video_ws_retire_all_clients();
            }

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
            __atomic_store_n(&last_video_client_valid, false, __ATOMIC_RELEASE);
            __atomic_store_n(&s_lastVerifiedUdpAppIp, 0U, __ATOMIC_RELEASE);
            udp_app_widescreen_client_set_active(false);
            isUDPConnected = false;

            if (sock >= 0)
            {
                shutdown(sock, 0);
                close(sock);
                sock = -1;
            }
            raw_video_ws_stop_all();
            raw_video_ws_free_scratch();
            camera_enter_standby_if_needed();

            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (current_client.valid &&
            T2M(xTaskGetTickCount() - lastUdpControlTick) >=
                UDP_CONTROLLER_TIMEOUT_MS)
        {
            ESP_LOGW(TAG, "UDP controller timeout, wait for reconnect");

            current_client.valid = false;
            __atomic_store_n(&last_video_client_valid, false, __ATOMIC_RELEASE);
            udp_app_widescreen_client_set_active(false);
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

        static TickType_t s_prevCapTick = 0;
        const bool wantRawWs = !current_client.valid &&
                               __atomic_load_n(&s_webWantRawWsServer, __ATOMIC_ACQUIRE);
        raw_video_ws_poll(wantRawWs);

        static TickType_t s_webIdleSinceTick = 0;
        const bool hasWebConsumer = (raw_video_ws_active_lanes(NULL) > 0U);
        const bool hasUdpConsumer = current_client.valid && (sock >= 0);
        if (hasUdpConsumer || hasWebConsumer)
        {
            s_webIdleSinceTick = 0;
        }
        if (!hasUdpConsumer && !hasWebConsumer)
        {
            const TickType_t idleNow = xTaskGetTickCount();
            if (s_webIdleSinceTick == 0)
            {
                s_webIdleSinceTick = idleNow;
            }
            else if ((idleNow - s_webIdleSinceTick) >= pdMS_TO_TICKS(RAW_VIDEO_WS_SCRATCH_IDLE_FREE_MS))
            {
                if (s_rawWsScratch != NULL)
                {
                    raw_video_ws_free_scratch();
                }
                camera_enter_standby_if_needed();
            }
            if (!s_camInStandby)
            {
                if (!wantRawWs)
                {
                    raw_video_ws_free_scratch();
                    (void)camera_sync_resolution_profile(false);
                }
                adaptive_video_quality_sync_idle();
            }
            s_prevCapTick = 0;
            vTaskDelay(pdMS_TO_TICKS(wantRawWs ? 10 : 40));
            continue;
        }

        camera_exit_standby_if_needed();

        /* Client-Aware Dual-Profile Auto-Switch:
         * - Physical 320x240 UDP Controller (udp_app_widescreen_client == false):
         *   ALWAYS forces 320x240 QVGA with zero controller firmware changes.
         * - Android App UDP Client (announces VQ v3 with VQ_FLAG_UDP_APP_CLIENT):
         *   Streams 480x272 (16:9) over UDP 5000 when App Widescreen is ON,
         *   or 320x240 when toggled OFF in App Settings.
         * - Web Remote (no active UDP controller):
         *   Streams 480x272 (16:9) over port-81 raw WS when Web Widescreen is ON. */
        const bool targetWidescreen = current_client.valid
                                          ? (udp_app_widescreen_client_is_active() &&
                                             camera_udp_app_widescreen_is_enabled())
                                          : (hasWebConsumer &&
                                             camera_web_widescreen_is_enabled());
        if (camera_sync_resolution_profile(targetWidescreen))
        {
            s_prevCapTick = 0;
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

        const size_t capturedFrameBytes = fb->len;
        {
            const TickType_t capNow = xTaskGetTickCount();
            if (s_prevCapTick != 0)
            {
                const uint32_t dtMs = (uint32_t)T2M(capNow - s_prevCapTick);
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
            s_prevCapTick = capNow;
            __atomic_fetch_add(&s_vidDiagCapFrames, 1U, __ATOMIC_RELAXED);
            __atomic_fetch_add(&s_vidDiagCapBytes, (uint32_t)capturedFrameBytes, __ATOMIC_RELAXED);
        }

        const size_t max_data_per_packet =
            MAX_PACKET_SIZE -
            sizeof(packet_header_t);

        const uint16_t total_packets =
            (uint16_t)((capturedFrameBytes + max_data_per_packet - 1U) /
                       max_data_per_packet);

        static uint32_t s_udpConsecutiveCongestion = 0U;
        bool send_failed = false;
        int send_errno = 0;
        const bool udpActiveNow = current_client.valid && (sock >= 0);

        if (udpActiveNow)
        {
            /* Zero-Hold UDP Frame Staging:
             * Copy fb->buf (~7 KB) into the pinned 14.3 KB stage buffer in ~15 us
             * and return camera_fb_t to cam_hal GDMA IMMEDIATELY before sendto() /
             * vTaskDelay(1). Eliminates 4-10 ms framebuffer hold starvation (>40ms=29)
             * and hold-induced cam_hal FB-OVF! */
            const uint8_t *udpSrcBuf = fb->buf;
            if (capturedFrameBytes <= 65000U)
            {
                uint8_t *stageBuf = video_stage_ensure_scratch(capturedFrameBytes);
                if (stageBuf != NULL)
                {
                    memcpy(stageBuf, fb->buf, capturedFrameBytes);
                    esp_camera_fb_return(fb);
                    fb = NULL;
                    udpSrcBuf = stageBuf;
                }
            }

            dest_addr.sin_addr = current_client.addr;

            for (uint16_t seq = 0;
                 seq < total_packets;
                 seq++)
            {
                const uint16_t chunkLen =
                    (seq == (uint16_t)(total_packets - 1U))
                        ? (uint16_t)(capturedFrameBytes - (size_t)seq * max_data_per_packet)
                        : (uint16_t)max_data_per_packet;

                packet_header_t header =
                {
                    .frame_id = frame_id,
                    .total_size = (uint32_t)capturedFrameBytes,
                    .total_packets = total_packets,
                    .seq_num = seq,
                    .data_len = chunkLen,
                };

                memcpy(s_udpVideoPacket,
                       &header,
                       sizeof(header));

                memcpy(s_udpVideoPacket + sizeof(header),
                       udpSrcBuf + (size_t)seq * max_data_per_packet,
                       header.data_len);

                int ret = -1;
                for (unsigned attempt = 0U; attempt <= 2U; attempt++)
                {
                    ret = sendto(sock,
                                 s_udpVideoPacket,
                                 sizeof(header) + header.data_len,
                                 0,
                                 (struct sockaddr *)&dest_addr,
                                 sizeof(dest_addr));
                    if (ret >= 0)
                    {
                        break;
                    }
                    send_errno = errno;
                    if ((send_errno == ENOMEM || send_errno == EAGAIN || send_errno == EWOULDBLOCK) &&
                        attempt < 2U)
                    {
                        /* Same-packet 1 ms micro-retry: preserves packets 0..seq-1 already
                         * on the air instead of aborting the whole JPEG on a 1 ms TX burst! */
                        vTaskDelay(1);
                        continue;
                    }
                    break;
                }

                if (ret < 0)
                {
                    if (send_errno == ENOMEM || send_errno == EAGAIN || send_errno == EWOULDBLOCK)
                    {
                        __atomic_fetch_add(&s_vidDiagUdpDrops, 1U, __ATOMIC_RELAXED);
                    }
                    else
                    {
                        __atomic_fetch_add(&s_vidDiagUdpErrs, 1U, __ATOMIC_RELAXED);
                        ESP_LOGE(TAG, "VIDEO: send failed errno=%d", send_errno);
                    }
                    send_failed = true;
                    break;
                }

                /* Pace bursts to <=4 UDP packets (<=5.5 KB) per 1 ms tick:
                 * a 5-6 packet 480x272 frame yields only ONCE (1 ms out of 27 ms)! */
                if ((seq & 3U) == 3U && (seq + 1U) < total_packets)
                {
                    vTaskDelay(1);
                }
            }
            if (!send_failed)
            {
                s_udpConsecutiveCongestion = 0U;
                __atomic_fetch_add(&s_vidDiagUdpFrames, 1U, __ATOMIC_RELAXED);
            }
        }

#if WIFI_WEB_REMOTE_ENABLE
        if (!current_client.valid && fb != NULL && raw_video_ws_active_lanes(NULL) > 0U)
        {
            raw_video_ws_poll(true);
            raw_video_ws_send_camera_fb(fb);
        }
#endif
        if (fb != NULL)
        {
            esp_camera_fb_return(fb);
            fb = NULL;
        }
        adaptive_video_quality_update(capturedFrameBytes, send_failed, udpActiveNow);

        /* Always advance frame_id even after a dropped mid-frame packet so the
         * App reassembler never stitches chunks from two different JPEGs. */
        frame_id++;

        if (send_failed)
        {
            if (send_errno == ENOMEM || send_errno == EAGAIN ||
                send_errno == EWOULDBLOCK)
            {
                if (s_udpConsecutiveCongestion < 8U)
                {
                    s_udpConsecutiveCongestion++;
                }
                const uint32_t backoffMs = (s_udpConsecutiveCongestion <= 1U) ? 2U : 4U;
                vTaskDelay(pdMS_TO_TICKS(backoffMs));
            }
            else if (sock >= 0)
            {
                s_udpConsecutiveCongestion = 0U;
                ESP_LOGW(TAG, "Recreate UDP socket");

                shutdown(sock, 0);
                close(sock);

                sock = -1;
                vTaskDelay(pdMS_TO_TICKS(2000));
            }

            continue;
        }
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
    (void)esp_wifi_set_ps(WIFI_PS_NONE);
    /* Trim max Wi-Fi TX power from 20 dBm (80) to 18 dBm (72 * 0.25 dBm):
     * cuts peak RF current pulses by ~37% to suppress Wi-Fi-coupled OV2640
     * horizontal stripes and 3.3V rail sag while keeping ample control range. */
    (void)esp_wifi_set_max_tx_power(72);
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
#if !CONFIG_FREERTOS_UNICORE
    xTaskCreatePinnedToCore(udp_server_rx_task, UDP_RX_TASK_NAME, udpRxStack, NULL, UDP_RX_TASK_PRI, &s_udpRxTaskHandle, 0);
    xTaskCreatePinnedToCore(udp_server_tx_task, UDP_TX_TASK_NAME, udpTxStack, NULL, UDP_TX_TASK_PRI, &s_udpTxTaskHandle, 0);
#else
    xTaskCreate(udp_server_rx_task, UDP_RX_TASK_NAME, udpRxStack, NULL, UDP_RX_TASK_PRI, &s_udpRxTaskHandle);
    xTaskCreate(udp_server_tx_task, UDP_TX_TASK_NAME, udpTxStack, NULL, UDP_TX_TASK_PRI, &s_udpTxTaskHandle);
#endif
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
        /* Unified Core-0 camera capture + raw-WS / UDP streamer at priority 4
         * (zero extra web_video_ws_task or port-81 HTTPD server). */
#if !CONFIG_FREERTOS_UNICORE
        xTaskCreatePinnedToCore(udp_send_camera_fb_task, "udp_send_camera", WIFI_UDP_VIDEO_TX_STACK_OPT, NULL, 4, &s_udpVideoTaskHandle, 0);
#else
        xTaskCreate(udp_send_camera_fb_task, "udp_send_camera", WIFI_UDP_VIDEO_TX_STACK_OPT, NULL, 4, &s_udpVideoTaskHandle);
#endif
    }
    ram_log_boot_stage(camera_init_ok() ? "3_post_cam" : "3_cam_fail");

    #endif  
  
    isInit = true;
}
