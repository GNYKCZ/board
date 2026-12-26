/* ESP32-S3 encrypted ESP-NOW v2 transport for 4-board Live52 wireless control.
 * Reuses NVS namespace "boardwifi" ("role","G","P1","P2","station","auto") + ESP32/BenchPmk.h.
 * Replaces ALL 3 inter-board buses: G<->P1, G<->P2, and P1<->P2 (all wireless).
 * Note: G->P2 batches 4x69 B compact refill fragments + 13 B QUERY -> 1x289 B, and coalesces
 * preceding 45 B DRIVE_SHARE -> 1x334 B opportunistically. */
#include "radio_link.h"
#include "../ESP32/BenchPmk.h"

#include "fc_compat.h"
#include <atomic>
#include <cstring>
#include "esp_idf_version.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#if ESP_IDF_VERSION_MAJOR >= 5
#include "esp_mac.h"
#include "esp_system.h"
#endif

#if !CONFIG_IDF_TARGET_ESP32S3
#error Select the ESP32S3 Dev Module board
#endif

#ifndef FC_WIFI_CHANNEL
#define FC_WIFI_CHANNEL 13
#endif
#ifndef FC_WIFI_TX_POWER
#define FC_WIFI_TX_POWER 78 /* 19.5 dBm; tunable via NVS */
#endif
#ifndef FC_WIFI_RATE_ID
#define FC_WIFI_RATE_ID 1 /* 0=MCS7_LGI, 1=MCS4_LGI, 2=54M, 3=24M, 4=12M */
#endif

namespace {

constexpr uint8_t Roles = 3;
constexpr uint8_t Unassigned = 255;
constexpr uint8_t Magic = 0xE4;
constexpr unsigned HeaderBytes = 16;

constexpr uint8_t TAG_ACK        = 0;
constexpr uint8_t TAG_JOIN       = 1;
constexpr uint8_t TAG_GP1        = 2;
constexpr uint8_t TAG_GP2_BOOT   = 3;
constexpr uint8_t TAG_GP2_DATA   = 4;
constexpr uint8_t TAG_GP2_REFILL = 5;
constexpr uint8_t TAG_GP2_BUNDLE = 6;
constexpr uint8_t TAG_P1P2       = 7;
constexpr uint8_t TAG_P1P2_PAIR  = 8; /* P2->P1 coalesced SUFFIX1(69) + TRUNCATE(69) = 138 B */
constexpr uint8_t TAG_PROBE_REQ  = 9; /* Active RF probe request (G->P1/P2, 69 B, seq=0) */
constexpr uint8_t TAG_PROBE_RSP  = 10; /* Active RF probe echo (P1/P2->G, 69 B, seq=0) */
constexpr unsigned ProbePayloadBytes = 69;
constexpr uint32_t ProbeSessionId    = 0x50524F42UL;

/* Compact RT07 two-state sizes (LIVE52_RECEIPT=1, LIVE52_COMPACT=1). */
constexpr unsigned FragBytes   = 69;
constexpr unsigned QueryBytes  = 13;
constexpr unsigned DriveBytes  = 45;
constexpr unsigned BatchBytes  = 4 * FragBytes + QueryBytes; /* 289 */
constexpr unsigned BundleBytes = DriveBytes + BatchBytes;     /* 334 */

constexpr unsigned MaxPayload = FC_MSG_MAX;
constexpr unsigned MaxPacket  = HeaderBytes + MaxPayload;

#ifdef ESP_NOW_MAX_DATA_LEN_V2
constexpr unsigned EspNowCap = ESP_NOW_MAX_DATA_LEN_V2;
#else
constexpr unsigned EspNowCap = ESP_NOW_MAX_DATA_LEN;
#endif
static_assert(EspNowCap >= MaxPacket, "ESP-NOW v2 capacity required");

constexpr unsigned RxPoolSlots = 16;
constexpr unsigned TxSlotsPerPeer = 8;
constexpr unsigned FlightCap = 6;
constexpr unsigned LaneQueueDepth = 12;

constexpr uint32_t JoinPeriodUs      = 25000U;
constexpr uint32_t AckHoldBootUs     = 2500U;
constexpr uint32_t AckHoldPiggyUs    = 22000U; /* >20ms control period: piggyback ACKs on all 6 links */
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
constexpr uint32_t BundleWaitUs      = 250U;   /* coalesce 0xBA DRIVE_SHARE + 0x30..0x34 REFILL into 1x334B BUNDLE */
#else
constexpr uint32_t BundleWaitUs      = 0U;     /* opportunistic coalesce only: never stall DRIVE_SHARE */
#endif
std::atomic<uint32_t> g_pairWaitUs{8000U};     /* P2 always waits for P1->P2 0x03 to pair 0x03+0x04 with 0 collisions */
std::atomic<uint32_t> g_p1Ready1Seq{0}, g_p1Ready1DoneUs{0};
std::atomic<bool>     g_p1Ready1Hold{false};
constexpr uint32_t RetryUrgentFloor  = 26000U;
constexpr uint32_t RetryUrgentCap    = 34000U;
constexpr uint32_t RetryMaintFloor   = 28000U;
constexpr uint32_t RetryMaintCap     = 36000U;
constexpr uint32_t RetryBootFloor    = 10000U;
constexpr uint32_t RetryBootCap      = 28000U;
constexpr uint32_t MacFailRetryGapUs = 350U;
constexpr uint32_t FlightLimitRunUs  = 300000U;
constexpr uint32_t FlightLimitBootUs = 800000U;
constexpr uint32_t MacStuckUs        = 80000U;

struct PeerCfg {
    uint8_t mac[6];
    uint8_t key[ESP_NOW_KEY_LEN];
};
struct RawPkt {
    uint32_t rxUs;
    uint8_t  mac[6];
    uint16_t size;
    uint8_t  bytes[MaxPacket];
};
struct LaneMsg {
    uint16_t len;
    uint8_t  tag;
    uint8_t  urgent;
    uint32_t queuedUs;
    uint8_t  data[MaxPayload];
};
struct Flight {
    uint8_t  bytes[MaxPacket];
    uint16_t size;
    uint8_t  tag;
    uint8_t  urgent;
    uint8_t  attempts;
    uint32_t seq, startUs, lastUs, doneUs, limitUs;
};
struct PeerLink {
    Flight   flight[FlightCap];
    unsigned head, count;
    uint32_t txSeq, rxSeq, macAvgUs, retryEstUs, ackSinceUs, ackHoldUs;
    bool     ackPending, ackUrgent, hasStaged;
    LaneMsg  staged;
};

static inline uint32_t rd32(const uint8_t *p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
static inline void wr32(uint8_t *p, uint32_t v) {
    p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; p[2] = (v >> 16) & 0xff; p[3] = (v >> 24) & 0xff;
}
static const uint16_t DRAM_ATTR kCrc16Tab[256] = {
    0x0000U,0x1021U,0x2042U,0x3063U,0x4084U,0x50a5U,0x60c6U,0x70e7U,
    0x8108U,0x9129U,0xa14aU,0xb16bU,0xc18cU,0xd1adU,0xe1ceU,0xf1efU,
    0x1231U,0x0210U,0x3273U,0x2252U,0x52b5U,0x4294U,0x72f7U,0x62d6U,
    0x9339U,0x8318U,0xb37bU,0xa35aU,0xd3bdU,0xc39cU,0xf3ffU,0xe3deU,
    0x2462U,0x3443U,0x0420U,0x1401U,0x64e6U,0x74c7U,0x44a4U,0x5485U,
    0xa56aU,0xb54bU,0x8528U,0x9509U,0xe5eeU,0xf5cfU,0xc5acU,0xd58dU,
    0x3653U,0x2672U,0x1611U,0x0630U,0x76d7U,0x66f6U,0x5695U,0x46b4U,
    0xb75bU,0xa77aU,0x9719U,0x8738U,0xf7dfU,0xe7feU,0xd79dU,0xc7bcU,
    0x48c4U,0x58e5U,0x6886U,0x78a7U,0x0840U,0x1861U,0x2802U,0x3823U,
    0xc9ccU,0xd9edU,0xe98eU,0xf9afU,0x8948U,0x9969U,0xa90aU,0xb92bU,
    0x5af5U,0x4ad4U,0x7ab7U,0x6a96U,0x1a71U,0x0a50U,0x3a33U,0x2a12U,
    0xdbfdU,0xcbdcU,0xfbbfU,0xeb9eU,0x9b79U,0x8b58U,0xbb3bU,0xab1aU,
    0x6ca6U,0x7c87U,0x4ce4U,0x5cc5U,0x2c22U,0x3c03U,0x0c60U,0x1c41U,
    0xedaeU,0xfd8fU,0xcdecU,0xddcdU,0xad2aU,0xbd0bU,0x8d68U,0x9d49U,
    0x7e97U,0x6eb6U,0x5ed5U,0x4ef4U,0x3e13U,0x2e32U,0x1e51U,0x0e70U,
    0xff9fU,0xefbeU,0xdfddU,0xcffcU,0xbf1bU,0xaf3aU,0x9f59U,0x8f78U,
    0x9188U,0x81a9U,0xb1caU,0xa1ebU,0xd10cU,0xc12dU,0xf14eU,0xe16fU,
    0x1080U,0x00a1U,0x30c2U,0x20e3U,0x5004U,0x4025U,0x7046U,0x6067U,
    0x83b9U,0x9398U,0xa3fbU,0xb3daU,0xc33dU,0xd31cU,0xe37fU,0xf35eU,
    0x02b1U,0x1290U,0x22f3U,0x32d2U,0x4235U,0x5214U,0x6277U,0x7256U,
    0xb5eaU,0xa5cbU,0x95a8U,0x8589U,0xf56eU,0xe54fU,0xd52cU,0xc50dU,
    0x34e2U,0x24c3U,0x14a0U,0x0481U,0x7466U,0x6447U,0x5424U,0x4405U,
    0xa7dbU,0xb7faU,0x8799U,0x97b8U,0xe75fU,0xf77eU,0xc71dU,0xd73cU,
    0x26d3U,0x36f2U,0x0691U,0x16b0U,0x6657U,0x7676U,0x4615U,0x5634U,
    0xd94cU,0xc96dU,0xf90eU,0xe92fU,0x99c8U,0x89e9U,0xb98aU,0xa9abU,
    0x5844U,0x4865U,0x7806U,0x6827U,0x18c0U,0x08e1U,0x3882U,0x28a3U,
    0xcb7dU,0xdb5cU,0xeb3fU,0xfb1eU,0x8bf9U,0x9bd8U,0xabbbU,0xbb9aU,
    0x4a75U,0x5a54U,0x6a37U,0x7a16U,0x0af1U,0x1ad0U,0x2ab3U,0x3a92U,
    0xfd2eU,0xed0fU,0xdd6cU,0xcd4dU,0xbdaaU,0xad8bU,0x9de8U,0x8dc9U,
    0x7c26U,0x6c07U,0x5c64U,0x4c45U,0x3ca2U,0x2c83U,0x1ce0U,0x0cc1U,
    0xef1fU,0xff3eU,0xcf5dU,0xdf7cU,0xaf9bU,0xbfbaU,0x8fd9U,0x9ff8U,
    0x6e17U,0x7e36U,0x4e55U,0x5e74U,0x2e93U,0x3eb2U,0x0ed1U,0x1ef0U,
};
static inline uint16_t IRAM_ATTR crc16_ccitt(const uint8_t *p, unsigned n) {
    uint16_t c = 0xffffU;
    for (unsigned i = 0; i < n; ++i) c = uint16_t((c << 8) ^ kCrc16Tab[((c >> 8) ^ p[i]) & 0xffU]);
    return c;
}
static inline bool IRAM_ATTR appSealed(const uint8_t *p, unsigned n) {
    return n >= 2 && crc16_ccitt(p, n - 2) == ((unsigned(p[n - 2]) << 8) | p[n - 1]);
}

const char *const kNames[Roles] = {"G", "P1", "P2"};
Preferences g_prefs;
uint8_t g_role = Unassigned;
uint32_t g_wireProfile = 0;
uint8_t g_channel = FC_WIFI_CHANNEL;
int8_t g_txPower = FC_WIFI_TX_POWER;
uint8_t g_rateId = FC_WIFI_RATE_ID;
bool g_auto = false;
PeerCfg g_peers[Roles] = {};
bool g_paired[Roles] = {};
bool g_radioInit = false;

RawPkt g_rxPool[RxPoolSlots];
QueueHandle_t g_rxFreeQ, g_rxInQ;
QueueHandle_t g_laneRxFreeQ[FC_LANE_COUNT], g_laneRxQ[FC_LANE_COUNT];
LaneMsg g_laneRxPool[FC_LANE_COUNT][LaneQueueDepth];
QueueHandle_t g_txFreeQ[Roles], g_txOutQ[Roles];
LaneMsg g_txPool[Roles][TxSlotsPerPeer];
TaskHandle_t g_radioTask = nullptr;
esp_timer_handle_t g_wakeTimer = nullptr;

uint8_t g_refillBuf[BatchBytes];
unsigned g_refillFrags = 0;
std::atomic<uint32_t> g_refillBypass{0}, g_refillFlush{0}, g_refillDiag{0};

PeerLink g_links[Roles];
std::atomic<uint32_t> g_busyMask{0}, g_macStartUs[Roles], g_macFailSeq[Roles];
std::atomic<uint32_t> g_macLastUs[Roles], g_macMaxUs[Roles], g_flightSeq[Roles], g_macDoneUs[Roles], g_macDoneSeq[Roles];
std::atomic<uint32_t> g_sessionId{0}, g_fault{0}, g_heardMask{0}, g_readyMask{0};
std::atomic<bool> g_online{false};
uint32_t g_tickets[Roles] = {}, g_myTicket = 0, g_lastJoinTxUs = 0, g_bundleWaitStart = 0;
bool g_bundleWaiting = false, g_pairWaiting = false;
uint32_t g_pairWaitStart = 0;
std::atomic<uint32_t> g_p2Pairs{0};
std::atomic<bool> g_p1SuffixReady{false};

std::atomic<uint32_t> g_probeSendMask{0}, g_probeRspMask{0}, g_probeTok{0}, g_probeSeq{0};
std::atomic<uint32_t> g_probeTxUs[Roles], g_probeRttUs[Roles];
std::atomic<bool>     g_probeEchoPend{false};
std::atomic<uint32_t> g_probeEchoSeq{0}, g_probeEchoTok{0};

std::atomic<uint32_t> g_txFrames[Roles], g_rxFrames[Roles], g_retries[Roles], g_macFails[Roles];
std::atomic<uint32_t> g_dupRx[Roles], g_gapRx[Roles], g_ackOnly[Roles], g_ackCarried[Roles];
std::atomic<uint32_t> g_qDrop[Roles], g_refillBatches{0}, g_bundles{0};
std::atomic<uint32_t> g_ackMaxUs[Roles], g_qMaxUs[Roles], g_dispMaxUs[Roles];
uint32_t g_rateErr = 0;

struct TraceEv { uint32_t us, dur; uint16_t len, seq; uint8_t kind, peer, tag, b0; };
constexpr unsigned TraceCap = 96;
TraceEv g_trace[TraceCap];
std::atomic<uint32_t> g_traceIdx{0};
static inline void traceEv(uint8_t kind, unsigned peer, uint8_t tag, uint8_t b0, unsigned len, uint32_t seq, uint32_t dur) {
    uint32_t i = g_traceIdx.fetch_add(1, std::memory_order_relaxed) % TraceCap;
    g_trace[i] = {uint32_t(esp_timer_get_time()), dur, uint16_t(len), uint16_t(seq), kind, uint8_t(peer), tag, b0};
}

static inline void wakeRadio() { if (g_radioTask) xTaskNotifyGive(g_radioTask); }
static inline void IRAM_ATTR wakeRadioIsr() {
    BaseType_t woken = pdFALSE;
    if (g_radioTask) vTaskNotifyGiveFromISR(g_radioTask, &woken);
    if (woken) portYIELD_FROM_ISR();
}
static void IRAM_ATTR onWakeTimer(void *) { wakeRadioIsr(); }

static void applyRate(uint8_t rateId) {
    esp_now_rate_config_t cfg = {};
    switch (rateId) {
        case 1: cfg.phymode = WIFI_PHY_MODE_HT20; cfg.rate = WIFI_PHY_RATE_MCS4_LGI; break;
        case 2: cfg.phymode = WIFI_PHY_MODE_11G;  cfg.rate = WIFI_PHY_RATE_54M; break;
        case 3: cfg.phymode = WIFI_PHY_MODE_11G;  cfg.rate = WIFI_PHY_RATE_24M; break;
        case 4: cfg.phymode = WIFI_PHY_MODE_11G;  cfg.rate = WIFI_PHY_RATE_12M; break;
        case 5: cfg.phymode = WIFI_PHY_MODE_HT20; cfg.rate = WIFI_PHY_RATE_MCS4_SGI; break;
        case 6: cfg.phymode = WIFI_PHY_MODE_HT20; cfg.rate = WIFI_PHY_RATE_MCS5_LGI; break;
        case 7: cfg.phymode = WIFI_PHY_MODE_11G;  cfg.rate = WIFI_PHY_RATE_48M; break;
        case 8: cfg.phymode = WIFI_PHY_MODE_11G;  cfg.rate = WIFI_PHY_RATE_36M; break;
        default: cfg.phymode = WIFI_PHY_MODE_HT20; cfg.rate = WIFI_PHY_RATE_MCS7_LGI; break;
    }
    for (unsigned i = 0; i < Roles; ++i) {
        if (i != g_role && g_paired[i]) {
            esp_err_t re = esp_now_set_peer_rate_config(g_peers[i].mac, &cfg);
            if (re != ESP_OK) g_rateErr = uint32_t(re);
        }
    }
}

static bool installPeer(unsigned idx, const PeerCfg &p) {
    esp_now_peer_info_t info = {};
    memcpy(info.peer_addr, p.mac, 6);
    memcpy(info.lmk, p.key, ESP_NOW_KEY_LEN);
    info.channel = g_channel;
    info.ifidx = WIFI_IF_STA;
    info.encrypt = true;
    esp_err_t r = esp_now_is_peer_exist(info.peer_addr) ? esp_now_mod_peer(&info) : esp_now_add_peer(&info);
    if (r != ESP_OK) return false;
    if (g_paired[idx] && memcmp(g_peers[idx].mac, p.mac, 6) != 0) esp_now_del_peer(g_peers[idx].mac);
    g_peers[idx] = p;
    g_paired[idx] = true;
    return true;
}

static int IRAM_ATTR peerFromMac(const uint8_t mac[6]) {
    for (unsigned i = 0; i < Roles; ++i) {
        if (i != g_role && g_paired[i] && memcmp(g_peers[i].mac, mac, 6) == 0) return int(i);
    }
    return -1;
}

#if ESP_IDF_VERSION_MAJOR >= 5
static void IRAM_ATTR onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    const uint8_t *mac = info ? info->src_addr : nullptr;
#else
static void IRAM_ATTR onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
    uint32_t now = uint32_t(esp_timer_get_time());
    if (!mac || !data || len < int(HeaderBytes) || len > int(MaxPacket) || data[0] != Magic) return;
    uint8_t slot;
    BaseType_t woken = pdFALSE;
    if (xQueueReceiveFromISR(g_rxFreeQ, &slot, &woken) != pdTRUE) {
        int p = peerFromMac(mac);
        if (p >= 0) g_qDrop[p].fetch_add(1, std::memory_order_relaxed);
        return;
    }
    RawPkt &pkt = g_rxPool[slot];
    pkt.rxUs = now;
    memcpy(pkt.mac, mac, 6);
    pkt.size = uint16_t(len);
    memcpy(pkt.bytes, data, len);
    xQueueSendFromISR(g_rxInQ, &slot, &woken);
    if (g_radioTask) vTaskNotifyGiveFromISR(g_radioTask, &woken);
    if (woken) portYIELD_FROM_ISR();
}

#if ESP_IDF_VERSION_MAJOR >= 5
static void IRAM_ATTR onSent(const wifi_tx_info_t *txInfo, esp_now_send_status_t status) {
    const uint8_t *mac = txInfo ? txInfo->des_addr : nullptr;
#else
static void IRAM_ATTR onSent(const uint8_t *mac, esp_now_send_status_t status) {
#endif
    uint32_t now = uint32_t(esp_timer_get_time());
    int p = mac ? peerFromMac(mac) : -1;
    if (p < 0) return;
    uint32_t dur = now - g_macStartUs[p].load(std::memory_order_relaxed);
    g_macLastUs[p].store(dur, std::memory_order_relaxed);
    g_macDoneSeq[p].store(g_flightSeq[p].load(std::memory_order_relaxed), std::memory_order_relaxed);
    g_macDoneUs[p].store(now, std::memory_order_release);
    uint32_t prev = g_macMaxUs[p].load(std::memory_order_relaxed);
    if (dur > prev) g_macMaxUs[p].store(dur, std::memory_order_relaxed);
    if (status != ESP_NOW_SEND_SUCCESS) {
        g_macFails[p].fetch_add(1, std::memory_order_relaxed);
        g_macFailSeq[p].store(g_flightSeq[p].load(std::memory_order_relaxed), std::memory_order_relaxed);
        traceEv('F', unsigned(p), 0, 0, 0, g_flightSeq[p].load(std::memory_order_relaxed), dur);
    } else {
        traceEv('S', unsigned(p), 0, 0, 0, g_flightSeq[p].load(std::memory_order_relaxed), dur);
    }
    if (g_role == 1 && p == 2) {
        uint32_t fseq = g_flightSeq[2].load(std::memory_order_relaxed);
        uint32_t rseq = g_p1Ready1Seq.load(std::memory_order_relaxed);
        if (rseq && fseq == rseq) {
            g_p1Ready1DoneUs.store(now, std::memory_order_relaxed);
            g_p1Ready1Hold.store(true, std::memory_order_release);
            g_p1Ready1Seq.store(0, std::memory_order_relaxed);
        }
    }
    g_busyMask.fetch_and(~(1U << p), std::memory_order_release);
    wakeRadioIsr();
}

static inline void buildHeader(uint8_t *buf, uint8_t dst, uint8_t tag, uint32_t session,
                               uint32_t seq, uint32_t ack) {
    buf[0] = Magic; buf[1] = g_role; buf[2] = dst; buf[3] = tag;
    wr32(buf + 4, session); wr32(buf + 8, seq); wr32(buf + 12, ack);
}

static esp_err_t IRAM_ATTR submitNow(unsigned dst, const uint8_t *buf, unsigned size, uint32_t seq) {
    if (dst >= Roles || dst == g_role || !g_paired[dst]) return ESP_FAIL;
    g_flightSeq[dst].store(seq, std::memory_order_relaxed);
    g_macStartUs[dst].store(uint32_t(esp_timer_get_time()), std::memory_order_relaxed);
    g_busyMask.fetch_or(1U << dst, std::memory_order_acq_rel);
    esp_err_t e = esp_now_send(g_peers[dst].mac, buf, size);
    if (e != ESP_OK) g_busyMask.fetch_and(~(1U << dst), std::memory_order_release);
    return e;
}

static bool IRAM_ATTR deliverLane(unsigned lane, const uint8_t *data, unsigned len) {
    if (len > MaxPayload || lane >= FC_LANE_COUNT) return false;
    uint8_t slot;
    if (xQueueReceive(g_laneRxFreeQ[lane], &slot, 0) != pdTRUE) return false;
    LaneMsg &m = g_laneRxPool[lane][slot];
    m.len = uint16_t(len); m.tag = 0; m.urgent = 1;
    m.queuedUs = 0;
    memcpy(m.data, data, len);
    xQueueSend(g_laneRxQ[lane], &slot, 0);
    fc_ctrl_wake();
    return true;
}

static bool IRAM_ATTR validBatchPayload(const uint8_t *p) {
    for (unsigned j = 0; j < 4; ++j) {
        if (p[FragBytes * j] != 0x30U + j) return false;
    }
    return p[4 * FragBytes] == 0x34U;
}

static void IRAM_ATTR confirmThrough(unsigned peer, uint32_t ackNum, uint32_t now) {
    PeerLink &pl = g_links[peer];
    while (pl.count) {
        Flight &f = pl.flight[pl.head];
        if (f.seq > ackNum) break;
        uint32_t age = now - f.startUs;
        if (age > g_ackMaxUs[peer].load(std::memory_order_relaxed))
            g_ackMaxUs[peer].store(age, std::memory_order_relaxed);
        if (f.attempts == 1) {
            uint32_t est = age + 450U;
            if (est > RetryMaintCap) est = RetryMaintCap;
            pl.retryEstUs = (7U * pl.retryEstUs + est) / 8U;
            if (pl.retryEstUs < 900U) pl.retryEstUs = 900U;
        }
        pl.head = (pl.head + 1U) % FlightCap;
        --pl.count;
    }
}

static void sendJoin(unsigned dst) {
    if (g_busyMask.load(std::memory_order_acquire) & (1U << dst)) return;
    uint8_t pkt[HeaderBytes + 16] = {};
    uint32_t sid = g_sessionId.load(std::memory_order_acquire);
    buildHeader(pkt, dst, TAG_JOIN, sid, 0, 0);
    uint8_t *b = pkt + HeaderBytes;
    wr32(b + 0, g_myTicket);
    wr32(b + 4, sid);
    wr32(b + 8, g_wireProfile);
    b[12] = uint8_t(g_heardMask.load(std::memory_order_relaxed));
    b[13] = uint8_t(g_readyMask.load(std::memory_order_relaxed));
    submitNow(dst, pkt, sizeof(pkt), 0);
}

static void handleJoin(unsigned src, const uint8_t *b, unsigned plen) {
    if (plen != 16) return;
    if (g_online.load(std::memory_order_acquire)) {
        /* If a peer missed our final readyMask=7 JOIN before we went online, re-send it. */
        if (g_role == 0 && rd32(b + 8) == g_wireProfile && rd32(b + 4) == g_sessionId.load()) {
            sendJoin(src);
        }
        return;
    }
    uint32_t peerTicket = rd32(b + 0), peerSid = rd32(b + 4), peerProf = rd32(b + 8);
    uint8_t peerHeard = b[12], peerReady = b[13];
    if (!peerTicket) return;
    if (peerProf != g_wireProfile) { fc_radio_fail(91); return; }
    if (g_tickets[src] && g_tickets[src] != peerTicket) {
        memset(g_tickets, 0, sizeof(g_tickets));
        g_heardMask.store(1U << g_role);
        g_readyMask.store(0);
        g_sessionId.store(0);
    }
    g_tickets[src] = peerTicket;
    uint32_t hm = g_heardMask.load() | (1U << g_role) | (1U << src);
    g_heardMask.store(hm);
    if (g_role == 0) {
        if (hm == 7U && peerHeard == 7U && !g_sessionId.load()) {
            uint32_t sid;
            do { esp_fill_random(&sid, sizeof(sid)); } while (!sid);
            g_sessionId.store(sid, std::memory_order_release);
            g_readyMask.store(1U);
        }
        uint32_t sid = g_sessionId.load();
        if (sid && peerSid == sid && (peerReady & (1U << src))) {
            uint32_t rm = g_readyMask.load() | (1U << src);
            g_readyMask.store(rm);
            if (rm == 7U) {
                g_online.store(true, std::memory_order_release);
                sendJoin(1U); sendJoin(2U);
                fc_ctrl_wake();
            }
        }
    } else {
        if (src == 0 && peerSid) {
            g_sessionId.store(peerSid, std::memory_order_release);
            g_readyMask.store(g_readyMask.load() | (1U << g_role));
        }
        uint32_t sid = g_sessionId.load();
        if (sid && peerSid == sid) {
            g_readyMask.store(g_readyMask.load() | peerReady);
            if (src == 0 && peerReady == 7U) {
                g_online.store(true, std::memory_order_release);
                fc_ctrl_wake();
            }
        }
    }
}

static uint32_t wantAckHoldUs(unsigned src, uint8_t tag, const uint8_t *body, unsigned plen) {
    (void)src;
    if (tag == TAG_GP2_BOOT) return AckHoldBootUs;
    uint8_t b0 = plen ? body[0] : 0U;
    if (tag == TAG_GP1 && (b0 >= 0xB0U && b0 <= 0xB7U)) return AckHoldBootUs;
    /* Keep full 22 ms piggyback ACK on all data links: eliminates standalone ackOnly air spam. */
    return AckHoldPiggyUs;
}

static unsigned retryDelayUs(unsigned peer, const Flight &f) {
    uint8_t b0 = (f.size > HeaderBytes) ? f.bytes[HeaderBytes] : 0U;
    if (f.tag == TAG_GP2_BOOT || (f.tag == TAG_GP1 && b0 >= 0xB0U && b0 <= 0xB7U)) {
        unsigned d = RetryBootFloor << (f.attempts > 1 ? 1 : 0);
        return d > RetryBootCap ? RetryBootCap : d;
    }
    /* Conservative 12-13 ms post-onSent retry ONLY on the 4 request frames that ALWAYS trigger
     * an immediate reverse data reply carrying a free piggybacked ACK (0 extra ackOnly packets,
     * near-0 false duplicates, yet >2x faster than 28 ms on a real air drop!). */
    uint32_t fastBase = 0U, fastCap = 0U;
    if (g_role == 0 && peer == 1 && f.tag == TAG_GP1 && b0 == 0x01U) {
        fastBase = 12000U; fastCap = 20000U;
    } else if (g_role == 0 && peer == 2 && f.tag == TAG_GP2_DATA && b0 == 0x36U) {
        fastBase = 13000U; fastCap = 22000U;
    } else if (g_role == 1 && peer == 2 && f.tag == TAG_P1P2 && b0 == 0x03U) {
        fastBase = 12000U; fastCap = 20000U;
    } else if (g_role == 2 && peer == 1 && (f.tag == TAG_P1P2_PAIR || (f.tag == TAG_P1P2 && (b0 == 0x03U || b0 == 0x04U)))) {
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
        /* Without 0x05 READY1, P1 piggybacks PAIR's ACK on next-step 0x02 PREFIX (~12.5ms post-apply). */
        fastBase = 16000U; fastCap = 24000U;
#else
        fastBase = 12000U; fastCap = 20000U;
#endif
    }
    if (fastBase) {
        uint32_t d = fastBase;
        if (f.attempts > 1) d += d / 2U;
        return d > fastCap ? fastCap : d;
    }
    const PeerLink &pl = g_links[peer];
    uint32_t mac = g_macLastUs[peer].load(std::memory_order_relaxed);
    if (mac < pl.macAvgUs) mac = pl.macAvgUs;
    if (mac > 8000U) mac = 8000U;
    uint32_t floor = f.urgent ? RetryUrgentFloor : RetryMaintFloor;
    uint32_t cap   = f.urgent ? RetryUrgentCap   : RetryMaintCap;
    uint32_t d = pl.retryEstUs + mac + 300U;
    if (d < floor) d = floor;
    if (f.attempts > 1) d += d / 2U;
    return d > cap ? cap : d;
}

static void IRAM_ATTR handlePacket(const RawPkt &pkt) {
    const uint8_t *p = pkt.bytes;
    int src = peerFromMac(pkt.mac);
    if (src < 0 || p[1] != unsigned(src) || p[2] != g_role) return;
    uint8_t tag = p[3];
    uint32_t sid = rd32(p + 4), seq = rd32(p + 8), ack = rd32(p + 12);
    unsigned plen = pkt.size - HeaderBytes;
    const uint8_t *body = p + HeaderBytes;

    if (tag == TAG_JOIN) { handleJoin(unsigned(src), body, plen); return; }
    if (tag == TAG_PROBE_REQ) {
        if (g_role != 0 && src == 0 && sid == ProbeSessionId && plen == ProbePayloadBytes) {
            g_probeEchoSeq.store(seq, std::memory_order_relaxed);
            g_probeEchoTok.store(ack, std::memory_order_relaxed);
            g_probeEchoPend.store(true, std::memory_order_release);
        }
        return;
    }
    if (tag == TAG_PROBE_RSP) {
        if (g_role == 0 && src > 0 && sid == ProbeSessionId && plen == ProbePayloadBytes &&
            seq == g_probeSeq.load(std::memory_order_relaxed) &&
            ack == g_probeTok.load(std::memory_order_relaxed)) {
            uint32_t rtt = pkt.rxUs - g_probeTxUs[src].load(std::memory_order_relaxed);
            g_probeRttUs[src].store(rtt, std::memory_order_relaxed);
            g_probeRspMask.fetch_or(1U << src, std::memory_order_release);
        }
        return;
    }
    if (!g_online.load(std::memory_order_acquire) || sid != g_sessionId.load(std::memory_order_acquire)) return;

    uint32_t disp = uint32_t(esp_timer_get_time()) - pkt.rxUs;
    if (disp > g_dispMaxUs[src].load(std::memory_order_relaxed))
        g_dispMaxUs[src].store(disp, std::memory_order_relaxed);

    PeerLink &pl = g_links[src];
    if (tag == TAG_ACK) {
        traceEv('a', unsigned(src), tag, 0, 0, ack, 0);
        if (plen == 0) confirmThrough(unsigned(src), ack, pkt.rxUs);
        return;
    }
    if (!seq || !plen || plen > MaxPayload) return;
    traceEv('R', unsigned(src), tag, body[0], plen, seq, ack);
    confirmThrough(unsigned(src), ack, pkt.rxUs);
    g_rxFrames[src].fetch_add(1, std::memory_order_relaxed);

    if (seq <= pl.rxSeq) {
        g_dupRx[src].fetch_add(1, std::memory_order_relaxed);
        pl.ackUrgent = true;
    } else if (seq != pl.rxSeq + 1U) {
        g_gapRx[src].fetch_add(1, std::memory_order_relaxed);
        pl.ackUrgent = true;
    } else {
        bool ok = false;
        if (tag == TAG_GP1 && ((g_role == 0 && src == 1) || (g_role == 1 && src == 0))) {
            ok = deliverLane(FC_LANE_GP1, body, plen);
        } else if (tag == TAG_GP2_BOOT && ((g_role == 0 && src == 2) || (g_role == 2 && src == 0))) {
            ok = deliverLane(FC_LANE_GP2_BOOT, body, plen);
        } else if (tag == TAG_GP2_DATA && ((g_role == 0 && src == 2) || (g_role == 2 && src == 0))) {
            ok = deliverLane(FC_LANE_GP2_DATA, body, plen);
        } else if (tag == TAG_GP2_REFILL && g_role == 2 && src == 0 && plen == BatchBytes && validBatchPayload(body)) {
            if (uxQueueMessagesWaiting(g_laneRxFreeQ[FC_LANE_GP2_DATA]) >= 5U) {
                ok = true;
                for (unsigned j = 0; j < 4; ++j) ok &= deliverLane(FC_LANE_GP2_DATA, body + FragBytes * j, FragBytes);
                ok &= deliverLane(FC_LANE_GP2_DATA, body + 4 * FragBytes, QueryBytes);
                g_refillBatches.fetch_add(1, std::memory_order_relaxed);
            }
        } else if (tag == TAG_GP2_BUNDLE && g_role == 2 && src == 0 && plen == BundleBytes &&
                   body[0] == 0xBAU && validBatchPayload(body + DriveBytes)) {
            if (uxQueueMessagesWaiting(g_laneRxFreeQ[FC_LANE_GP2_DATA]) >= 6U) {
                ok = deliverLane(FC_LANE_GP2_DATA, body, DriveBytes);
                const uint8_t *rp = body + DriveBytes;
                for (unsigned j = 0; j < 4; ++j) ok &= deliverLane(FC_LANE_GP2_DATA, rp + FragBytes * j, FragBytes);
                ok &= deliverLane(FC_LANE_GP2_DATA, rp + 4 * FragBytes, QueryBytes);
                g_bundles.fetch_add(1, std::memory_order_relaxed);
            }
        } else if (tag == TAG_P1P2 && ((g_role == 1 && src == 2) || (g_role == 2 && src == 1))) {
            if (g_role == 2 && plen == 69U && body[0] == 0x03U) g_p1SuffixReady.store(true, std::memory_order_relaxed);
            ok = deliverLane(FC_LANE_P1P2, body, plen);
        } else if (tag == TAG_P1P2_PAIR && g_role == 1 && src == 2 && plen == 138U &&
                   body[0] == 0x03U && body[69] == 0x04U) {
            if (uxQueueMessagesWaiting(g_laneRxFreeQ[FC_LANE_P1P2]) >= 2U) {
                ok = deliverLane(FC_LANE_P1P2, body, 69U) && deliverLane(FC_LANE_P1P2, body + 69U, 69U);
                g_p2Pairs.fetch_add(1, std::memory_order_relaxed);
            }
        } else {
            return;
        }
        if (!ok) { g_qDrop[src].fetch_add(1, std::memory_order_relaxed); return; }
        pl.rxSeq = seq;
    }

    {
        uint32_t wantHold = wantAckHoldUs(unsigned(src), tag, body, plen);
        if (!pl.ackPending) {
            pl.ackPending = true;
            pl.ackSinceUs = pkt.rxUs;
            pl.ackHoldUs = wantHold;
        } else {
            uint32_t newDue = pkt.rxUs + wantHold;
            uint32_t curDue = pl.ackSinceUs + pl.ackHoldUs;
            if (int32_t(newDue - curDue) < 0) {
                pl.ackSinceUs = pkt.rxUs;
                pl.ackHoldUs = wantHold;
            }
        }
    }
}

static uint32_t IRAM_ATTR scheduleOutput(bool *didSend) {
    *didSend = false;
    uint32_t now = uint32_t(esp_timer_get_time());
    if (!g_online.load(std::memory_order_acquire)) {
        if (now - g_lastJoinTxUs >= JoinPeriodUs) {
            g_lastJoinTxUs = now;
            for (unsigned i = 0; i < Roles; ++i) {
                if (i != g_role && g_paired[i]) sendJoin(i);
            }
        }
        return 10000U;
    }
    uint32_t nextWakeUs = 20000U;
    uint32_t busy = g_busyMask.load(std::memory_order_acquire);
    for (unsigned i = 0; i < Roles; ++i) {
        if (i == g_role) continue;
        if ((busy & (1U << i)) && (now - g_macStartUs[i].load(std::memory_order_relaxed) >= MacStuckUs)) {
            fc_radio_fail(92);
            return 20000U;
        }
    }
    static unsigned rr = 0;
    int best = -1;
    unsigned chosen = 0, op = 0;
    uint32_t sid = g_sessionId.load(std::memory_order_relaxed);
    for (unsigned j = 0; j < Roles; ++j) {
        unsigned i = (rr + j) % Roles;
        if (i == g_role) continue;
        PeerLink &pl = g_links[i];
        for (unsigned k = 0; k < pl.count; ++k) {
            const Flight &f = pl.flight[(pl.head + k) % FlightCap];
            if (now - f.startUs >= f.limitUs) { fc_radio_fail(93); return 20000U; }
        }
        if (busy & (1U << i)) { continue; }
        if (!pl.hasStaged) {
            uint8_t slot;
            if (xQueueReceive(g_txOutQ[i], &slot, 0) == pdTRUE) {
                pl.staged = g_txPool[i][slot];
                xQueueSend(g_txFreeQ[i], &slot, 0);
                pl.hasStaged = true;
            }
        }
        bool waitingBundle = false;
        if (g_role == 0 && i == 2 && pl.hasStaged && pl.staged.tag == TAG_GP2_DATA &&
            pl.staged.len == DriveBytes && pl.staged.data[0] == 0xBAU) {
            uint8_t peekSlot;
            if (xQueuePeek(g_txOutQ[i], &peekSlot, 0) == pdTRUE &&
                g_txPool[i][peekSlot].tag == TAG_GP2_REFILL &&
                g_txPool[i][peekSlot].len == BatchBytes) {
                xQueueReceive(g_txOutQ[i], &peekSlot, 0);
                memcpy(pl.staged.data + DriveBytes, g_txPool[i][peekSlot].data, BatchBytes);
                pl.staged.len = BundleBytes;
                pl.staged.tag = TAG_GP2_BUNDLE;
                xQueueSend(g_txFreeQ[i], &peekSlot, 0);
                g_bundleWaiting = false;
                g_bundles.fetch_add(1, std::memory_order_relaxed);
            } else if (BundleWaitUs > 0U && !g_bundleWaiting) {
                g_bundleWaiting = true; g_bundleWaitStart = now; waitingBundle = true;
                if (BundleWaitUs < nextWakeUs) nextWakeUs = BundleWaitUs;
            } else if (BundleWaitUs > 0U && now - g_bundleWaitStart < BundleWaitUs) {
                waitingBundle = true;
                uint32_t rem = BundleWaitUs - (now - g_bundleWaitStart);
                if (rem < nextWakeUs) nextWakeUs = rem;
            } else { g_bundleWaiting = false; }
        }
        if (g_role == 2 && i == 1 && pl.hasStaged && pl.staged.tag == TAG_P1P2 &&
            pl.staged.len == 69U && pl.staged.data[0] == 0x03U) {
            uint8_t peekSlot;
            if (xQueuePeek(g_txOutQ[i], &peekSlot, 0) == pdTRUE &&
                g_txPool[i][peekSlot].tag == TAG_P1P2 &&
                g_txPool[i][peekSlot].len == 69U &&
                g_txPool[i][peekSlot].data[0] == 0x04U) {
                xQueueReceive(g_txOutQ[i], &peekSlot, 0);
                memcpy(pl.staged.data + 69U, g_txPool[i][peekSlot].data, 69U);
                pl.staged.len = 138U;
                pl.staged.tag = TAG_P1P2_PAIR;
                pl.staged.urgent = 1U;
                xQueueSend(g_txFreeQ[i], &peekSlot, 0);
                g_pairWaiting = false;
                g_p1SuffixReady.store(false, std::memory_order_relaxed);
                g_p2Pairs.fetch_add(1, std::memory_order_relaxed);
            } else {
                uint32_t pw = g_pairWaitUs.load(std::memory_order_relaxed);
                uint32_t lim = g_p1SuffixReady.load(std::memory_order_relaxed) ? (pw ? pw + 300U : 0U) : pw;
                if (lim == 0U) { g_pairWaiting = false; g_p1SuffixReady.store(false, std::memory_order_relaxed); }
                else if (!g_pairWaiting) {
                    g_pairWaiting = true; g_pairWaitStart = now; waitingBundle = true;
                    if (lim < nextWakeUs) nextWakeUs = lim;
                } else if (now - g_pairWaitStart < lim) {
                    waitingBundle = true;
                    uint32_t rem = lim - (now - g_pairWaitStart);
                    if (rem < nextWakeUs) nextWakeUs = rem;
                } else {
                    g_pairWaiting = false;
                    g_p1SuffixReady.store(false, std::memory_order_relaxed);
                }
            }
        }
        if (g_role == 1 && i == 2 && pl.hasStaged && pl.staged.tag == TAG_P1P2) {
            /* TDMA P1 finish order: (1) P1->G 0x06 result, (2) P1->P2 0x05 READY1,
             * (3) 1000us quiet gap for P2->G 0x38, then (4) P1->P2 581B 0x02 prefix. */
            bool p1ToGBusy = (busy & 1U) || g_links[0].hasStaged || uxQueueMessagesWaiting(g_txOutQ[0]) > 0U;
            if (pl.staged.len <= 8U && pl.staged.data[0] == 0x05U) {
                if (p1ToGBusy) {
                    waitingBundle = true;
                } else {
                    uint32_t el = now - pl.staged.queuedUs;
                    if (el < 160U) {
                        waitingBundle = true;
                        uint32_t rem = 160U - el;
                        if (rem < nextWakeUs) nextWakeUs = rem;
                    }
                }
            } else if (pl.staged.len > 200U && pl.staged.data[0] == 0x02U) {
                if (p1ToGBusy || g_p1Ready1Seq.load(std::memory_order_relaxed) != 0U) {
                    waitingBundle = true;
#if !(defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13)
                } else if (g_p1Ready1Hold.load(std::memory_order_acquire)) {
                    uint32_t el = now - g_p1Ready1DoneUs.load(std::memory_order_relaxed);
                    if (el < 1000U) {
                        waitingBundle = true;
                        uint32_t rem = 1000U - el;
                        if (rem < nextWakeUs) nextWakeUs = rem;
                    } else {
                        g_p1Ready1Hold.store(false, std::memory_order_relaxed);
                    }
#endif
                }
            }
        }
        bool dueAck = pl.ackPending && (pl.ackUrgent || (now - pl.ackSinceUs >= pl.ackHoldUs));
        if (pl.ackPending && !dueAck) {
            uint32_t rem = pl.ackHoldUs - (now - pl.ackSinceUs);
            if (rem < nextWakeUs) nextWakeUs = rem;
        }
        bool doRetry = false;
        if (pl.count) {
            Flight &f = pl.flight[pl.head];
            uint32_t failSeq = g_macFailSeq[i].load(std::memory_order_relaxed);
            if (failSeq && failSeq == f.seq) {
                uint32_t el = now - f.lastUs;
                if (el >= MacFailRetryGapUs) { doRetry = true; g_macFailSeq[i].store(0, std::memory_order_relaxed); }
                else if (MacFailRetryGapUs - el < nextWakeUs) nextWakeUs = MacFailRetryGapUs - el;
            }
            if (!doRetry) {
                if (!f.doneUs) {
                    if (g_macDoneSeq[i].load(std::memory_order_acquire) == f.seq) {
                        f.doneUs = g_macDoneUs[i].load(std::memory_order_relaxed);
                    } else {
                        f.doneUs = f.lastUs;
                    }
                }
                uint32_t rw = retryDelayUs(i, f), el = now - f.doneUs;
                if (el >= rw) doRetry = true;
                else if (rw - el < nextWakeUs) nextWakeUs = rw - el;
            }
        }
        bool doFresh = pl.hasStaged && !waitingBundle && (pl.count < FlightCap) && (pl.staged.urgent || !busy);
        int score = -1; unsigned candOp = 0;
        if (doRetry) { score = pl.flight[pl.head].urgent ? 40 : 28; candOp = 2; }
        else if (doFresh) {
            if (pl.staged.urgent) {
                if (g_role == 0) {
                    score = (i == 1 && pl.staged.data[0] == 0x01U) ? 34 : (i == 2 && pl.staged.data[0] == 0x36U ? 28 : 25);
                } else if (g_role == 1) {
                    score = (i == 0 && pl.staged.data[0] == 0x06U) ? 34 :
                            (i == 2 && pl.staged.len <= 8U && pl.staged.data[0] == 0x05U) ? 30 : 25;
                } else {
                    /* P2: always transmit PAIR (138B -> P1) before 0x38 RESULT (45B -> G) so P1's
                     * ~167us finish compute overlaps P2->G 0x38 on air. */
                    score = (i == 1 && (pl.staged.tag == TAG_P1P2_PAIR ||
                                        (pl.staged.tag == TAG_P1P2 &&
                                         (pl.staged.data[0] == 0x03U || pl.staged.data[0] == 0x04U))))
                                ? 34
                                : ((i == 0 && pl.staged.data[0] == 0x38U) ? 28 : 25);
                }
            } else {
                score = (pl.staged.tag == TAG_GP2_REFILL) ? 6 : 12;
            }
            candOp = 1;
        }
        else if (dueAck && !busy) { score = pl.ackUrgent ? 10 : 4; candOp = 3; }
        if (candOp && dueAck && candOp != 3) score += 2;
        if (candOp && score > best) { best = score; chosen = i; op = candOp; }
    }
    if (best < 0 || !op) return nextWakeUs;
    rr = (chosen + 1U) % Roles;
    PeerLink &pl = g_links[chosen];
    pl.macAvgUs = (7U * pl.macAvgUs + g_macLastUs[chosen].load(std::memory_order_relaxed)) / 8U;
    if (op == 3) {
        uint8_t ack[HeaderBytes];
        buildHeader(ack, chosen, TAG_ACK, sid, 0, pl.rxSeq);
        if (submitNow(chosen, ack, sizeof(ack), 0) == ESP_OK) {
            traceEv('A', chosen, TAG_ACK, 0, sizeof(ack), pl.rxSeq, 0);
            g_ackOnly[chosen].fetch_add(1, std::memory_order_relaxed);
            pl.ackPending = false; pl.ackUrgent = false;
            *didSend = true;
        }
        return nextWakeUs;
    }
    Flight &f = pl.flight[(pl.head + (op == 1 ? pl.count : 0U)) % FlightCap];
    if (op == 1) {
        uint32_t seq = ++pl.txSeq;
        buildHeader(f.bytes, chosen, pl.staged.tag, sid, seq, pl.rxSeq);
        memcpy(f.bytes + HeaderBytes, pl.staged.data, pl.staged.len);
        f.size = uint16_t(HeaderBytes + pl.staged.len);
        f.tag = pl.staged.tag; f.urgent = pl.staged.urgent;
        f.attempts = 0; f.seq = seq; f.startUs = now;
        f.limitUs = (f.tag == TAG_GP2_BOOT) ? FlightLimitBootUs : FlightLimitRunUs;
    } else { wr32(f.bytes + 12, pl.rxSeq); }
    f.lastUs = now; f.doneUs = 0U;
    bool isP1Ready1 = (op == 1 && g_role == 1 && chosen == 2 && f.tag == TAG_P1P2 &&
                       f.size <= HeaderBytes + 8U && f.bytes[HeaderBytes] == 0x05U);
    if (isP1Ready1) {
        g_p1Ready1Seq.store(f.seq, std::memory_order_relaxed);
        g_p1Ready1Hold.store(false, std::memory_order_relaxed);
    }
    traceEv(op == 1 ? 'T' : 'Y', chosen, f.tag, f.bytes[HeaderBytes], f.size - HeaderBytes, f.seq, pl.rxSeq);
    if (submitNow(chosen, f.bytes, f.size, f.seq) == ESP_OK) {
        ++f.attempts;
        if (op == 1) {
            int32_t qage = int32_t(uint32_t(esp_timer_get_time()) - pl.staged.queuedUs);
            if (qage > 0 && uint32_t(qage) > g_qMaxUs[chosen].load(std::memory_order_relaxed))
                g_qMaxUs[chosen].store(uint32_t(qage), std::memory_order_relaxed);
            if (g_role == 2 && f.tag == TAG_P1P2 && f.size == HeaderBytes + 69U && f.bytes[HeaderBytes] == 0x03U) {
                g_pairWaiting = false; g_p1SuffixReady.store(false, std::memory_order_relaxed);
            }
            pl.hasStaged = false; ++pl.count;
            g_txFrames[chosen].fetch_add(1, std::memory_order_relaxed);
        } else { g_retries[chosen].fetch_add(1, std::memory_order_relaxed); }
        if (pl.ackPending) g_ackCarried[chosen].fetch_add(1, std::memory_order_relaxed);
        pl.ackPending = false; pl.ackUrgent = false;
        *didSend = true;
    } else if (isP1Ready1) {
        g_p1Ready1Seq.store(0, std::memory_order_relaxed);
    }
    return nextWakeUs;
}

static void IRAM_ATTR radioTaskFn(void *) {
    esp_timer_create_args_t ta = {};
    ta.callback = onWakeTimer;
    ta.name = "fc-rwake";
    if (esp_timer_create(&ta, &g_wakeTimer) != ESP_OK) {
        fc_radio_fail(94);
        vTaskDelete(nullptr);
        return;
    }
    bool timerArmed = false;
    for (;;) {
        uint8_t slot;
        unsigned drained = 0;
        while (drained < 16 && xQueueReceive(g_rxInQ, &slot, 0) == pdTRUE) {
            handlePacket(g_rxPool[slot]);
            xQueueSend(g_rxFreeQ, &slot, 0);
            ++drained;
        }
        if (g_role != 0 && g_probeEchoPend.load(std::memory_order_acquire)) {
            if (!(g_busyMask.load(std::memory_order_acquire) & 1U) && g_paired[0]) {
                uint8_t pkt[HeaderBytes + ProbePayloadBytes] = {};
                buildHeader(pkt, 0, TAG_PROBE_RSP, ProbeSessionId,
                            g_probeEchoSeq.load(std::memory_order_relaxed),
                            g_probeEchoTok.load(std::memory_order_relaxed));
                if (submitNow(0, pkt, sizeof(pkt), 0) == ESP_OK) {
                    g_probeEchoPend.store(false, std::memory_order_release);
                }
            }
        }
        if (g_role == 0) {
            uint32_t pm = g_probeSendMask.load(std::memory_order_acquire);
            if (pm) {
                uint32_t busy = g_busyMask.load(std::memory_order_acquire);
                for (unsigned p = 1; p < Roles; ++p) {
                    if ((pm & (1U << p)) && !(busy & (1U << p)) && g_paired[p]) {
                        uint8_t pkt[HeaderBytes + ProbePayloadBytes] = {};
                        buildHeader(pkt, uint8_t(p), TAG_PROBE_REQ, ProbeSessionId,
                                    g_probeSeq.load(std::memory_order_relaxed),
                                    g_probeTok.load(std::memory_order_relaxed));
                        g_probeTxUs[p].store(uint32_t(esp_timer_get_time()), std::memory_order_relaxed);
                        if (submitNow(p, pkt, sizeof(pkt), 0) == ESP_OK) {
                            g_probeSendMask.fetch_and(~(1U << p), std::memory_order_release);
                        }
                    }
                }
            }
        }
        uint32_t waitUs = 20000U;
        for (unsigned sent = 0; sent < Roles; ++sent) {
            bool didSend = false;
            waitUs = scheduleOutput(&didSend);
            if (!didSend) break;
        }
        if (uxQueueMessagesWaiting(g_rxInQ) > 0U) continue;
        if (waitUs < 5000U) {
            if (waitUs < 80U) waitUs = 80U;
            if (timerArmed) esp_timer_stop(g_wakeTimer);
            esp_timer_start_once(g_wakeTimer, waitUs);
            timerArmed = true;
        } else if (timerArmed) {
            esp_timer_stop(g_wakeTimer);
            timerArmed = false;
        }
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
    }
}

static bool IRAM_ATTR enqueueToPeer(unsigned dst, uint8_t tag, const uint8_t *data, unsigned len, unsigned urgent) {
    if (dst >= Roles || dst == g_role || len > MaxPayload) return false;
    uint8_t slot;
    if (xQueueReceive(g_txFreeQ[dst], &slot, 0) != pdTRUE) {
        g_qDrop[dst].fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    LaneMsg &m = g_txPool[dst][slot];
    m.len = uint16_t(len); m.tag = tag; m.urgent = uint8_t(urgent ? 1 : 0);
    m.queuedUs = uint32_t(esp_timer_get_time());
    memcpy(m.data, data, len);
    traceEv('Q', dst, tag, data[0], len, 0, urgent);
    xQueueSend(g_txOutQ[dst], &slot, 0);
    wakeRadio();
    return true;
}

static int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}
static bool parseHex(const char *s, uint8_t *out, size_t n, bool mac) {
    if (!s || strlen(s) != n * 2 + (mac ? n - 1 : 0)) return false;
    for (size_t i = 0; i < n; ++i) {
        int hi = hexNibble(*s++), lo = hexNibble(*s++);
        if (hi < 0 || lo < 0) return false;
        out[i] = uint8_t((hi << 4) | lo);
        if (mac && i + 1 < n && *s++ != ':') return false;
    }
    return true;
}

static void printStatus() {
    FcRadioStats st;
    RadioLink_GetStats(&st);
    char extra[240] = {};
    fc_control_status(extra, sizeof(extra));
    Serial.printf(
        "FC4 role=%s mac=%s ch=%u pwr=%d rate=%u auto=%u paired=%u%u%u prof=0x%08X sid=0x%08X "
        "online=%u fault=%u heard=%u ready=%u batch=%u bundle=%u %s\n",
        g_role < Roles ? kNames[g_role] : "unset", WiFi.macAddress().c_str(),
        st.channel, int(g_txPower), st.rate_id, g_auto ? 1U : 0U,
        g_paired[0], g_paired[1], g_paired[2], g_wireProfile, st.session_id,
        st.online, st.fault, st.heard_mask, st.ready_mask, st.refill_batches, st.bundles, extra);
}
#if FC_ROLE == 0
extern "C" { void fc_motor_diag(char *buf, size_t cap); }
#endif
#if FC_ROLE == 0 && defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
extern "C" { extern volatile uint16_t g_wl_hist[10]; extern volatile uint32_t g_wl_refill_def; }
#endif
static void printStats() {
#if FC_ROLE == 0
    { char mdiag[160] = {}; fc_motor_diag(mdiag, sizeof(mdiag)); Serial.println(mdiag); }
#endif
#if FC_ROLE == 0 && defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    Serial.printf("wl_hist=%u,%u,%u,%u,%u,%u,%u,%u,%u,%u refDef=%u\n",
                  unsigned(g_wl_hist[0]), unsigned(g_wl_hist[1]), unsigned(g_wl_hist[2]),
                  unsigned(g_wl_hist[3]), unsigned(g_wl_hist[4]), unsigned(g_wl_hist[5]),
                  unsigned(g_wl_hist[6]), unsigned(g_wl_hist[7]), unsigned(g_wl_hist[8]),
                  unsigned(g_wl_hist[9]), unsigned(g_wl_refill_def));
#endif
    FcRadioStats st;
    RadioLink_GetStats(&st);
    for (unsigned i = 0; i < Roles; ++i) {
        if (i == g_role) continue;
        Serial.printf(
            "  link %s->%s tx=%u rx=%u retry=%u macfail=%u dup=%u gap=%u ackOnly=%u ackCarry=%u "
            "qDrop=%u macMax=%u ackMax=%u qMax=%u dispMax=%u\n",
            kNames[g_role], kNames[i], st.tx_frames[i], st.rx_frames[i], st.retries[i], st.mac_fail[i],
            st.dup_rx[i], st.gap_rx[i], st.ack_only[i], st.ack_carried[i], st.queue_drop[i],
            st.mac_max_us[i], st.ack_max_us[i], st.queue_max_us[i], st.dispatch_max_us[i]);
    }
}

#if FC_ROLE == 0 && defined(FC_SELF_REPLAY) && FC_SELF_REPLAY
extern "C" void SimM_Cli(const char *cmd);
#endif
static void handleCli(char *line) {
#if FC_ROLE == 0 && defined(FC_SELF_REPLAY) && FC_SELF_REPLAY
    if (!strncmp(line, "replay ", 7)) { SimM_Cli(line); return; }
#endif
    if (!strcmp(line, "status")) { printStatus(); return; }
    if (!strcmp(line, "stats"))  { Serial.printf("rate_err=%u pairs=%u refBypass=%u refFlush=%u refDiag=0x%06X\n", g_rateErr, g_p2Pairs.load(), g_refillBypass.load(), g_refillFlush.load(), g_refillDiag.load()); printStats(); return; }
    if (!strcmp(line, "trace"))  {
        uint32_t end = g_traceIdx.load();
        uint32_t start = end > TraceCap ? end - TraceCap : 0;
        uint32_t t0 = start < end ? g_trace[start % TraceCap].us : 0;
        for (uint32_t k = start; k < end; ++k) {
            const TraceEv &e = g_trace[k % TraceCap];
            Serial.printf("TR +%u %c %s->%s tag=%u b0=0x%02X len=%u seq=%u dur=%u\n",
                          unsigned(e.us - t0), e.kind,
                          e.kind == 'R' || e.kind == 'a' ? kNames[e.peer] : kNames[g_role],
                          e.kind == 'R' || e.kind == 'a' ? kNames[g_role] : kNames[e.peer],
                          unsigned(e.tag), unsigned(e.b0), unsigned(e.len), unsigned(e.seq), unsigned(e.dur));
        }
        Serial.println("TR_END");
        return;
    }
    if (!strncmp(line, "pairwait ", 9)) {
        unsigned pw = strtoul(line + 9, nullptr, 10);
        if (pw <= 12000U) { g_pairWaitUs.store(pw, std::memory_order_relaxed); Serial.printf("pairwait=%u\n", pw); }
        else Serial.println("ERR pairwait 0..12000");
        return;
    }
    if (!strcmp(line, "reset"))  { ESP.restart(); return; }
    if (!strcmp(line, "clearstats")) { RadioLink_ResetStats(); Serial.println("OK"); return; }
    if (!strcmp(line, "scan")) {
        wifi_scan_config_t sc = {};
        sc.scan_type = WIFI_SCAN_TYPE_PASSIVE;
        sc.scan_time.passive = 120;
        esp_err_t se = esp_wifi_scan_start(&sc, true);
        if (se != ESP_OK) { Serial.printf("SCAN ERR %d\n", int(se)); return; }
        uint16_t apn = 0; esp_wifi_scan_get_ap_num(&apn);
        if (apn > 32) apn = 32;
        wifi_ap_record_t *recs = apn ? (wifi_ap_record_t *)malloc(sizeof(wifi_ap_record_t) * apn) : nullptr;
        if (recs) {
            esp_wifi_scan_get_ap_records(&apn, recs);
            Serial.printf("SCAN aps=%u\n", unsigned(apn));
            for (uint16_t k = 0; k < apn; ++k) {
                Serial.printf("  AP ch=%2u sec=%u rssi=%3d bssid=%02X:%02X:%02X:%02X:%02X:%02X ssid=%s\n",
                              unsigned(recs[k].primary), unsigned(recs[k].second), int(recs[k].rssi),
                              recs[k].bssid[0], recs[k].bssid[1], recs[k].bssid[2],
                              recs[k].bssid[3], recs[k].bssid[4], recs[k].bssid[5],
                              (const char *)recs[k].ssid);
            }
            free(recs);
        } else { Serial.printf("SCAN aps=%u\n", unsigned(apn)); }
        esp_wifi_set_channel(g_channel, WIFI_SECOND_CHAN_NONE);
        Serial.println("SCAN_END");
        return;
    }
    if (!strncmp(line, "probe", 5) && (line[5] == 0 || line[5] == ' ')) {
        if (g_role != 0 || !g_paired[1] || !g_paired[2]) {
            Serial.println("ERR probe requires paired G");
            return;
        }
        unsigned count = 250U, gapMs = 10U;
        if (line[5] == ' ') {
            unsigned c = 0, g = 0;
            int n = sscanf(line + 6, "%u %u", &c, &g);
            if (n >= 1 && c >= 1U) count = c > 400U ? 400U : c;
            if (n >= 2 && g >= 4U) gapMs = g > 50U ? 50U : g;
        }
        uint32_t *aJ = (uint32_t *)malloc(sizeof(uint32_t) * count);
        uint32_t *a1 = (uint32_t *)malloc(sizeof(uint32_t) * count);
        uint32_t *a2 = (uint32_t *)malloc(sizeof(uint32_t) * count);
        if (!aJ || !a1 || !a2) { free(aJ); free(a1); free(a2); Serial.println("ERR probe oom"); return; }
        uint32_t tok = 0;
        do { esp_fill_random(&tok, sizeof(tok)); } while (!tok);
        uint32_t mf1_0 = g_macFails[1].load(std::memory_order_relaxed);
        uint32_t mf2_0 = g_macFails[2].load(std::memory_order_relaxed);
        unsigned lost1 = 0, lost2 = 0, gt4 = 0, gt6 = 0, gt10 = 0;
        for (unsigned k = 1; k <= count; ++k) {
            uint32_t t0 = uint32_t(esp_timer_get_time());
            g_probeRspMask.store(0, std::memory_order_relaxed);
            g_probeRttUs[1].store(0, std::memory_order_relaxed);
            g_probeRttUs[2].store(0, std::memory_order_relaxed);
            g_probeSeq.store(k, std::memory_order_relaxed);
            g_probeTok.store(tok, std::memory_order_relaxed);
            g_probeSendMask.store(6U, std::memory_order_release);
            wakeRadio();
            while (g_probeRspMask.load(std::memory_order_acquire) != 6U) {
                if (uint32_t(esp_timer_get_time()) - t0 >= 25000U) break;
                vTaskDelay(1);
            }
            g_probeSendMask.store(0, std::memory_order_release);
            uint32_t rm = g_probeRspMask.load(std::memory_order_acquire);
            uint32_t r1 = (rm & 2U) ? g_probeRttUs[1].load(std::memory_order_relaxed) : 25000U;
            uint32_t r2 = (rm & 4U) ? g_probeRttUs[2].load(std::memory_order_relaxed) : 25000U;
            if (!(rm & 2U)) ++lost1;
            if (!(rm & 4U)) ++lost2;
            uint32_t rj = r1 > r2 ? r1 : r2;
            if (rj > 4000U) ++gt4;
            if (rj > 6000U) ++gt6;
            if (rj > 10000U) ++gt10;
            a1[k - 1] = r1; a2[k - 1] = r2; aJ[k - 1] = rj;
            uint32_t gapUs = gapMs * 1000U;
            while (uint32_t(esp_timer_get_time()) - t0 < gapUs) { vTaskDelay(1); }
        }
        auto sortArr = [](uint32_t *a, unsigned n) {
            for (unsigned i = 1; i < n; ++i) {
                uint32_t v = a[i]; unsigned j = i;
                while (j > 0 && a[j - 1] > v) { a[j] = a[j - 1]; --j; }
                a[j] = v;
            }
        };
        sortArr(aJ, count); sortArr(a1, count); sortArr(a2, count);
        uint32_t mf1 = g_macFails[1].load(std::memory_order_relaxed) - mf1_0;
        uint32_t mf2 = g_macFails[2].load(std::memory_order_relaxed) - mf2_0;
        unsigned i50 = (count * 50U) / 100U; if (i50 >= count) i50 = count - 1U;
        unsigned i95 = (count * 95U) / 100U; if (i95 >= count) i95 = count - 1U;
        unsigned i99 = (count * 99U) / 100U; if (i99 >= count) i99 = count - 1U;
        Serial.printf("PROBE ch=%u pwr=%d rate=%u n=%u gap=%u lost1=%u lost2=%u mf1=%u mf2=%u "
                      "p50=%u p95=%u p99=%u max=%u gt4=%u gt6=%u gt10=%u r1_p99=%u r2_p99=%u\n",
                      unsigned(g_channel), int(g_txPower), unsigned(g_rateId), count, gapMs,
                      lost1, lost2, unsigned(mf1), unsigned(mf2),
                      unsigned(aJ[i50]), unsigned(aJ[i95]), unsigned(aJ[i99]), unsigned(aJ[count - 1U]),
                      gt4, gt6, gt10, unsigned(a1[i99]), unsigned(a2[i99]));
        free(aJ); free(a1); free(a2);
        return;
    }
    if (!strncmp(line, "channel ", 8)) {
        unsigned ch = strtoul(line + 8, nullptr, 10);
        if (ch >= 1 && ch <= 13) {
            g_prefs.putUChar("fc_ch", uint8_t(ch)); g_channel = uint8_t(ch);
            esp_wifi_set_channel(g_channel, WIFI_SECOND_CHAN_NONE);
            for (unsigned i = 0; i < Roles; ++i) {
                if (i != g_role && g_paired[i]) installPeer(i, g_peers[i]);
            }
            applyRate(g_rateId);
            Serial.printf("ch=%u\n", g_channel);
        } else Serial.println("ERR channel 1..13");
        return;
    }
    if (!strncmp(line, "power ", 6)) {
        int pwr = atoi(line + 6);
        if (pwr >= 8 && pwr <= 80) {
            g_prefs.putChar("fc_pwr", int8_t(pwr)); g_txPower = int8_t(pwr);
            esp_wifi_set_max_tx_power(g_txPower);
            Serial.printf("pwr=%d\n", int(g_txPower));
        } else Serial.println("ERR power 8..80");
        return;
    }
    if (!strncmp(line, "rate ", 5)) {
        unsigned r = strtoul(line + 5, nullptr, 10);
        if (r <= 8) {
            g_prefs.putUChar("fc_rate", uint8_t(r)); g_rateId = uint8_t(r);
            applyRate(g_rateId);
            Serial.printf("rate=%u\n", g_rateId);
        } else Serial.println("ERR rate 0..8");
        return;
    }
    if (!strncmp(line, "role ", 5)) {
        for (unsigned i = 0; i < Roles; ++i) if (!strcmp(line + 5, kNames[i])) {
            g_prefs.putUChar("role", uint8_t(i)); Serial.printf("role=%s saved\n", kNames[i]); return;
        }
        Serial.println("ERR role G|P1|P2"); return;
    }
    if (!strncmp(line, "auto ", 5)) {
        unsigned a = strtoul(line + 5, nullptr, 10) ? 1 : 0;
        g_prefs.putUChar("auto", uint8_t(a)); Serial.printf("auto=%u saved\n", a); return;
    }
    if (!strncmp(line, "peer ", 5)) {
        char pn[8] = {}, ms[24] = {}, ks[40] = {};
        if (sscanf(line + 5, "%7s %23s %39s", pn, ms, ks) != 3) {
            Serial.println("ERR peer <G|P1|P2> <MAC> <32-hex-LMK>"); return;
        }
        unsigned idx = Roles;
        for (unsigned i = 0; i < Roles; ++i) if (!strcmp(pn, kNames[i])) idx = i;
        PeerCfg p = {};
        if (idx >= Roles || idx == g_role || !parseHex(ms, p.mac, 6, true) || !parseHex(ks, p.key, 16, false)) {
            Serial.println("ERR bad peer args"); return;
        }
        if (installPeer(idx, p)) {
            g_prefs.putBytes(kNames[idx], &p, sizeof(p));
            Serial.printf("peer %s saved\n", kNames[idx]);
        } else Serial.println("ERR installPeer");
        return;
    }
    Serial.println("cmds: status | stats | clearstats | channel | power | rate | role | peer | auto | reset");
}
} /* namespace */

extern "C" {
uint32_t fc_now_us(void) { return uint32_t(esp_timer_get_time()); }
uint32_t fc_now_ms(void) { return uint32_t(esp_timer_get_time() / 1000ULL); }
/* Clear bit 31: motor_test.c puts boot epoch in generation[63:32] and rejects (session >> 63) != 0. */
uint32_t fc_boot_epoch(void) { uint32_t v; do { esp_fill_random(&v, sizeof(v)); v &= 0x7FFFFFFFU; } while (!v); return v; }
int fc_radio_online(void) { return g_online.load(std::memory_order_acquire) ? 1 : 0; }
unsigned fc_radio_fault_code(void) { return g_fault.load(std::memory_order_acquire); }
void fc_radio_fail(unsigned code) {
    uint32_t expected = 0;
    g_fault.compare_exchange_strong(expected, code ? code : 99U);
    fc_ctrl_wake();
}
int IRAM_ATTR fc_radio_send(unsigned lane, const uint8_t *data, unsigned len, unsigned urgent) {
    if (!g_online.load(std::memory_order_acquire) || g_fault.load(std::memory_order_acquire)) return -1;
    if (!data || !len || len > MaxPayload) return -1;
    switch (lane) {
        case FC_LANE_GP1:
            return enqueueToPeer(g_role == 0 ? 1U : 0U, TAG_GP1, data, len, urgent) ? 1 : 0;
        case FC_LANE_GP2_BOOT:
            return enqueueToPeer(g_role == 0 ? 2U : 0U, TAG_GP2_BOOT, data, len, 1) ? 1 : 0;
        case FC_LANE_GP2_DATA:
            if (g_role == 0) {
                /* PERMIT (0x36, urgent=1) and DRIVE_SHARE (0xBA, 45 B) operate on the current step and
                 * are independent of buffered future-slot refill fragments (0x30..0x33). Let them bypass
                 * immediately without disrupting the pending TAG_GP2_REFILL batch. */
                bool isDrive = (len == DriveBytes && data[0] == 0xBAU);
                if (g_refillFrags && (urgent || isDrive)) {
                    g_refillBypass.fetch_add(1, std::memory_order_relaxed);
                    g_refillDiag.store((g_refillFrags << 16) | (uint32_t(data[0]) << 8) | (len & 0xFFU),
                                       std::memory_order_relaxed);
                    return enqueueToPeer(2U, TAG_GP2_DATA, data, len, 1U) ? 1 : 0;
                }
                if (g_refillFrags || (len == FragBytes && data[0] == 0x30U)) {
                    if (g_refillFrags < 4U) {
                        if (len == FragBytes && data[0] == 0x30U + g_refillFrags && appSealed(data, FragBytes)) {
                            memcpy(g_refillBuf + g_refillFrags * FragBytes, data, FragBytes);
                            ++g_refillFrags;
                            return 1;
                        }
                    } else if (len == QueryBytes && data[0] == 0x34U && appSealed(data, QueryBytes)) {
                        memcpy(g_refillBuf + 4 * FragBytes, data, QueryBytes);
                        if (!enqueueToPeer(2U, TAG_GP2_REFILL, g_refillBuf, BatchBytes, 0)) return 0;
                        g_refillFrags = 0;
                        g_refillBatches.fetch_add(1, std::memory_order_relaxed);
                        return 1;
                    }
                    /* Unexpected non-matching frame while refill fragments are buffered: flush buffered
                     * fragments in exact FIFO order before sending the new frame (no partial drop). */
                    if (uxQueueMessagesWaiting(g_txFreeQ[2]) < g_refillFrags + 1U) return 0;
                    g_refillFlush.fetch_add(1, std::memory_order_relaxed);
                    g_refillDiag.store((g_refillFrags << 16) | (uint32_t(data[0]) << 8) | (len & 0xFFU),
                                       std::memory_order_relaxed);
                    for (unsigned j = 0; j < g_refillFrags; ++j) {
                        (void)enqueueToPeer(2U, TAG_GP2_DATA, g_refillBuf + j * FragBytes, FragBytes, 0);
                    }
                    g_refillFrags = 0;
                    if (len == FragBytes && data[0] == 0x30U && appSealed(data, FragBytes)) {
                        memcpy(g_refillBuf, data, FragBytes);
                        g_refillFrags = 1;
                        return 1;
                    }
                    return enqueueToPeer(2U, TAG_GP2_DATA, data, len, urgent) ? 1 : 0;
                }
                return enqueueToPeer(2U, TAG_GP2_DATA, data, len, (urgent || isDrive) ? 1U : 0U) ? 1 : 0;
            }
            return enqueueToPeer(0U, TAG_GP2_DATA, data, len, urgent) ? 1 : 0;
        case FC_LANE_P1P2:
            if (g_role != 1 && g_role != 2) return -1;
            return enqueueToPeer(3U - g_role, TAG_P1P2, data, len, (len < 200U || data[0] == 0x02U) ? 1U : 0U) ? 1 : 0;
        default: return -1;
    }
}
void fc_radio_flush(unsigned lane) {
    if (lane >= FC_LANE_COUNT || !g_laneRxQ[lane]) return;
    if (g_role == 0 && (lane == FC_LANE_GP2_BOOT || lane == FC_LANE_GP2_DATA)) {
        g_refillFrags = 0;
    }
    uint8_t slot;
    while (xQueueReceive(g_laneRxQ[lane], &slot, 0) == pdTRUE) {
        xQueueSend(g_laneRxFreeQ[lane], &slot, 0);
    }
}
int IRAM_ATTR fc_radio_recv(unsigned lane, uint8_t *out, unsigned cap, unsigned *out_len) {
    if (lane >= FC_LANE_COUNT || !out || !out_len || g_fault.load(std::memory_order_acquire)) return -1;
    uint8_t slot;
    if (xQueueReceive(g_laneRxQ[lane], &slot, 0) != pdTRUE) return 0;
    const LaneMsg &m = g_laneRxPool[lane][slot];
    unsigned len = m.len;
    if (len > cap) { xQueueSend(g_laneRxFreeQ[lane], &slot, 0); fc_radio_fail(97); return -1; }
    memcpy(out, m.data, len);
    xQueueSend(g_laneRxFreeQ[lane], &slot, 0);
    *out_len = len;
    return 1;
}
} /* extern "C" */

void RadioLink_Begin(unsigned expected_role, uint32_t wire_profile) {
    g_wireProfile = wire_profile;
    if (!g_prefs.begin("boardwifi")) { fc_radio_fail(80); return; }
    g_role = g_prefs.getUChar("role", Unassigned);
    if (g_role != expected_role) { Serial.printf("Role mismatch NVS=%u exp=%u\n", g_role, expected_role); fc_radio_fail(81); return; }
    g_auto    = g_prefs.getUChar("auto", 0) != 0;
    g_channel = g_prefs.getUChar("fc_ch", FC_WIFI_CHANNEL);
    g_txPower = g_prefs.getChar("fc_pwr", FC_WIFI_TX_POWER);
    g_rateId  = g_prefs.getUChar("fc_rate", FC_WIFI_RATE_ID);
    g_rxFreeQ = xQueueCreate(RxPoolSlots, sizeof(uint8_t));
    g_rxInQ   = xQueueCreate(RxPoolSlots, sizeof(uint8_t));
    if (!g_rxFreeQ || !g_rxInQ) { fc_radio_fail(82); return; }
    for (uint8_t i = 0; i < RxPoolSlots; ++i) xQueueSend(g_rxFreeQ, &i, 0);
    for (unsigned l = 0; l < FC_LANE_COUNT; ++l) {
        g_laneRxFreeQ[l] = xQueueCreate(LaneQueueDepth, sizeof(uint8_t));
        g_laneRxQ[l]     = xQueueCreate(LaneQueueDepth, sizeof(uint8_t));
        if (!g_laneRxFreeQ[l] || !g_laneRxQ[l]) { fc_radio_fail(82); return; }
        for (uint8_t s = 0; s < LaneQueueDepth; ++s) xQueueSend(g_laneRxFreeQ[l], &s, 0);
    }
    for (unsigned p = 0; p < Roles; ++p) {
        g_txFreeQ[p] = xQueueCreate(TxSlotsPerPeer, sizeof(uint8_t));
        g_txOutQ[p]  = xQueueCreate(TxSlotsPerPeer, sizeof(uint8_t));
        if (!g_txFreeQ[p] || !g_txOutQ[p]) { fc_radio_fail(82); return; }
        for (uint8_t s = 0; s < TxSlotsPerPeer; ++s) xQueueSend(g_txFreeQ[p], &s, 0);
    }
#if ESP_IDF_VERSION_MAJOR >= 5
    if (g_prefs.getBytesLength("station") == 6) {
        uint8_t mac[6];
        if (g_prefs.getBytes("station", mac, 6) == 6 && (mac[0] & 3U) == 2U)
            esp_iface_mac_addr_set(mac, ESP_MAC_WIFI_STA);
    }
#endif
    WiFi.persistent(false);
    if (!WiFi.mode(WIFI_STA) || esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK) {
        fc_radio_fail(83); return;
    }
    (void)esp_wifi_set_country_code("CN", true);
    (void)esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    (void)esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    if (esp_wifi_set_channel(g_channel, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
        esp_wifi_set_max_tx_power(g_txPower) != ESP_OK || esp_now_init() != ESP_OK) {
        fc_radio_fail(83); return;
    }
    if (esp_now_set_pmk(BenchPmk) != ESP_OK || esp_now_register_recv_cb(onRecv) != ESP_OK ||
        esp_now_register_send_cb(onSent) != ESP_OK) {
        fc_radio_fail(84); return;
    }
    for (unsigned i = 0; i < Roles; ++i) {
        if (i == g_role) continue;
        PeerCfg peer;
        if (g_prefs.getBytesLength(kNames[i]) == sizeof(peer) &&
            g_prefs.getBytes(kNames[i], &peer, sizeof(peer)) == sizeof(peer)) {
            installPeer(i, peer);
        }
    }
    applyRate(g_rateId);
    do { esp_fill_random(&g_myTicket, sizeof(g_myTicket)); } while (!g_myTicket);
    g_heardMask.store(1U << g_role); g_readyMask.store(0); g_radioInit = true;
    printStatus();
}
bool RadioLink_StartTask(void) {
    if (!g_radioInit || !RadioLink_PairedReady()) return false;
    return xTaskCreatePinnedToCore(radioTaskFn, "fc-radio", 6144, nullptr, 20, &g_radioTask, 1) == pdPASS;
}
void RadioLink_PollCli(void) {
    static char line[128]; static unsigned pos = 0;
    while (Serial.available() > 0) {
        int c = Serial.read();
        if (c == '\r' || c == '\n') { if (pos) { line[pos] = 0; handleCli(line); pos = 0; } }
        else if (pos + 1 < sizeof(line)) line[pos++] = char(c);
    }
}
void RadioLink_GetStats(FcRadioStats *out) {
    if (!out) return; memset(out, 0, sizeof(*out));
    for (unsigned i = 0; i < Roles; ++i) {
        out->tx_frames[i] = g_txFrames[i].load(); out->rx_frames[i] = g_rxFrames[i].load();
        out->retries[i] = g_retries[i].load(); out->mac_fail[i] = g_macFails[i].load();
        out->dup_rx[i] = g_dupRx[i].load(); out->gap_rx[i] = g_gapRx[i].load();
        out->ack_only[i] = g_ackOnly[i].load(); out->ack_carried[i] = g_ackCarried[i].load();
        out->queue_drop[i] = g_qDrop[i].load(); out->mac_max_us[i] = g_macMaxUs[i].load();
        out->ack_max_us[i] = g_ackMaxUs[i].load(); out->queue_max_us[i] = g_qMaxUs[i].load();
        out->dispatch_max_us[i] = g_dispMaxUs[i].load();
    }
    out->refill_batches = g_refillBatches.load(); out->bundles = g_bundles.load();
    out->session_id = g_sessionId.load(); out->online = g_online.load() ? 1U : 0U;
    out->fault = g_fault.load(); out->channel = g_channel; out->tx_power = uint32_t(uint8_t(g_txPower));
    out->rate_id = g_rateId; out->heard_mask = g_heardMask.load(); out->ready_mask = g_readyMask.load();
}
void RadioLink_ResetStats(void) {
    for (unsigned i = 0; i < Roles; ++i) {
        g_txFrames[i] = g_rxFrames[i] = g_retries[i] = g_macFails[i] = 0;
        g_dupRx[i] = g_gapRx[i] = g_ackOnly[i] = g_ackCarried[i] = g_qDrop[i] = 0;
        g_macMaxUs[i] = g_ackMaxUs[i] = g_qMaxUs[i] = g_dispMaxUs[i] = 0;
    }
    g_refillBatches = g_bundles = 0; g_p2Pairs = 0; g_refillBypass = 0; g_refillFlush = 0; g_refillDiag = 0; g_traceIdx.store(0);
}
unsigned RadioLink_Role(void) { return g_role; }
bool RadioLink_PairedReady(void) {
    return g_role < Roles && g_paired[(g_role + 1) % Roles] && g_paired[(g_role + 2) % Roles];
}
