#include "sdk.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <map>
#include <vector>

using Mac = std::array<uint8_t, 6>;
using Bytes = std::vector<uint8_t>;

struct Queue {
    unsigned depth;
    size_t itemSize;
    std::deque<Bytes> items;
};
struct Node {
    Mac mac;
    uint8_t channel = 0;
    Receive callback = nullptr;
    std::map<Mac, esp_now_peer_info_t> peers;
    std::map<std::string, Bytes> saved;
    std::string input, console;
};
struct Packet {
    unsigned source, target;
    Bytes bytes;
};

Node nodes[3];
Node *current = nullptr;
uint32_t clockUs = 0;
std::deque<Packet> outgoing;
std::vector<Queue *> queues;
size_t queueBytes = 0;
void (*onWait)() = nullptr;
void (*duringSend)() = nullptr;
SerialModel Serial;
WifiModel WiFi;

static Mac macOf(const uint8_t *bytes) {
    Mac mac;
    std::copy_n(bytes, mac.size(), mac.begin());
    return mac;
}

void SerialModel::print(const char *text) { current->console += text; }
void SerialModel::println(const char *text) { print(text); print("\n"); }
void SerialModel::printf(const char *format, ...) {
    char output[160];
    va_list args;
    va_start(args, format);
    std::vsnprintf(output, sizeof(output), format, args);
    va_end(args);
    print(output);
}
int SerialModel::available() { return static_cast<int>(current->input.size()); }
int SerialModel::read() {
    const char next = current->input.front();
    current->input.erase(0, 1);
    return next;
}
bool WifiModel::mode(int value) { return value == WIFI_STA; }
std::string WifiModel::macAddress() {
    char text[18];
    const auto &m = current->mac;
    std::snprintf(text, sizeof(text), "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
    return text;
}
bool Preferences::begin(const char *) { return true; }
uint8_t Preferences::getUChar(const char *key, uint8_t fallback) {
    uint8_t value;
    return getBytes(key, &value, 1) == 1 ? value : fallback;
}
size_t Preferences::putUChar(const char *key, uint8_t value) { return putBytes(key, &value, 1); }
size_t Preferences::getBytesLength(const char *key) {
    const auto it = current->saved.find(key);
    return it == current->saved.end() ? 0 : it->second.size();
}
size_t Preferences::getBytes(const char *key, void *bytes, size_t length) {
    if (getBytesLength(key) != length) return 0;
    memcpy(bytes, current->saved.at(key).data(), length);
    return length;
}
size_t Preferences::putBytes(const char *key, const void *bytes, size_t length) {
    const auto *begin = static_cast<const uint8_t *>(bytes);
    current->saved[key] = Bytes(begin, begin + length);
    return length;
}

uint32_t micros() { return clockUs; }
void delay(unsigned) { assert(false && "running radio must wake on queue input"); }
const char *esp_err_to_name(int) { return "MODEL_ERROR"; }
QueueHandle_t xQueueCreate(unsigned depth, size_t itemSize) {
    auto *queue = new Queue{depth, itemSize, {}};
    queues.push_back(queue);
    return queue;
}
int xQueueSend(QueueHandle_t handle, const void *data, unsigned) {
    auto &queue = *static_cast<Queue *>(handle);
    if (queue.items.size() == queue.depth) return 0;
    const auto *bytes = static_cast<const uint8_t *>(data);
    queue.items.emplace_back(bytes, bytes + queue.itemSize);
    queueBytes += queue.itemSize;
    return pdTRUE;
}
int xQueueReceive(QueueHandle_t handle, void *data, unsigned wait) {
    auto &queue = *static_cast<Queue *>(handle);
    if (queue.items.empty() && wait && onWait) {
        auto wake = onWait;
        onWait = nullptr;
        wake();
    }
    if (queue.items.empty()) return 0;
    memcpy(data, queue.items.front().data(), queue.itemSize);
    queueBytes += queue.itemSize;
    queue.items.pop_front();
    return pdTRUE;
}
esp_err_t esp_wifi_get_mac(int, uint8_t *out) { memcpy(out, current->mac.data(), 6); return ESP_OK; }
esp_err_t esp_wifi_set_ps(int) { return ESP_OK; }
esp_err_t esp_wifi_set_channel(uint8_t channel, int) { current->channel = channel; return ESP_OK; }
esp_err_t esp_wifi_get_channel(uint8_t *primary,wifi_second_chan_t *secondary) {
    *primary=current->channel; *secondary=WIFI_SECOND_CHAN_NONE; return ESP_OK;
}
esp_err_t esp_now_init() { return ESP_OK; }
esp_err_t esp_now_set_peer_rate_config(const uint8_t *mac,esp_now_rate_config_t *cfg) {
    return current->peers.count(macOf(mac)) && cfg->phymode==WIFI_PHY_MODE_11G && cfg->rate==WIFI_PHY_RATE_24M ? ESP_OK : -1;
}
esp_err_t esp_now_deinit() { return ESP_OK; }
esp_err_t esp_now_set_pmk(const uint8_t *) { return ESP_OK; }
esp_err_t esp_now_register_recv_cb(Receive callback) { current->callback = callback; return ESP_OK; }
esp_err_t esp_now_get_version(uint32_t *version) { *version = 2; return ESP_OK; }
bool esp_now_is_peer_exist(const uint8_t *mac) { return current->peers.count(macOf(mac)) != 0; }
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *peer) {
    current->peers[macOf(peer->peer_addr)] = *peer;
    return ESP_OK;
}
esp_err_t esp_now_mod_peer(const esp_now_peer_info_t *peer) { return esp_now_add_peer(peer); }
esp_err_t esp_now_del_peer(const uint8_t *mac) { current->peers.erase(macOf(mac)); return ESP_OK; }
esp_err_t esp_now_send(const uint8_t *mac, const uint8_t *bytes, size_t size) {
    if (duringSend) {
        auto inject = duringSend;
        duringSend = nullptr;
        inject();
    }
    const auto to = macOf(mac);
    if (!current->peers.count(to)) return -1;
    for (unsigned i = 0; i < 3; ++i) {
        if (nodes[i].mac == to) {
            outgoing.push_back({static_cast<unsigned>(current - nodes), i, Bytes(bytes, bytes + size)});
            return ESP_OK;
        }
    }
    return -1;
}
void esp_fill_random(void *bytes, size_t size) { memset(bytes, current->mac.back(), size); }

void BeginG(); void BeginP1(); void BeginP2();
void PollG(); void PollP1(); void PollP2();
constexpr void (*begin[])() = {BeginG, BeginP1, BeginP2};
constexpr void (*poll[])() = {PollG, PollP1, PollP2};
const char *const roles[] = {"G", "P1", "P2"};

static void tick(unsigned board) {
    current = &nodes[board];
    poll[board]();
}

static void command(unsigned board, const std::string &text) {
    nodes[board].input += text + "\n";
    tick(board);
}

static Packet takePacket() {
    assert(!outgoing.empty());
    Packet packet = outgoing.front();
    outgoing.pop_front();
    return packet;
}

static void arrive(const Packet &packet, bool authenticate = true) {
    const Node &sender = nodes[packet.source];
    auto &receiver = nodes[packet.target];
    if (authenticate) {
        const auto &txPeer = sender.peers.at(receiver.mac);
        const auto &rxPeer = receiver.peers.at(sender.mac);
        if (sender.channel != receiver.channel || !txPeer.encrypt || !rxPeer.encrypt ||
            memcmp(txPeer.lmk, rxPeer.lmk, ESP_NOW_KEY_LEN) != 0) return;
    }
    current = &receiver;
    esp_now_recv_info_t info = {sender.mac.data(),receiver.mac.data()};
    receiver.callback(&info, packet.bytes.data(), static_cast<int>(packet.bytes.size()));
}

static void setupNodes() {
    std::string macs[3];
    for (unsigned i = 0; i < 3; ++i) {
        current = &nodes[i];
        current->mac = {2, 0, 0, 0, 0, static_cast<uint8_t>(i + 1)};
        macs[i] = WiFi.macAddress();
        begin[i]();
        command(i, std::string("role ") + roles[i]);
        assert(current->channel == 6 && current->callback && current->saved.count("role"));
    }
    for (unsigned local = 0; local < 3; ++local) {
        for (unsigned remote = 0; remote < 3; ++remote) {
            if (local == remote) continue;
            const std::string key(32, static_cast<char>('1' + local + remote));
            command(local, std::string("peer ") + roles[remote] + " " + macs[remote] + " " + key);
            assert(nodes[local].peers.count(nodes[remote].mac));
            assert(nodes[local].saved.count(roles[remote]));
        }
    }
}

static Packet sendPing(unsigned a, unsigned b, unsigned size) {
    nodes[a].console.clear();
    command(a, std::string("ping ") + roles[b] + " " + std::to_string(size));
    Packet ping = takePacket();
    assert(ping.source == a && ping.target == b && ping.bytes.size() == size);
    return ping;
}

static Packet replyTo(const Packet &ping) {
    clockUs += 175;
    arrive(ping);
    tick(ping.target);
    Packet reply = takePacket();
    assert(reply.source == ping.target && reply.target == ping.source && reply.bytes.size() == ping.bytes.size());
    return reply;
}

static void checkPairs() {
    // Cross the 32-bit micros() rollover during the first exchange.
    clockUs = UINT32_MAX - 100U;
    for (unsigned a = 0; a < 3; ++a) {
        for (unsigned b = 0; b < 3; ++b) {
            if (a == b) continue;
            for (unsigned size : {64U, 759U, 1470U}) {
                const auto pong = replyTo(sendPing(a, b, size));
                clockUs += 200;
                arrive(pong);
                tick(a);
                const std::string line = std::string("PONG ") + roles[b] + " " + std::to_string(size) + " bytes rtt=375 us\n";
                assert(nodes[a].console == line);
                arrive(pong);
                tick(a);
                assert(nodes[a].console == line && outgoing.empty());
            }
        }
    }
    puts("18 encrypted-model exchanges: six directions, 64/759/1470 bytes, duplicate reply and timer rollover passed");
}

static void checkFaults() {
    // Queue a valid reply before deadline and consume it after the deadline.
    uint32_t start = clockUs;
    auto reply = replyTo(sendPing(0, 1, 759));
    clockUs = start + 999999U;
    arrive(reply);
    clockUs = start + 1000010U;
    tick(0);
    assert(nodes[0].console == "PONG P1 759 bytes rtt=999999 us\n");

    start = clockUs;
    auto ping = sendPing(0, 1, 759);
    auto corrupt = ping;
    corrupt.bytes.back() ^= 1U;
    arrive(corrupt);
    auto shortPacket = ping;
    shortPacket.bytes.resize(7);
    arrive(shortPacket);
    tick(1);
    assert(outgoing.empty());
    const auto late = replyTo(ping);
    auto stale = reply;
    arrive(stale);
    auto wrongMac = late;
    wrongMac.source = 2;
    arrive(wrongMac, false);
    tick(0);
    assert(nodes[0].console.empty());
    clockUs = start + 1000000U;
    arrive(late);
    tick(0);
    assert(nodes[0].console == "Timeout: P1\n");

    const auto lost = sendPing(1, 2, 64);
    /* Inject the radio-level key mismatch and verify the application still times out. */
    auto &receiverKey = nodes[2].peers.at(nodes[1].mac).lmk;
    receiverKey[0] ^= 1U;
    arrive(lost);
    receiverKey[0] ^= 1U;
    tick(2);
    assert(outgoing.empty());
    clockUs += 1000001U;
    tick(1);
    assert(nodes[1].console == "Timeout: P2\n");
    command(2, "ping G 1471");
    assert(nodes[2].console.find("8..1470") != std::string::npos && outgoing.empty());
    puts("Fault cases: invalid length, corrupt body, wrong MAC/key, stale packet, loss and exact deadline passed");
}

static void checkBurst() {
    static Packet ping;
    ping = sendPing(0, 1, 1470);
    const auto original = ping.bytes;
    const size_t before = queueBytes;
    onWait = [] { arrive(ping); };
    tick(1);
    assert(!onWait && queueBytes - before == 4); // Two sends and two receives of one index.
    const auto reply = takePacket();
    arrive(reply);
    tick(0);
    assert(nodes[0].console.find("PONG P1 1470") != std::string::npos);

    // Reuse the SDK's source bytes immediately. Inject a full burst while
    // esp_now_send still owns a reference to the first reply.
    arrive(ping);
    duringSend = [] {
        for (unsigned n : {8U, 64U, 759U, 1470U, 32U}) {
            ping.bytes.resize(n);
            for (unsigned i = 8; i < n; ++i) ping.bytes[i] = static_cast<uint8_t>(i ^ ping.bytes[4]);
            arrive(ping);
        }
        ping.bytes.clear();
    };
    tick(1);
    assert(outgoing.size() == 4); // Poll budget keeps serial and timeout handling live.
    assert(takePacket().bytes == reply.bytes);
    tick(1);
    for (unsigned n : {8U, 64U, 759U, 1470U}) assert(takePacket().bytes.size() == n);
    assert(outgoing.empty());

    // Also fill the incoming queue with no consumer active. Its rejected
    // fifth slot must be returned on every overflow.
    ping.bytes = original;
    for (unsigned round = 0; round < 32; ++round) {
        for (unsigned i = 0; i < 5; ++i) arrive(ping);
        tick(1);
        for (unsigned i = 0; i < 4; ++i) assert(takePacket().bytes == reply.bytes);
        assert(outgoing.empty());
    }
    command(1, "status");
    assert(nodes[1].console.find("rx_queue_drops=33\n") != std::string::npos);
    assert(replyTo(ping).bytes == reply.bytes);
    for (const auto *q : queues) {
        assert(q->itemSize == 1);
        if (q->depth == 4) {
            assert(q->items.empty());
        } else {
            assert(q->depth == 5 && q->items.size() == 5);
            unsigned mask = 0;
            for (const auto &item : q->items) {
                assert(item.front() < 5);
                mask |= 1U << item.front();
            }
            assert(mask == 31U);
        }
    }
    puts("Queue wake, 4 copied index bytes, concurrent burst, 33 counted drops and recovery passed");
}

bool SpiG(uint8_t*,const uint8_t*,size_t);
bool SpiP1(uint8_t*,const uint8_t*,size_t);
bool SpiP2(uint8_t*,const uint8_t*,size_t);
extern "C" void bench_begin() {
    setupNodes();
}
extern "C" void bench_launch(unsigned i) {
    command(i,"bridge 1234abcd");
    assert(nodes[i].console.find("rate=24M fault=0")!=std::string::npos);
}
extern "C" void bench_poll(uint32_t now) {
    clockUs=now;
    for (unsigned i=0;i<3;++i) tick(i);
}
extern "C" void bench_spi(unsigned i,uint8_t *tx,const uint8_t *rx) {
    current=&nodes[i];
    auto fn=i==0?SpiG:i==1?SpiP1:SpiP2;
    if (!fn(tx,rx,512)) memset(tx,0,64); // waiting in the initial echo diagnostic
}
extern "C" int bench_take(uint8_t *out) {
    if (outgoing.empty()) return 0;
    auto p=takePacket();
    out[0]=p.source; out[1]=p.target;
    memcpy(out+2,p.bytes.data(),p.bytes.size());
    return static_cast<int>(p.bytes.size()+2);
}
extern "C" void bench_arrive(const uint8_t *p,unsigned n) {
    arrive({p[0],p[1],Bytes(p+2,p+n)});
}
extern "C" const char *bench_status(unsigned i) {
    nodes[i].console.clear(); command(i,"status"); return nodes[i].console.c_str();
}
extern "C" const char *bench_command(unsigned i,const char *line) {
    nodes[i].console.clear();
    command(i,line);
    for (unsigned step=0;step<6;++step) {
        clockUs+=50;
        while (!outgoing.empty()) arrive(takePacket());
        bench_poll(clockUs);
    }
    return nodes[i].console.c_str();
}

int main() {
    setupNodes();
    checkPairs();
    checkFaults();
    checkBurst();
    nodes[0].channel=11;
    assert(strstr(bench_command(0,"bridge 1234abcd"),"wrong Wi-Fi channel"));
    assert(strstr(bench_status(0),"channel=11 "));
    for (auto *q : queues) delete q;
    return 0;
}
