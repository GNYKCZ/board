#include "RadioProbe.h"
#if IP570_HYBRID && !HYBRID_UDP
#define HTRACE 1
#define HYBRID_REPLICA 1
#include <mbedtls/hkdf.h>
#include <mbedtls/platform_util.h>
#include <mbedtls/gcm.h>
#endif
#include "BenchLink.h"
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#if HYBRID_UDP
#include <mbedtls/hkdf.h>
#include <mbedtls/platform_util.h>
#include "hybrid_wlan.h"
#endif
#if WIFI_AIR_LAB || HYBRID_UDP
#include <lwip/sockets.h>
#include <mbedtls/gcm.h>
#endif
#include <atomic>
#include "esp_idf_version.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_wifi.h"
#ifndef BOARDWIFI_RADIO_MODEL
#include "BenchPmk.h"
#if WIFI_IRQ
#include "esp_timer.h"
#define RADIO_TASK_IRQ 1
#endif
#endif
static_assert(sizeof(BenchPmk) == ESP_NOW_KEY_LEN, "Invalid bench PMK length");
#if ESP_IDF_VERSION_MAJOR >= 5
#include "esp_mac.h"
#include "esp_system.h"
#endif

namespace {
#if WIFI_AIR5
#if !WIFI_IRQ || WIFI_AIR_LAB
#error Air5 is a separate IRQ bridge build
#endif
constexpr uint8_t Channel=5;
static void airRate(esp_now_rate_config_t &cfg) {
  cfg.phymode=WIFI_PHY_MODE_HT20;
  cfg.rate=WIFI_PHY_RATE_MCS7_LGI;
}
static std::atomic<unsigned> failedFrame[3], activeFrame;
#elif WIFI_PACED
constexpr uint8_t Channel = 4;
#else
constexpr uint8_t Channel = 6;
#endif
constexpr uint8_t Roles = 3;
constexpr uint8_t Unassigned = 255;
constexpr uint8_t Signature = 0xd1;
constexpr uint8_t Ping = 1;
constexpr uint8_t Pong = 2;
constexpr unsigned Header = 8;
constexpr unsigned QueueDepth = 4;
constexpr uint32_t TimeoutUs = 1000000UL;
#ifdef ESP_NOW_MAX_DATA_LEN_V2
constexpr unsigned Capacity = ESP_NOW_MAX_DATA_LEN_V2;
#else
constexpr unsigned Capacity = ESP_NOW_MAX_DATA_LEN;
#endif

struct Peer {
  uint8_t mac[6];
  uint8_t key[ESP_NOW_KEY_LEN];
};

struct Datagram {
#if WIFI_AIR_LAB || HTRACE
  uint32_t rxTime;
#endif
  uint32_t receivedAt;
  uint8_t mac[6];
  uint16_t size;
  uint8_t bytes[Capacity];
};

const char *const names[Roles] = {"G", "P1", "P2"};
Preferences preferences;
// Four queued packets plus one that the consumer may still be using.
constexpr unsigned Slots = QueueDepth + 1;
static_assert(Slots <= 255, "Queue indices must fit in a byte");
Datagram packets[Slots];
QueueHandle_t incoming, available;
std::atomic<uint32_t> dropped{0};
uint8_t role = Unassigned;
Peer peers[Roles] = {};
bool paired[Roles] = {};
bool running = false;
uint32_t sequence = 0;
uint8_t outstanding = Unassigned;
uint16_t outstandingSize = 0;
uint32_t sentAt = 0;

uint8_t roleOf(const char *name) {
  if (name) {
    for (uint8_t i = 0; i < Roles; ++i) {
      if (strcmp(name, names[i]) == 0) return i;
    }
  }
  return Unassigned;
}

int hexNibble(char value) {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'A' && value <= 'F') return value - 'A' + 10;
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  return -1;
}

bool hexBytes(const char *text, uint8_t *out, size_t length, bool mac) {
  if (!text || strlen(text) != length * 2 + (mac ? length - 1 : 0)) return false;
  for (size_t i = 0; i < length; ++i) {
    const int hi = hexNibble(*text++), lo = hexNibble(*text++);
    if (hi < 0 || lo < 0) return false;
    out[i] = (hi << 4) | lo;
    if (mac && i + 1 < length && *text++ != ':') return false;
  }
  return true;
}

bool installPeer(uint8_t index, const Peer &peer) {
  esp_now_peer_info_t info = {};
  memcpy(info.peer_addr, peer.mac, sizeof(peer.mac));
  memcpy(info.lmk, peer.key, sizeof(peer.key));
  info.channel = Channel;
  info.ifidx = WIFI_IF_STA;
  info.encrypt = true;
  const esp_err_t result = esp_now_is_peer_exist(info.peer_addr) ? esp_now_mod_peer(&info) : esp_now_add_peer(&info);
  if (result != ESP_OK) {
    Serial.printf("peer %s: %s\n", names[index], esp_err_to_name(result));
    return false;
  }
  if (paired[index] && memcmp(peers[index].mac, peer.mac, sizeof(peer.mac)) != 0) {
    esp_now_del_peer(peers[index].mac);
  }
  peers[index] = peer;
  paired[index] = true;
  return true;
}

void savePeer(uint8_t index, const Peer &peer) {
  uint8_t ownMac[6];
  if (esp_wifi_get_mac(WIFI_IF_STA, ownMac) != ESP_OK || memcmp(peer.mac, ownMac, sizeof(ownMac)) == 0 ||
      (peer.mac[0] & 1U)) {
    Serial.println("Expected the other board's station MAC");
    return;
  }
  for (uint8_t i = 0; i < Roles; ++i) {
    if (i != index && paired[i] && memcmp(peers[i].mac, peer.mac, sizeof(peer.mac)) == 0) {
      Serial.println("MAC already belongs to another role");
      return;
    }
  }
  if (installPeer(index, peer)) {
    if (preferences.putBytes(names[index], &peer, sizeof(peer)) == sizeof(peer)) {
      Serial.printf("Stored encrypted peer %s\n", names[index]);
    } else {
      Serial.printf("Peer %s active for this boot; NVS write failed\n", names[index]);
    }
  }
}

#if RADIO_TASK_IRQ
// ESP-NOW callbacks are task context. No wake tokens compete with RX slots.
std::atomic<TaskHandle_t> radioOwner{nullptr};
esp_timer_handle_t radioTimer=nullptr;
QueueHandle_t commands=nullptr;
static void notifyRadio() {
  TaskHandle_t owner=radioOwner.load();
  if (owner) xTaskNotifyGive(owner);
}
#endif
#if WIFI_AIR_LAB
#include "AirTrace.h"
unsigned radioChannel();
void enqueue(const uint8_t*,const uint8_t*,int,uint32_t);
#include "AirUdp.h"
static unsigned airHold, airRetry, airPolicy;
struct AirTiming { unsigned mac,op,queue,qop; };
static AirTiming *airTimes;
static std::atomic<unsigned> airFlightRow[Roles],airFlightOp[Roles],airStarted[Roles],airBusy{0};
static bool airParallel() { return (airPolicy & (role==0?16:32))!=0; }
static std::atomic<unsigned> airPhy[Roles], airFailedSeq[Roles], airSeq[Roles];
#endif
#if HYBRID_UDP
void enqueue(const uint8_t*,const uint8_t*,int,uint32_t);
#endif
#include "BenchRadio.h"
#include "AutoSession.h"
#if WIFI_AIR_LAB
#include "AirLab.h"
#endif

#if ESP_IDF_VERSION_MAJOR >= 5
// One USB visit per module. The wizard chooses one locally administered
// prefix for this bench and appends a different final byte for each role.
void benchConfig(char *args, bool verify) {
  uint8_t target=roleOf(strtok_r(nullptr," \t",&args));
  uint8_t address[6]={};
  if (target>=Roles || !hexBytes(strtok_r(nullptr," \t",&args),address,5,false) ||
      (address[0]&3)!=2 || !running || benchFault.load()) return;
  Peer wanted[Roles]={};
  for (unsigned i=0;i<Roles;++i) if (i!=target) {
    memcpy(wanted[i].mac,address,5);
    wanted[i].mac[5]=i+1;
    if (!hexBytes(strtok_r(nullptr," \t",&args),wanted[i].key,16,false)) return;
  }
  if (strtok_r(nullptr," \t",&args)) return;
  address[5]=target+1;
  if (verify) {
    uint8_t actual[6];
    if (role!=target || !automatic || esp_wifi_get_mac(WIFI_IF_STA,actual)!=ESP_OK ||
        memcmp(actual,address,6)) return;
    for (unsigned i=0;i<Roles;++i) if (i!=target &&
        (!paired[i] || memcmp(&wanted[i],&peers[i],sizeof(Peer)))) return;
    Serial.printf("Verified bench %s\n",names[target]);
    return;
  }
  if (bridging.load() || preferences.putUChar("auto",0)!=1) return;
  automatic=false;
  for (unsigned i=0;i<Roles;++i) if (i!=target &&
      preferences.putBytes(names[i],&wanted[i],sizeof(Peer))!=sizeof(Peer)) return;
  if (preferences.putBytes("station",address,6)!=6 ||
      preferences.putUChar("role",target)!=1 || preferences.putUChar("auto",1)!=1) return;
  Serial.printf("Saved bench %s\n",names[target]);
}
#endif

void enqueue(const uint8_t *mac, const uint8_t *bytes, int size, uint32_t rxTime=0) {
  if (!mac || !bytes || size < static_cast<int>(Header) || size > static_cast<int>(Capacity)) return;
  const uint32_t receivedAt = micros();
  uint8_t slot;
  if (xQueueReceive(available, &slot, 0) != pdTRUE) {
    dropped.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  Datagram &packet = packets[slot];
  packet.receivedAt = receivedAt;
#if WIFI_AIR_LAB || HTRACE
  packet.rxTime=rxTime;
#else
  (void)rxTime;
#endif
  memcpy(packet.mac, mac, sizeof(packet.mac));
  packet.size = size;
  memcpy(packet.bytes, bytes, size);
  if (xQueueSend(incoming, &slot, 0) != pdTRUE) {
    xQueueSend(available, &slot, 0);
    dropped.fetch_add(1, std::memory_order_relaxed);
  }
#if RADIO_TASK_IRQ
  else notifyRadio();
#endif
}

#if ESP_IDF_VERSION_MAJOR >= 5
void onReceive(const esp_now_recv_info_t *info, const uint8_t *bytes, int size) {
#if JOIN_STATS
  if (info && observing.load()) {
    unsigned i=observedIndex(info->src_addr);
    if (i<Roles) {
      if (info->rx_ctrl) lastRssi[i].store(info->rx_ctrl->rssi);
      if (!bridging.load()) ++rawRx[i];
    } else ++otherRx;
  }
#endif
  if (info && info->des_addr && !(info->des_addr[0]&1U)) enqueue(info->src_addr, bytes, size
#if WIFI_AIR_LAB || HTRACE
      ,info->rx_ctrl?info->rx_ctrl->timestamp:0
#endif
  );
}
#else
void onReceive(const uint8_t *mac, const uint8_t *bytes, int size) {
  enqueue(mac, bytes, size);
}
#endif

unsigned radioChannel() {
  uint8_t primary=0;
  wifi_second_chan_t secondary=WIFI_SECOND_CHAN_NONE;
  return esp_wifi_get_channel(&primary,&secondary)==ESP_OK ? primary : 0;
}

void status() {
#if WIFI_PACED
  Serial.println("paced=1");
#if WIFI_AIR5
  Serial.println("air5=1");
#endif
#if WIFI_BURST
#if WIFI_IRQ
  Serial.println("transport_version=4");
#else
  Serial.println("transport_version=3");
#endif
#endif
#endif
#if WIFI_AIR_LAB
  Serial.println("air_lab=1 spi=off rev=11");
#endif
  startupStatus();
  benchStatus();
  Serial.printf("auto_next_boot=%u\n",preferences.getUChar("auto",0)?1U:0U);
#if WIFI_AIR_LAB
  if (udpFd>=0) Serial.println("transport=lab UDP");
  else
#endif
#if HYBRID_UDP
  Serial.println("transport=Hybrid UDP");
#else
  Serial.println("transport=ESP-NOW direct (no AP/SSID)");
#endif
  uint32_t version = 0;
#if !HYBRID_UDP
  if (running) esp_now_get_version(&version);
#endif
  Serial.printf("role=%s MAC=%s channel=%u ESP-NOW=%lu limit=%u\n",
                role < Roles ? names[role] : "unset", WiFi.macAddress().c_str(), radioChannel(),
                static_cast<unsigned long>(version), Capacity);
  Serial.printf("rx_queue_drops=%lu\n", static_cast<unsigned long>(dropped.load(std::memory_order_relaxed)));
  for (uint8_t i = 0; i < Roles; ++i) {
    if (paired[i]) Serial.printf("paired=%s\n", names[i]);
  }
}

#if WIFI_RTT_PROBE
// USB-only lab build. No bridge, motor commands, or NVS configuration changes.
static std::atomic<unsigned> probeStart{0}, probeMac{0}, probeRate{0}, probeOK{0};
static void measuredTx(const esp_now_send_info_t *info,esp_now_send_status_t state) {
  probeRate.store(info?(unsigned)info->rate:255U);
  probeOK.store(state==ESP_NOW_SEND_SUCCESS);
  probeMac.store(micros()-probeStart.load());
}
static bool testChannel(unsigned channel,unsigned mbps) {
  if ((channel<1 || channel>11) ||
      (mbps!=6 && mbps!=24 && mbps!=54 && mbps!=0) ||
      esp_wifi_set_channel(channel,WIFI_SECOND_CHAN_NONE)!=ESP_OK) return false;
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    esp_now_peer_info_t peer={};
    if (!paired[i] || esp_now_get_peer(peers[i].mac,&peer)!=ESP_OK) return false;
    peer.channel=channel;
    if (esp_now_mod_peer(&peer)!=ESP_OK) return false;
    esp_now_rate_config_t cfg={};
    cfg.phymode=WIFI_PHY_MODE_11G;
    unsigned rate=mbps?mbps:(i && role?24U:6U);
    cfg.rate=rate==6?WIFI_PHY_RATE_6M:rate==24?WIFI_PHY_RATE_24M:WIFI_PHY_RATE_54M;
    if (esp_now_set_peer_rate_config(peers[i].mac,&cfg)!=ESP_OK) return false;
  }
  return true;
}
#endif

void sendProbe(uint8_t target, unsigned size) {
  if (outstanding != Unassigned || !paired[target]) {
    Serial.println("Wait for the current ping or configure the peer");
    return;
  }
  static uint8_t bytes[Capacity];
  ++sequence;
  bytes[0] = Signature;
  bytes[1] = Ping;
  bytes[2] = role;
  bytes[3] = target;
  for (unsigned i = 0; i < 4; ++i) bytes[4 + i] = sequence >> (8 * i);
  for (unsigned i = Header; i < size; ++i) bytes[i] = static_cast<uint8_t>(i ^ sequence);
  sentAt = micros();
#if WIFI_RTT_PROBE
  probeMac.store(0); probeStart.store(sentAt);
#endif
  const esp_err_t result = submitFrame(target,bytes,size);
  if (result == ESP_OK) {
    outstanding = target;
    outstandingSize = size;
  } else {
    Serial.printf("Send failed: %s\n", esp_err_to_name(result));
  }
}

void respond(Datagram &packet) {
  uint8_t *bytes = packet.bytes;
  const uint8_t remote = bytes[2];
  if (role >= Roles || bytes[0] != Signature || bytes[3] != role || remote >= Roles ||
      !paired[remote] || memcmp(packet.mac, peers[remote].mac, sizeof(packet.mac)) != 0) return;
  uint32_t number = 0;
  for (unsigned i = 0; i < 4; ++i) number |= static_cast<uint32_t>(bytes[4 + i]) << (8 * i);
  const uint32_t elapsed = packet.receivedAt - sentAt;
  if (bytes[1] != Ping && (bytes[1] != Pong || remote != outstanding || number != sequence ||
                           packet.size != outstandingSize || elapsed >= TimeoutUs)) return;
  for (unsigned i = Header; i < packet.size; ++i) {
    if (bytes[i] != static_cast<uint8_t>(i ^ number)) return;
  }
  if (bytes[1] == Ping) {
    bytes[1] = Pong;
    bytes[2] = role;
    bytes[3] = remote;
    submitFrame(remote,bytes,packet.size);
  } else {
#if WIFI_RTT_PROBE
    Serial.printf("tx_us=%u ok=%u phy=%u dispatch_us=%u ",probeMac.load(),probeOK.load(),probeRate.load(),micros()-packet.receivedAt);
#endif
    Serial.printf("PONG %s %u bytes rtt=%lu us\n", names[remote], packet.size,
                  static_cast<unsigned long>(elapsed));
    outstanding = Unassigned;
  }
}

void command(char *line) {
  char *save = nullptr;
  const char *verb = strtok_r(line, " \t", &save);
  if (!verb) return;
  if (strcmp(verb, "status") == 0) {
    status();
    return;
  }
#if ESP_IDF_VERSION_MAJOR >= 5
#if WIFI_RTT_PROBE
  if (!strcmp(verb,"tune")) {
    int power=0, priority=0;
    int8_t actual=0;
    if (save && sscanf(save,"%d %d",&power,&priority)==2 &&
        power>=8 && power<=80 && priority>=1 && priority<=6 &&
        esp_wifi_set_max_tx_power(power)==ESP_OK && esp_wifi_get_max_tx_power(&actual)==ESP_OK) {
      vTaskPrioritySet(nullptr,priority);
      Serial.printf("tuned power=%d prio=%d\n",(int)actual,priority);
    } else Serial.println("lab error");
    return;
  }
  if (!strcmp(verb,"radio")) {
    unsigned c=0,m=0;
    if (save && sscanf(save,"%u %u",&c,&m)==2 && testChannel(c,m)) Serial.printf("lab channel=%u mbps=%u\n",c,m);
    else Serial.println("lab error");
    return;
  }
  if (strcmp(verb,"factory") && strcmp(verb,"ping")) return;
#endif
#if WIFI_AIR_LAB
  if (strcmp(verb,"factory")) { airCommand(verb,save); return; }
#endif
  if (!strcmp(verb,"benchset") || !strcmp(verb,"benchverify")) {
    benchConfig(save,!strcmp(verb,"benchverify"));
    return;
  }
  if (!strcmp(verb,"benchboot") && !bridging.load()) { esp_restart(); return; }
  if (!strcmp(verb,"factory")) {
    uint8_t mac[6];
    if (esp_efuse_mac_get_default(mac)==ESP_OK)
      Serial.printf("factory=%02x:%02x:%02x:%02x:%02x:%02x\n",mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
    return;
  }
#endif
  if (!strcmp(verb,"auto")) {
    const char *mode=strtok_r(nullptr," \t",&save);
    if (!mode || (strcmp(mode,"on") && strcmp(mode,"off"))) return;
    const bool enable=!strcmp(mode,"on");
    if (enable && (!running || role>=Roles || !paired[(role+1)%Roles] || !paired[(role+2)%Roles] ||
                   Capacity<Envelope+BL_MAX || benchFault.load())) {
      Serial.println("Configure role and both peers first");
      return;
    }
    if (preferences.putUChar("auto",enable)==1)
      Serial.printf("auto_next_boot=%u\n",enable?1U:0U);
    return;
  }
#if WIFI_PACED
  // Only when the local STM32 is offline. No SPI, NVS or control traffic.
  if (!strcmp(verb,"rtt") && automatic && !bridging.load() && !localSync(micros())) {
    char who[4]={};
    unsigned n=0;
    if (save && sscanf(save,"%3s %u",who,&n)==2 && roleOf(who)<Roles &&
        n>=Header && n<=Envelope+BL_MAX) sendProbe(roleOf(who),n);
    return;
  }
#endif
  if (bridging.load() || automatic) { Serial.println("Automatic or active bridge. Use auto off and reset before configuration."); return; }
  if (strcmp(verb,"bridge")==0) {
    startBench(strtok_r(nullptr," \t",&save));
    return;
  }
  const uint8_t target = roleOf(strtok_r(nullptr, " \t", &save));
  if (strcmp(verb, "role") == 0 && target < Roles) {
    if (role == target || preferences.putUChar("role", target) == sizeof(uint8_t)) {
      role = target;
      outstanding = Unassigned;
      Serial.printf("Role %s\n", names[role]);
    } else {
      Serial.println("NVS role write failed");
    }
    return;
  }
  if (!running || role >= Roles || target >= Roles || target == role) {
    Serial.println("Commands: status | role G/P1/P2 | peer ROLE MAC HEXKEY | ping ROLE [bytes]");
    return;
  }
  if (strcmp(verb, "peer") == 0) {
    Peer peer = {};
    const bool validMac = hexBytes(strtok_r(nullptr, " \t", &save), peer.mac, sizeof(peer.mac), true);
    const bool validKey = hexBytes(strtok_r(nullptr, " \t", &save), peer.key, sizeof(peer.key), false);
    if (validMac && validKey) savePeer(target, peer);
    else Serial.println("Expected peer ROLE xx:xx:xx:xx:xx:xx 32_HEX_DIGITS");
  } else if (strcmp(verb, "ping") == 0) {
    const char *length = strtok_r(nullptr, " \t", &save);
    char *end = nullptr;
    const unsigned long size = length ? strtoul(length, &end, 10) : 64;
    if (size < Header || size > Capacity || (end && *end)) {
      Serial.printf("Specify a packet size of %u..%u bytes\n", Header, Capacity);
    } else {
      sendProbe(target, size);
    }
  }
}
}

void RadioProbeBegin() {
  if (!preferences.begin("boardwifi")) {
    Serial.println("NVS initialization failed");
    return;
  }
  role = preferences.getUChar("role", Unassigned);
  incoming = xQueueCreate(QueueDepth, sizeof(uint8_t));
  available = xQueueCreate(Slots, sizeof(uint8_t));
  if (!incoming || !available) {
    Serial.println("ESP-NOW queue initialization failed");
    return;
  }
  for (uint8_t i = 0; i < Slots; ++i) xQueueSend(available, &i, 0);
#if ESP_IDF_VERSION_MAJOR >= 5
  if (preferences.getBytesLength("station")) {
    uint8_t address[6];
    if (preferences.getBytes("station",address,6)!=6 || (address[0]&3)!=2 ||
        esp_iface_mac_addr_set(address,ESP_MAC_WIFI_STA)!=ESP_OK) {
      Serial.println("Station address setup failed");
      return;
    }
  }
#endif
#if WIFI_AIR_LAB || HYBRID_UDP
  WiFi.persistent(false);
#endif
  if (!WiFi.mode(WIFI_STA) || esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK ||
      esp_wifi_set_channel(Channel, WIFI_SECOND_CHAN_NONE) != ESP_OK || esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed");
    return;
  }
  // One shared PMK per bench. Only the sequence and boot tickets are ephemeral.
  esp_fill_random(&sequence, sizeof(sequence));
  if (esp_now_set_pmk(BenchPmk) != ESP_OK || esp_now_register_recv_cb(onReceive) != ESP_OK) {
    esp_now_deinit();
    Serial.println("ESP-NOW peer initialization failed");
    return;
  }
  running = true;
  for (uint8_t i = 0; i < Roles; ++i) {
    Peer peer;
    if (i != role && preferences.getBytesLength(names[i]) == sizeof(peer) &&
        preferences.getBytes(names[i], &peer, sizeof(peer)) == sizeof(peer)) {
      installPeer(i, peer);
    }
  }
  automatic=role<Roles && paired[(role+1)%Roles] && paired[(role+2)%Roles] &&
            Capacity>=Envelope+BL_MAX && preferences.getUChar("auto",0);
#if WIFI_RTT_PROBE
  automatic=false;
  if (esp_now_register_send_cb(measuredTx)!=ESP_OK) return;
#endif
  if (automatic) {
#if HTRACE
    if (!hinit()) { failBench(88); return; }
#endif
#if WIFI_PACED
#if WIFI_AIR5
    if (esp_wifi_set_max_tx_power(56)!=ESP_OK) { failBench(53); return; }
#endif
    for (unsigned i=0;i<Roles;++i) if (i!=role) {
      esp_now_rate_config_t cfg={};
      cfg.phymode=WIFI_PHY_MODE_11G;
      cfg.rate=WIFI_PHY_RATE_24M;
#if WIFI_AIR5
      airRate(cfg);
#endif
      if (esp_now_set_peer_rate_config(peers[i].mac,&cfg)!=ESP_OK) { failBench(53); return; }
    }
#endif
    do { esp_fill_random(&ticket,sizeof(ticket)); } while (!ticket);
#if JOIN_STATS
#if HYBRID_UDP
    if (!startReplayUdp()) { failBench(87); return; }
#else
    observeDiscovery();
#if WIFI_PACED
    if (!observing.load()) { failBench(56); return; }
    pacingEnabled=true;
#endif
#endif
#endif
  }
  status();
}

#if RADIO_TASK_IRQ
// The timer only wakes the owner. All window/ACK checks stay in radioOutput.
static void waitForRadio() {
  uint32_t us=1000U;
  if (bridging.load() && !benchFault.load()) {
    const uint32_t now=micros();
    auto consider=[&](uint32_t since,unsigned limit) {
      uint32_t age=now-since, left=age>=limit?25U:limit-age;
      if (left<us) us=left;
    };
#if WIFI_AIR_LAB
    if (airWaiting) consider(airSince,airDelay);
#elif IP570_HYBRID
    if (bundleWaiting) consider(bundleSince,BundleWaitUs);
#elif WIFI_AIR5
    if (sessionProfile==2 && guardPrefix.load() && uint32_t(now-resultQueued.load())<2600U)
      consider(resultQueued.load(),2600U);
#endif
    for (unsigned i=0;i<Roles;i++) if (i!=role) {
#if WIFI_AIR_LAB
      bool idle=!airBusy.load() || (airParallel() && !(airBusy.load()&(1U<<i)));
#else
#if IP570_HYBRID
      bool idle=!(busyMask.load()&(1U<<i));
#else
      bool idle=inflight.load()==Roles;
#endif
#endif
      auto &s=streams[i];
      if (idle && lanes[i].ackPending) consider(lanes[i].ackSince,s.urgent?0:s.hold);
      if (s.count) {
        Flight &f=at(s,0);
        consider(f.start,f.limit);
        if (idle) consider(f.last,retryDelay(i,f));
      }
    }
  }
  // A pending notification survives the arm/sleep race. A tick is a
  // fallback for discovery, refusal, or a lost timer notification.
  if (us<1000U) esp_timer_start_once(radioTimer,us<25U?25U:us);
  ulTaskNotifyTake(pdTRUE,1);
  if (us<1000U) esp_timer_stop(radioTimer);
}
static void radioPump() {
#else
void RadioProbePoll() {
#endif
  // Drain replies already queued at the deadline before declaring a timeout.
  const bool expired = outstanding < Roles && static_cast<uint32_t>(micros() - sentAt) >= TimeoutUs;
  if (!running) delay(1);
  for (unsigned i = 0; running && i < QueueDepth; ++i) {
    uint8_t slot;
    // Only the first receive may sleep. A packet wakes the task immediately.
#if RADIO_TASK_IRQ
    const unsigned wait=0;
#else
    const unsigned wait = (i == 0 && !expired && !Serial.available()) ? 1 : 0;
#endif
    if (xQueueReceive(incoming, &slot, wait) != pdTRUE) break;
    if (slot==Wake) continue;
#if WIFI_AIR_LAB
    if (pairMode) pairReceive(packets[slot]);
    else if (bridging.load()) radioInput(packets[slot]);
#else
    if (packets[slot].bytes[0]==StartupMagic) startupInput(packets[slot]);
    else if (bridging.load()) radioInput(packets[slot]);
    else respond(packets[slot]);
#endif
    xQueueSend(available, &slot, 0);
  }
#if WIFI_AIR_LAB
  if (pairMode) pairPump(); else airPump();
#else
#if HYBRID_UDP
  if (!role || WiFi.isConnected()) startupPoll();
  else if (!bridging.load()) {
    static uint32_t lastConnect;
    if (micros()-lastConnect>3000000U) {
      lastConnect=micros();
      WiFi.reconnect();
    }
  }
#else
  startupPoll();
#endif
#endif
  radioOutput();
#if WIFI_AIR_LAB
  if (airParallel()) radioOutput();
#elif IP570_HYBRID
  if (role==0) radioOutput();
#endif
  if (expired && outstanding < Roles) {
    Serial.printf("Timeout: %s\n", names[outstanding]);
    outstanding = Unassigned;
  }
#if RADIO_TASK_IRQ
  char request[128];
  if (xQueueReceive(commands,request,0)==pdTRUE) command(request);
}

static void radioTask(void *) {
  radioOwner.store(xTaskGetCurrentTaskHandle());
  for (;;) { radioPump(); waitForRadio(); }
}

bool RadioStartTask() {
  esp_timer_create_args_t args={};
  args.callback=[](void *) { notifyRadio(); };
  args.name="radio-wake";
  commands=xQueueCreate(2,128);
  return commands && esp_timer_create(&args,&radioTimer)==ESP_OK &&
#if IP570_FOUR_CHIP || IP570_HYBRID
      xTaskCreatePinnedToCore(radioTask,"radio",8192,nullptr,17,nullptr,0)==pdPASS;
#else
      xTaskCreatePinnedToCore(radioTask,"radio",8192,nullptr,17,nullptr,1)==pdPASS;
#endif
}

void RadioProbePoll() {
  delay(1);
  if (!radioOwner.load()) return;
#endif
  static char line[128];
  static unsigned count = 0;
  static bool overflow = false;
  for (unsigned budget = sizeof(line); budget && Serial.available(); --budget) {
    const char value = Serial.read();
    if (value == '\r' || value == '\n') {
      if (overflow) Serial.println("Command too long");
      else if (count) {
        line[count] = '\0';
#if RADIO_TASK_IRQ
        if (xQueueSend(commands,line,0)==pdTRUE) notifyRadio();
        else Serial.println("Command queue full");
#else
        command(line);
#endif
      }
      count = 0;
      overflow = false;
    } else if (count < sizeof(line) - 1) {
      line[count++] = value;
    } else {
      overflow = true;
    }
  }
}

bool RadioBridgeSpi(uint8_t *tx,const uint8_t *rx,size_t bits) {
  if (!bridging.load()) { watchSync(rx,bits); return false; }
  spiInput(tx,rx,bits);
  return true;
}

void RadioBridgeSpiFailed() {
  spiOnline.store(false);
  failBench(65);
}
#if WIFI_PRELOAD
bool RadioBridgePreload(uint8_t *tx) {
  if (!spiOnline.load() || benchFault.load()) return false;
  spiOutput(tx);
  return true;
}
#endif
