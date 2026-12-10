#include "RadioProbe.h"
#include "BenchLink.h"
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <atomic>
#include "esp_idf_version.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_wifi.h"

namespace {
constexpr uint8_t Channel = 6;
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

#include "BenchRadio.h"

void enqueue(const uint8_t *mac, const uint8_t *bytes, int size) {
  if (!mac || !bytes || size < static_cast<int>(Header) || size > static_cast<int>(Capacity)) return;
  const uint32_t receivedAt = micros();
  uint8_t slot;
  if (xQueueReceive(available, &slot, 0) != pdTRUE) {
    dropped.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  Datagram &packet = packets[slot];
  packet.receivedAt = receivedAt;
  memcpy(packet.mac, mac, sizeof(packet.mac));
  packet.size = size;
  memcpy(packet.bytes, bytes, size);
  if (xQueueSend(incoming, &slot, 0) != pdTRUE) {
    xQueueSend(available, &slot, 0);
    dropped.fetch_add(1, std::memory_order_relaxed);
  }
}

#if ESP_IDF_VERSION_MAJOR >= 5
void onReceive(const esp_now_recv_info_t *info, const uint8_t *bytes, int size) {
  if (info && info->des_addr && !(info->des_addr[0]&1U)) enqueue(info->src_addr, bytes, size);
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
  benchStatus();
  Serial.println("transport=ESP-NOW direct (no AP/SSID)");
  uint32_t version = 0;
  if (running) esp_now_get_version(&version);
  Serial.printf("role=%s MAC=%s channel=%u ESP-NOW=%lu limit=%u\n",
                role < Roles ? names[role] : "unset", WiFi.macAddress().c_str(), radioChannel(),
                static_cast<unsigned long>(version), Capacity);
  Serial.printf("rx_queue_drops=%lu\n", static_cast<unsigned long>(dropped.load(std::memory_order_relaxed)));
  for (uint8_t i = 0; i < Roles; ++i) {
    if (paired[i]) Serial.printf("paired=%s\n", names[i]);
  }
}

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
  const esp_err_t result = esp_now_send(peers[target].mac, bytes, size);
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
    esp_now_send(packet.mac, bytes, packet.size);
  } else {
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
  if (bridging.load()) { Serial.println("Bridge active. Reset all boards before a new run."); return; }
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
  if (!WiFi.mode(WIFI_STA) || esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK ||
      esp_wifi_set_channel(Channel, WIFI_SECOND_CHAN_NONE) != ESP_OK || esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed");
    return;
  }
  uint8_t pmk[ESP_NOW_KEY_LEN];
  esp_fill_random(pmk, sizeof(pmk));
  esp_fill_random(&sequence, sizeof(sequence));
  if (esp_now_set_pmk(pmk) != ESP_OK || esp_now_register_recv_cb(onReceive) != ESP_OK) {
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
  status();
}

void RadioProbePoll() {
  // Drain replies already queued at the deadline before declaring a timeout.
  const bool expired = outstanding < Roles && static_cast<uint32_t>(micros() - sentAt) >= TimeoutUs;
  if (!running) delay(1);
  for (unsigned i = 0; running && i < QueueDepth; ++i) {
    uint8_t slot;
    // Only the first receive may sleep. A packet wakes the task immediately.
    const unsigned wait = (i == 0 && !expired && !Serial.available()) ? 1 : 0;
    if (xQueueReceive(incoming, &slot, wait) != pdTRUE) break;
    if (slot==Wake) continue;
    if (bridging.load()) radioInput(packets[slot]);
    else respond(packets[slot]);
    xQueueSend(available, &slot, 0);
  }
  radioOutput();
  if (expired && outstanding < Roles) {
    Serial.printf("Timeout: %s\n", names[outstanding]);
    outstanding = Unassigned;
  }
  static char line[128];
  static unsigned count = 0;
  static bool overflow = false;
  for (unsigned budget = sizeof(line); budget && Serial.available(); --budget) {
    const char value = Serial.read();
    if (value == '\r' || value == '\n') {
      if (overflow) Serial.println("Command too long");
      else if (count) {
        line[count] = '\0';
        command(line);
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
  if (!bridging.load()) return false;
  spiInput(tx,rx,bits);
  return true;
}

void RadioBridgeSpiFailed() {
  spiOnline.store(false);
  failBench(65);
}
