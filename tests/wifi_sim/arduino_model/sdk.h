#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>

// The fake SDK models only interfaces used by the real Arduino radio probe.
#define ESP_IDF_VERSION_MAJOR 5
#define ESP_NOW_KEY_LEN 16
#define ESP_NOW_MAX_DATA_LEN_V2 1470

using esp_err_t = int;
using QueueHandle_t = void *;
constexpr int ESP_OK = 0;
constexpr int WIFI_STA = 1;
constexpr int WIFI_IF_STA = 0;
constexpr int WIFI_PS_NONE = 0;
constexpr int WIFI_SECOND_CHAN_NONE = 0;
constexpr int pdTRUE = 1;

struct esp_now_peer_info_t {
    uint8_t peer_addr[6];
    uint8_t lmk[ESP_NOW_KEY_LEN];
    uint8_t channel;
    int ifidx;
    bool encrypt;
};
struct esp_now_recv_info_t { const uint8_t *src_addr,*des_addr; };
enum { WIFI_PHY_MODE_11G=2, WIFI_PHY_RATE_24M=9 };
struct esp_now_rate_config_t { int phymode,rate; };
esp_err_t esp_now_set_peer_rate_config(const uint8_t *,esp_now_rate_config_t *);
using Receive = void (*)(const esp_now_recv_info_t *, const uint8_t *, int);

struct SerialModel {
    void begin(unsigned) {}
    void print(const char *);
    void println(const char *);
    void printf(const char *, ...);
    int available();
    int read();
};
struct WifiModel {
    bool mode(int value);
    std::string macAddress();
};
struct Preferences {
    bool begin(const char *);
    uint8_t getUChar(const char *, uint8_t);
    size_t putUChar(const char *, uint8_t);
    size_t getBytesLength(const char *);
    size_t getBytes(const char *, void *, size_t);
    size_t putBytes(const char *, const void *, size_t);
};

extern SerialModel Serial;
extern WifiModel WiFi;
uint32_t micros();
void delay(unsigned);
const char *esp_err_to_name(int);
QueueHandle_t xQueueCreate(unsigned, size_t);
int xQueueSend(QueueHandle_t, const void *, unsigned);
int xQueueReceive(QueueHandle_t, void *, unsigned);
esp_err_t esp_wifi_get_mac(int, uint8_t *);
esp_err_t esp_wifi_set_ps(int);
esp_err_t esp_wifi_set_channel(uint8_t, int);
using wifi_second_chan_t=int;
esp_err_t esp_wifi_get_channel(uint8_t *, wifi_second_chan_t *);
esp_err_t esp_now_init();
esp_err_t esp_now_deinit();
esp_err_t esp_now_set_pmk(const uint8_t *);
esp_err_t esp_now_register_recv_cb(Receive);
esp_err_t esp_now_get_version(uint32_t *);
bool esp_now_is_peer_exist(const uint8_t *);
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *);
esp_err_t esp_now_mod_peer(const esp_now_peer_info_t *);
esp_err_t esp_now_del_peer(const uint8_t *);
esp_err_t esp_now_send(const uint8_t *, const uint8_t *, size_t);
void esp_fill_random(void *, size_t);
