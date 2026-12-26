#pragma once
#ifdef ARDUINO
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#else
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "driver/usb_serial_jtag.h"

#include "esp_rom_sys.h"
static inline void delay(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
static inline void delayMicroseconds(uint32_t us) { esp_rom_delay_us(us); }

struct FcStr {
    char s[24];
    const char *c_str() const { return s; }
};

class FcSerial {
public:
    void setTxBufferSize(size_t) {}
    void setTxTimeoutMs(uint32_t) {}
    void begin(unsigned) {
        if (ready_) return;
        usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        cfg.tx_buffer_size = 4096;
        cfg.rx_buffer_size = 1024;
        if (usb_serial_jtag_driver_install(&cfg) == ESP_OK) ready_ = true;
    }
    void writeAll(const char *p, size_t n) {
        if (!ready_ || !n || !usb_serial_jtag_is_connected()) return;
        size_t off = 0;
        while (off < n) {
            int w = usb_serial_jtag_write_bytes(p + off, n - off, pdMS_TO_TICKS(20));
            if (w <= 0) break;
            off += size_t(w);
        }
    }
    int printf(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
        char buf[640];
        va_list ap;
        va_start(ap, fmt);
        int n = vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        if (n <= 0) return 0;
        if (n >= int(sizeof(buf))) n = int(sizeof(buf)) - 1;
        writeAll(buf, size_t(n));
        return n;
    }
    void println(const char *s) {
        if (!s) return;
        writeAll(s, strlen(s));
        writeAll("\r\n", 2);
    }
    int available() {
        if (!ready_) return 0;
        if (hasPeek_) return 1;
        uint8_t b = 0;
        if (usb_serial_jtag_read_bytes(&b, 1, 0) == 1) {
            peek_ = b;
            hasPeek_ = true;
            return 1;
        }
        return 0;
    }
    int read() {
        if (!available()) return -1;
        hasPeek_ = false;
        return int(peek_);
    }
private:
    bool ready_ = false;
    bool hasPeek_ = false;
    uint8_t peek_ = 0;
};

class Preferences {
public:
    bool begin(const char *ns) {
        if (open_) return true;
        esp_err_t e = nvs_flash_init();
        if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            nvs_flash_erase();
            e = nvs_flash_init();
        }
        if (e != ESP_OK) return false;
        open_ = (nvs_open(ns, NVS_READWRITE, &h_) == ESP_OK);
        return open_;
    }
    uint8_t getUChar(const char *k, uint8_t def = 0) {
        uint8_t v = def;
        if (open_) (void)nvs_get_u8(h_, k, &v);
        return v;
    }
    int8_t getChar(const char *k, int8_t def = 0) {
        int8_t v = def;
        if (open_) (void)nvs_get_i8(h_, k, &v);
        return v;
    }
    size_t putUChar(const char *k, uint8_t v) {
        if (!open_ || nvs_set_u8(h_, k, v) != ESP_OK) return 0;
        nvs_commit(h_);
        return 1;
    }
    size_t putChar(const char *k, int8_t v) {
        if (!open_ || nvs_set_i8(h_, k, v) != ESP_OK) return 0;
        nvs_commit(h_);
        return 1;
    }
    size_t getBytesLength(const char *k) {
        size_t sz = 0;
        if (!open_ || nvs_get_blob(h_, k, nullptr, &sz) != ESP_OK) return 0;
        return sz;
    }
    size_t getBytes(const char *k, void *buf, size_t maxLen) {
        size_t sz = maxLen;
        if (!open_ || nvs_get_blob(h_, k, buf, &sz) != ESP_OK) return 0;
        return sz;
    }
    size_t putBytes(const char *k, const void *buf, size_t len) {
        if (!open_ || nvs_set_blob(h_, k, buf, len) != ESP_OK) return 0;
        nvs_commit(h_);
        return len;
    }
private:
    nvs_handle_t h_ = 0;
    bool open_ = false;
};

#ifndef WIFI_STA
#define WIFI_STA WIFI_MODE_STA
#endif

class FcWiFi {
public:
    void persistent(bool) {}
    bool mode(wifi_mode_t m) {
        if (!inited_) {
            esp_err_t e = esp_netif_init();
            if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return false;
            e = esp_event_loop_create_default();
            if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return false;
            wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
            if (esp_wifi_init(&cfg) != ESP_OK) return false;
            (void)esp_wifi_set_storage(WIFI_STORAGE_RAM);
            inited_ = true;
        }
        if (esp_wifi_set_mode(m) != ESP_OK) return false;
        esp_err_t s = esp_wifi_start();
        return s == ESP_OK || s == ESP_ERR_WIFI_STATE;
    }
    FcStr macAddress() {
        FcStr r = {};
        uint8_t m[6] = {};
        (void)esp_wifi_get_mac(WIFI_IF_STA, m);
        snprintf(r.s, sizeof(r.s), "%02X:%02X:%02X:%02X:%02X:%02X",
                 m[0], m[1], m[2], m[3], m[4], m[5]);
        return r;
    }
private:
    bool inited_ = false;
};

class FcEsp {
public:
    void restart() { esp_restart(); }
    uint32_t getPsramSize() { return 0; }
    uint32_t getFreeHeap() { return esp_get_free_heap_size(); }
};

extern FcSerial Serial;
extern FcWiFi WiFi;
extern FcEsp ESP;
#endif
