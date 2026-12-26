/* ESP32-S3 4-board Live52 wireless firmware entry point.
 * Core 0 (prio 19): ESP-NOW radio task (radio_link.cpp).
 * Core 1 (prio 21, G only): wired SPI1 slave to STM32 M (motor_spi.cpp).
 * Core 1 (prio 16): Live52 semi-honest protocol & control (hal_shim.c + board-p25519 sources).
 * loop() (prio 1): non-blocking USB-CDC serial CLI & status. */
#include "fc_compat.h"
#include "fc_link.h"
#include "radio_link.h"
#ifndef ARDUINO
FcSerial Serial;
FcWiFi WiFi;
FcEsp ESP;
#endif

#if !CONFIG_IDF_TARGET_ESP32S3
#error Select ESP32S3 Dev Module
#endif

#ifndef FC_ROLE
#error Define FC_ROLE (0=G, 1=P1, 2=P2)
#endif
#ifndef FC_WIRE_PROFILE
#define FC_WIRE_PROFILE (LIVE52_BENCH ? 0x52584236UL : 0x52584D36UL)
#endif

#if FC_ROLE == 0
#if LIVE52_BENCH
#define FC_MARKER "FC4B-G"
#else
#define FC_MARKER "FC4L-G"
#endif
#elif FC_ROLE == 1
#if LIVE52_BENCH
#define FC_MARKER "FC4B-P1"
#else
#define FC_MARKER "FC4L-P1"
#endif
#else
#if LIVE52_BENCH
#define FC_MARKER "FC4B-P2"
#else
#define FC_MARKER "FC4L-P2"
#endif
#endif
static const char kMarker[] = FC_MARKER;

namespace {
TaskHandle_t s_ctrlTask = nullptr;
bool s_stopped = false;

void ctrlTaskFn(void *) {
    fc_control_init(fc_boot_epoch());
    for (;;) {
        if (fc_radio_fault_code()) {
            if (!s_stopped) {
                s_stopped = true;
                fc_control_stop();
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        int work = fc_control_step();
        if (!work) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
        }
    }
}
} /* namespace */

extern "C" void fc_ctrl_wake(void) {
    if (s_ctrlTask) xTaskNotifyGive(s_ctrlTask);
}
extern "C" void IRAM_ATTR fc_ctrl_wake_isr(void) {
    BaseType_t woken = pdFALSE;
    if (s_ctrlTask) vTaskNotifyGiveFromISR(s_ctrlTask, &woken);
    if (woken) portYIELD_FROM_ISR();
}

void setup() {
#if ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxBufferSize(2048);
    Serial.setTxTimeoutMs(0);
#endif
    Serial.begin(115200);
    Serial.printf("BOOT %s prof=0x%08X esp32_fast=%u bench=%u psram=%u heap=%u\n",
                  kMarker, unsigned(FC_WIRE_PROFILE),
                  unsigned(LIVE52_ESP32_FAST), unsigned(LIVE52_BENCH),
                  unsigned(ESP.getPsramSize()), unsigned(ESP.getFreeHeap()));
    RadioLink_Begin(FC_ROLE, FC_WIRE_PROFILE);
    if (!RadioLink_PairedReady()) {
        Serial.println("Not paired yet; configure role/peer/auto via CLI.");
        return;
    }
    if (!RadioLink_StartTask()) {
        Serial.println("Radio task start failed");
        fc_radio_fail(85);
        return;
    }
    if (xTaskCreatePinnedToCore(ctrlTaskFn, "fc-ctrl", 16384, nullptr, 16, &s_ctrlTask, 1) != pdPASS) {
        Serial.println("Control task start failed");
        fc_radio_fail(86);
    }
}

void loop() {
    RadioLink_PollCli();
    delay(5);
}

#ifndef ARDUINO
extern "C" void app_main(void) {
    setup();
    for (;;) { loop(); }
}
#endif
