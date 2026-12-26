/* ESP32-S3 SPI1 slave interfacing wired STM32 M board (LIVE52_MG1125 + GUARD + SHARED_RETRY).
 * - Mode 0, hardware CS on GPIO10, SCLK=12, MOSI=11, MISO=13, READY=GPIO4 (active high).
 * - Mirrors Gateway/HARDWARE/SPI1_M/spi1_m.c strictly:
 *   * Variable compact frame lengths verified via MrFrameBytes(MrFrameType(rx)).
 *   * confirm_slot used for MR_CONFIRM / MR_RESEND_READ (MOSI supplies dummy clocks only).
 *   * Pauses rearming after MR_MEAS, MR_REPLAY, and normal MR_READ so READY stays LOW
 *     until GmReply(frame, 1) supplies the exact reply (no stale TX ever).
 *   * afterResendMeas skips pausing on the MR_READ that clocks out MR_RESEND_MEAS,
 *     matching motor_test.c WAIT_RETRY_READ -> WAIT_RETRY_MEAS immediately.
 * - Supports both LIVE52_BENCH=0 (real motor drive) and LIVE52_BENCH=1 (bench). */
#if FC_ROLE == 0
#include <atomic>
#include <cstring>
#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

extern "C" {
#include "fc_link.h"
#include "spi1_m.h"
#include "motor_remote.h"
volatile GmDiagnostics g_gm;
volatile struct {
    uint32_t reason, phase, row, status, flags, rx_left, tx_left, bytes;
    uint8_t rx[64], tx[64];
} g_gm_failure;
uint16_t g_gm_taken_cs_us;
}

#if !CONFIG_IDF_TARGET_ESP32S3 || !LIVE52_MG1125 || !LIVE52_GUARD || !LIVE52_SHARED_RETRY
#error motor_spi.cpp requires ESP32-S3 with LIVE52_MG1125, LIVE52_GUARD, LIVE52_SHARED_RETRY
#endif

namespace {
constexpr gpio_num_t Cs    = GPIO_NUM_10;
constexpr gpio_num_t Ready = GPIO_NUM_4;
constexpr spi_host_device_t Bus = SPI2_HOST;
constexpr unsigned MaxBytes = 64;

struct RxMsg {
    uint8_t  frame[MaxBytes];
    uint16_t len;
    uint32_t end_us;
};

DMA_ATTR uint8_t s_tx[MaxBytes + 4], s_rx[MaxBytes + 4];
uint8_t s_advertised[MaxBytes];
uint8_t s_lastTx[MaxBytes];
uint8_t s_lastRx[MaxBytes];
unsigned s_lastLen;
QueueHandle_t s_inbox, s_replyQ;
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

std::atomic<bool> s_polling{false};
std::atomic<bool> s_enabled{false};
volatile bool s_initDone = false;
volatile bool s_confirmSlot = false;
volatile bool s_afterResendMeas = false;
volatile uint32_t s_endTick = 0;

struct ReplyCmd {
    uint8_t frame[MaxBytes];
    uint8_t confirmSlot;
    uint8_t isResendMeas;
};

void IRAM_ATTR setupDone(spi_slave_transaction_t *t) {
    if (t->user) {
        if (s_enabled.load(std::memory_order_relaxed)) {
            gpio_ll_set_level(&GPIO, Ready, 1);
        }
    } else if (s_endTick) {
        uint32_t gap = uint32_t(esp_timer_get_time()) - s_endTick;
        if (gap > g_gm.max_rearm_us) g_gm.max_rearm_us = gap;
    }
}

void IRAM_ATTR transferDone(spi_slave_transaction_t *) {
    gpio_ll_set_level(&GPIO, Ready, 0);
    s_endTick = uint32_t(esp_timer_get_time());
}

static int fault(unsigned code) {
    if (!g_gm.error) {
        GmFreeze(code, 0, 0);
        g_gm.error = code;
    }
    GmStop();
    return -1;
}

static void spiWorker(void *) {
    spi_slave_transaction_t tr = {};
    tr.length = sizeof(s_tx) * 8;
    tr.tx_buffer = s_tx;
    tr.rx_buffer = s_rx;
    bool nextConfirm = false;
    bool nextAfterResendMeas = false;

    while (s_enabled.load(std::memory_order_acquire)) {
        esp_err_t err = spi_slave_transmit(Bus, &tr, portMAX_DELAY);
        if (!s_enabled.load(std::memory_order_acquire)) break;
        if (err != ESP_OK) {
            g_gm.spi_status = uint32_t(err);
            fault(3);
            break;
        }
        unsigned n = unsigned(tr.trans_len / 8U);
        g_gm.received = n;
        if ((tr.trans_len & 7U) != 0 || n > MaxBytes) { fault(5); break; }
        g_gm.transactions = g_gm.transactions + 1U;

        bool pauseForReply = false;
        if (nextConfirm) {
            /* One-way grant (MR_CONFIRM / MR_RESEND_READ). MOSI only supplies dummy clocks. */
            if (n != MrFrameBytes(MR_CONFIRM)) { fault(5); break; }
            nextConfirm = false;
            portENTER_CRITICAL(&s_mux);
            memset(s_advertised, 0, MaxBytes);
            portEXIT_CRITICAL(&s_mux);
        } else {
            if (n < 4U || n != MrFrameBytes(MrFrameType(s_rx))) { fault(5); break; }
            uint8_t ftype = MrFrameType(s_rx);
            memcpy(s_lastRx, s_rx, n);
            memcpy(s_lastTx, s_tx, n);
            s_lastLen = n;
            /* Skip early HELLOs before control loop starts polling. */
            if (!s_polling.load(std::memory_order_relaxed) && ftype == MR_HELLO) {
                tr.user = nullptr;
                portENTER_CRITICAL(&s_mux);
                memcpy(s_tx, s_advertised, MaxBytes);
                portEXIT_CRITICAL(&s_mux);
                continue;
            }
            RxMsg msg;
            memset(msg.frame, 0, MaxBytes);
            memcpy(msg.frame, s_rx, n);
            msg.len = uint16_t(n);
            msg.end_us = s_endTick;
            if (xQueueSend(s_inbox, &msg, 0) != pdTRUE) { fault(6); break; }
            fc_ctrl_wake();

            /* Pause rearming whenever M will wait for READY before clocking next slot. */
            if (ftype == MR_MEAS || ftype == MR_REPLAY) {
                pauseForReply = true;
            } else if (ftype == MR_READ) {
                if (nextAfterResendMeas) {
                    nextAfterResendMeas = false;
                } else {
                    pauseForReply = true;
                }
            }
        }

        if (pauseForReply) {
            ReplyCmd rc;
            if (xQueueReceive(s_replyQ, &rc, portMAX_DELAY) != pdTRUE ||
                !s_enabled.load(std::memory_order_acquire)) break;
            memcpy(s_tx, rc.frame, MaxBytes);
            s_tx[MaxBytes] = 0;
            nextConfirm = rc.confirmSlot != 0;
            nextAfterResendMeas = rc.isResendMeas != 0;
            tr.user = &tr; /* raise READY once DMA armed */
        } else {
            tr.user = nullptr;
            portENTER_CRITICAL(&s_mux);
            memcpy(s_tx, s_advertised, MaxBytes);
            s_tx[MaxBytes] = 0;
            portEXIT_CRITICAL(&s_mux);
        }
    }
    fc_ctrl_wake();
    vTaskDelete(nullptr);
}
} /* namespace */

extern "C" void GmFreeze(unsigned reason, unsigned phase, unsigned row) {
    portENTER_CRITICAL(&s_mux);
    if (!g_gm_failure.reason) {
        g_gm_failure.reason = reason;
        g_gm_failure.phase  = phase;
        g_gm_failure.row    = row;
        g_gm_failure.bytes  = s_lastLen;
        if (s_lastLen && s_lastLen <= MaxBytes) {
            memcpy((void *)g_gm_failure.rx, s_lastRx, s_lastLen);
            memcpy((void *)g_gm_failure.tx, s_lastTx, s_lastLen);
        }
    }
    portEXIT_CRITICAL(&s_mux);
}

extern "C" void GmStop(void) {
    portENTER_CRITICAL(&s_mux);
    s_enabled.store(false, std::memory_order_release);
    gpio_ll_set_level(&GPIO, Ready, 0);
    portEXIT_CRITICAL(&s_mux);
}

extern "C" int GmInit(void) {
    if (s_initDone || xPortGetCoreID() != 1) return fault(1);
    s_initDone = true;
    memset((void *)&g_gm, 0, sizeof(g_gm));
    memset((void *)&g_gm_failure, 0, sizeof(g_gm_failure));
    memset(s_advertised, 0, MaxBytes);
    memset(s_tx, 0, sizeof(s_tx));
    s_lastLen = 0;
    if (gpio_reset_pin(Ready) != ESP_OK || gpio_set_level(Ready, 0) != ESP_OK ||
        gpio_set_direction(Ready, GPIO_MODE_OUTPUT) != ESP_OK) return fault(1);
    /* Match GPIO10 drive strength cleanly without excessive overshoot on jumper wires. */
    gpio_set_drive_capability(Ready, GPIO_DRIVE_CAP_1);
    gpio_set_drive_capability(GPIO_NUM_13, GPIO_DRIVE_CAP_1);

    s_inbox  = xQueueCreate(6, sizeof(RxMsg));
    s_replyQ = xQueueCreate(1, sizeof(ReplyCmd));
    if (!s_inbox || !s_replyQ) return fault(1);

    spi_bus_config_t bus = {};
    bus.sclk_io_num = GPIO_NUM_12;
    bus.mosi_io_num = GPIO_NUM_11;
    bus.miso_io_num = GPIO_NUM_13;
    bus.quadwp_io_num = bus.quadhd_io_num = -1;
    bus.data4_io_num = bus.data5_io_num = bus.data6_io_num = bus.data7_io_num = -1;
    bus.max_transfer_sz = sizeof(s_tx);

    spi_slave_interface_config_t slave = {};
    slave.mode = 0;
    slave.queue_size = 1;
    slave.spics_io_num = Cs;
    slave.post_setup_cb = setupDone;
    slave.post_trans_cb = transferDone;

    esp_err_t e = spi_slave_initialize(Bus, &bus, &slave, SPI_DMA_CH_AUTO);
    if (e != ESP_OK) { g_gm.spi_status = uint32_t(e); return fault(1); }
    gpio_pullup_en(Cs);
    s_enabled.store(true, std::memory_order_release);
    if (xTaskCreatePinnedToCore(spiWorker, "M-SPI", 4096, nullptr, 21, nullptr, 1) != pdPASS)
        return fault(1);
    return 0;
}

extern "C" int GmTake(uint8_t frame[64]) {
    if (!s_enabled.load(std::memory_order_acquire) || g_gm.error || !frame) return -1;
    s_polling.store(true, std::memory_order_relaxed);
    RxMsg msg;
    if (xQueueReceive(s_inbox, &msg, 0) != pdTRUE) return 0;
    memcpy(frame, msg.frame, MaxBytes);
    g_gm_taken_cs_us = uint16_t(msg.end_us);
    return 1;
}

extern "C" int GmReply(const uint8_t frame[64], int result_ready) {
    if (!s_enabled.load(std::memory_order_acquire) || g_gm.error || !frame) return -1;
    portENTER_CRITICAL(&s_mux);
    memcpy(s_advertised, frame, MaxBytes);
    portEXIT_CRITICAL(&s_mux);
    if (result_ready) {
        if (gpio_get_level(Cs) == 0) return fault(9);
        uint8_t t = MrFrameType(frame);
        ReplyCmd rc;
        memcpy(rc.frame, frame, MaxBytes);
        rc.confirmSlot  = (t == MR_CONFIRM || t == MR_RESEND_READ) ? 1U : 0U;
        rc.isResendMeas = (t == MR_RESEND_MEAS) ? 1U : 0U;
        if (xQueueSend(s_replyQ, &rc, 0) != pdTRUE) return fault(10);
    }
    return 0;
}

extern "C" {
void GmCSIRQ(void) {}
void GmDmaIRQ(void) {}
void GmErrorIRQ(void) {}
}
#endif /* FC_ROLE == 0 */
