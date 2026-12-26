/* Test-only synthetic M feeder compiled ONLY when FC_ROLE==0 && FC_SELF_REPLAY==1.
 * Allows running full 4096-step wireless G<->P1<->P2 replay with NO STM32 M attached.
 * Drives the unmodified motor_test.c state machine (including LIVE52_MG1125 short frames,
 * LIVE52_GUARD MR_CONFIRM, LIVE52_SHARED_RETRY injected corruptions, and strict 9 ms /
 * 10.15 ms / 12 ms checks) on an absolute 20,000 us schedule. */
#if FC_ROLE == 0 && defined(FC_SELF_REPLAY) && FC_SELF_REPLAY
#include "fc_compat.h"
#include <algorithm>
#include <cstring>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

extern "C" {
#include "fc_link.h"
#include "spi1_m.h"
#include "motor_remote.h"
#include "motor_test.h"
#include "gateway.h"
#include "records.h"
volatile GmDiagnostics g_gm;
volatile struct {
    uint32_t reason, phase, row, status, flags, rx_left, tx_left, bytes;
    uint8_t rx[64], tx[64];
} g_gm_failure;
uint16_t g_gm_taken_cs_us;
}

namespace {

constexpr uint32_t Profile = 0x52584236UL; /* LIVE52_BENCH=1 MG1125 */
constexpr unsigned TotalSteps = 4096U;
#if defined(FC_DIAG_FULL) && FC_DIAG_FULL
constexpr uint32_t SimWaitUs = 45000U;
volatile uint32_t s_periodUs = 30000U;
#else
constexpr uint32_t SimWaitUs = 15000U;
volatile uint32_t s_periodUs = 20000U;
#endif
volatile uint32_t s_applyUs  = 10000U;
constexpr int32_t kPublicY[24][2] = {{0,-1144},{-88,-904},{-231,-516},{-357,-185},{-453,61},{-522,231},{-568,341},{-598,407},{-614,440},{-620,449},{-618,441},{-611,422},{-599,395},{-583,363},{-566,329},{-546,293},{-526,258},{-505,223},{-483,190},{-462,159},{-440,130},{-419,103},{-398,78},{-378,55}};

struct Msg { uint8_t frame[64]; uint16_t len; uint32_t end_us; };
QueueHandle_t s_toG, s_fromG;
TaskHandle_t s_simTask = nullptr;
uint8_t s_adv[64];
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool s_enabled = false;
volatile bool s_started = false;
volatile bool s_running = false;
volatile bool s_finished = false;
volatile bool s_wantStart = false;
volatile uint32_t s_doneSteps = 0;
volatile uint32_t s_failReason = 0;
volatile uint32_t s_failStep = 0;
volatile uint64_t s_bootId = 0;
volatile uint64_t s_session = 0;
volatile uint32_t s_startUs = 0;
volatile uint32_t s_endUs = 0;
volatile uint32_t s_over9ms = 0, s_over10ms = 0, s_over12ms = 0, s_over15ms = 0, s_over20ms = 0, s_firstOver9 = 0;
volatile uint32_t s_maxCmd = 0, s_worstRow = 0, s_minCmd = 0xffffffffU, s_maxCyc = 0, s_cycOver20 = 0, s_cycOver25 = 0, s_cycOver30 = 0;
uint64_t s_cycSum = 0; uint32_t s_cycCnt = 0;
volatile uint32_t s_retries = 0, s_skipped = 0;

/* Exact per-step logs (allocated in PSRAM if available, ~40 KB total). */
uint32_t *s_cmdUs = nullptr;
uint16_t *s_confirmUs = nullptr;
uint8_t  *s_flags = nullptr;
struct PhaseDbg {
    uint16_t t0mod, sendMeas, takeMeas, resReply, rxRes, sendRd, takeRd, cnfReply, rxCnf;
    uint32_t t0us;
};
constexpr unsigned PhaseDbgCap = 32U;
PhaseDbg s_phaseDbg[PhaseDbgCap];
volatile uint32_t s_pdbgCur = PhaseDbgCap;
volatile uint32_t s_pTakeMeas = 0, s_pResReply = 0, s_pTakeRd = 0, s_pCnfReply = 0;
volatile uint32_t s_pT0 = 0;

static void sendToG(const uint8_t f[64], unsigned len) {
    Msg m = {};
    memcpy(m.frame, f, len);
    m.len = uint16_t(len);
    m.end_us = uint32_t(esp_timer_get_time());
    xQueueSend(s_toG, &m, pdMS_TO_TICKS(50));
    fc_ctrl_wake();
}

static bool waitReply(uint8_t out[64], uint32_t timeoutUs) {
    uint32_t t0 = uint32_t(esp_timer_get_time());
    for (;;) {
        if (xQueueReceive(s_fromG, out, 0) == pdTRUE) return true;
        if (!s_enabled) return false;
        uint32_t el = uint32_t(esp_timer_get_time()) - t0;
        if (el >= timeoutUs) return false;
        uint32_t remMs = (timeoutUs - el) / 1000U;
        if (remMs < 1U) remMs = 1U;
        if (remMs > 5U) remMs = 5U;
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(remMs));
    }
}

static void simTask(void *) {
    s_cmdUs     = (uint32_t *)calloc(TotalSteps, sizeof(uint32_t));
    s_confirmUs = (uint16_t *)calloc(TotalSteps, sizeof(uint16_t));
    s_flags     = (uint8_t  *)calloc(TotalSteps, sizeof(uint8_t));
    s_simTask = xTaskGetCurrentTaskHandle();
    s_bootId    = (uint64_t(fc_boot_epoch()) << 32) | fc_boot_epoch();
    uint32_t previewSeq = 0;
    uint32_t lastHelloUs = 0;
    bool armed = false;

    for (;;) {
        if (!s_running && !s_finished) {
            uint32_t now = uint32_t(esp_timer_get_time());
            if (fc_radio_online() && now - lastHelloUs >= 20000U && s_enabled) {
                lastHelloUs = now;
                uint8_t adv[64];
                /* Always send MR_HELLO to keep G's m_hello_timeout alive and resync session on restart. */
                uint8_t h[64] = {};
                MrFrameProfile(h, MR_HELLO, 0, 0, Profile);
                MrPut64(h + 32, s_bootId);
                MrPut32(h + 40, MR_WAIT_START);
                MrPut32(h + 44, 0);
                MrPut64(h + 48, s_session);
                MrPut32(h + 56, 2U); /* key_ready = 1 */
                MrSealFor(h, 0);
                sendToG(h, 64);
                armed = false;
                for (unsigned w = 0; w < 6; ++w) {
                    delay(1);
                    portENTER_CRITICAL(&s_mux); memcpy(adv, s_adv, 64); portEXIT_CRITICAL(&s_mux);
                    uint8_t t = MrFrameType(adv);
                    if (t == MR_PREPARED || t == MR_ARMED) {
                        uint64_t sess = MrGet64(adv + 8);
                        if (sess) s_session = sess;
                        armed = (t == MR_ARMED);
                        if (armed) break;
                    }
                }
                if (armed && s_session) {
                    uint8_t pv[64] = {};
                    MrFrameProfile(pv, MR_PREVIEW, s_session, ++previewSeq, Profile);
                    /* Zero preview state matching LIVE52_BENCH=1 step 0 */
                    MrPut32(pv + 52, s_wantStart ? 1U : 0U);
                    MrSealFor(pv, s_session);
                    sendToG(pv, 64);
                    if (s_wantStart) {
                        for (unsigned w = 0; w < 250; ++w) {
                            delay(1);
                            portENTER_CRITICAL(&s_mux); memcpy(adv, s_adv, 64); portEXIT_CRITICAL(&s_mux);
                            if (MrFrameType(adv) == MR_START && MrGet64(adv + 8) == s_session) {
                                s_wantStart = false;
                                s_running = true;
                                s_started = true;
                                s_startUs = uint32_t(esp_timer_get_time());
                                break;
                            }
                            if ((w % 20U) == 19U) {
                                uint8_t hk[64] = {};
                                MrFrameProfile(hk, MR_HELLO, 0, 0, Profile);
                                MrPut64(hk + 32, s_bootId);
                                MrPut32(hk + 40, MR_WAIT_START);
                                MrPut32(hk + 44, 0);
                                MrPut64(hk + 48, s_session);
                                MrPut32(hk + 56, 2U);
                                MrSealFor(hk, 0);
                                sendToG(hk, 64);
                            }
                        }
                        if (s_running) break;
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

    /* Run strict 4096-step 20 ms schedule replay. */
    uint64_t nextDueUs = esp_timer_get_time() + 10000ULL;
    for (unsigned step = 0; step < TotalSteps; ++step) {
        if (!s_enabled || g_gm.error || g_motor_test.error) {
            s_failReason = g_motor_test.error ? g_motor_test.error : (g_gm.error ? g_gm.error : 900);
            s_failStep = step + 1;
            break;
        }
        int64_t wait = int64_t(nextDueUs - esp_timer_get_time());
        if (wait > 2000) vTaskDelay(pdMS_TO_TICKS(uint32_t((wait - 1000) / 1000)));
        while (int64_t(nextDueUs - esp_timer_get_time()) > 0) { /* spin < 2 ms for sub-10 us accuracy */ }
        uint64_t tSample64 = esp_timer_get_time();
        uint16_t sampleTick = uint16_t(tSample64);
        if (tSample64 > nextDueUs + s_periodUs) { ++s_skipped; nextDueUs = tSample64; }
        nextDueUs += s_periodUs;

        int32_t y_pos = kPublicY[step % 24U][0];
        int32_t y_ang = kPublicY[step % 24U][1];
        uint8_t flags = 0;

        /* Clear any stale queued reply. */
        uint8_t rep[64];
        while (xQueueReceive(s_fromG, rep, 0) == pdTRUE) {}

        auto sendMeas = [&]() {
            uint8_t m[64] = {};
            MrFrameProfile(m, MR_MEAS, s_session, step, Profile);
            MrPut32(m + MR_DATA_OFFSET, uint32_t(y_pos));
            MrPut32(m + MR_DATA_OFFSET + 4, uint32_t(y_ang));
            MrPut16(m + MR_DATA_OFFSET + 8, sampleTick);
            MrSealFor(m, s_session);
            sendToG(m, MrFrameBytes(MR_MEAS));
        };

        uint32_t tSendMeasUs = 0, tRxResUs = 0, tSendRdUs = 0;
        s_pTakeMeas = s_pResReply = s_pTakeRd = s_pCnfReply = 0;
        s_pT0 = uint32_t(tSample64);
        s_pdbgCur = step < PhaseDbgCap ? step : PhaseDbgCap;
        sendMeas();
        tSendMeasUs = uint32_t(esp_timer_get_time() - tSample64);
        if (!waitReply(rep, SimWaitUs)) {
            s_failReason = g_motor_test.error ? g_motor_test.error : 901;
            s_failStep = step + 1;
            break;
        }
        if (MrFrameType(rep) == MR_RESEND_MEAS) {
            flags |= 1U;
            ++s_retries;
            /* Fetch ack slot and re-send MR_MEAS (matches motor_remote.c). */
            uint8_t rd[64] = {};
            MrFrameProfile(rd, MR_READ, s_session, step, Profile);
            MrSealFor(rd, s_session);
            sendToG(rd, MrFrameBytes(MR_READ));
            delayMicroseconds(150);
            sendMeas();
            if (!waitReply(rep, SimWaitUs)) {
                s_failReason = g_motor_test.error ? g_motor_test.error : 902;
                s_failStep = step + 1;
                break;
            }
        }
        tRxResUs = uint32_t(esp_timer_get_time() - tSample64);
        uint32_t cmdUs = tRxResUs;
        if (!MrValidProfile(rep, MR_RESULT, s_session, step, Profile)) {
            s_failReason = 903; s_failStep = step + 1; break;
        }
        int64_t u_q32 = int64_t(MrGet64(rep + MR_DATA_OFFSET));

        /* MR_READ -> expect MR_CONFIRM (or MR_RESEND_READ -> MR_REPLAY -> MR_RESULT -> MR_READ -> MR_CONFIRM) */
        uint8_t rd[64] = {};
        MrFrameProfile(rd, MR_READ, s_session, step, Profile);
        MrSealFor(rd, s_session);
        sendToG(rd, MrFrameBytes(MR_READ));
        tSendRdUs = uint32_t(esp_timer_get_time() - tSample64);
        if (!waitReply(rep, SimWaitUs)) {
            s_failReason = g_motor_test.error ? g_motor_test.error : 904;
            s_failStep = step + 1;
            break;
        }
        if (MrFrameType(rep) == MR_RESEND_READ) {
            flags |= 2U;
            ++s_retries;
            uint8_t rp[64] = {};
            MrFrameProfile(rp, MR_REPLAY, s_session, step, Profile);
            MrPut64(rp + MR_DATA_OFFSET, MR_READ);
            MrSealFor(rp, s_session);
            sendToG(rp, MrFrameBytes(MR_REPLAY));
            if (!waitReply(rep, SimWaitUs) || !MrValidProfile(rep, MR_RESULT, s_session, step, Profile)) {
                s_failReason = g_motor_test.error ? g_motor_test.error : 905;
                s_failStep = step + 1;
                break;
            }
            u_q32 = int64_t(MrGet64(rep + MR_DATA_OFFSET));
            sendToG(rd, MrFrameBytes(MR_READ));
            if (!waitReply(rep, SimWaitUs)) {
                s_failReason = g_motor_test.error ? g_motor_test.error : 906;
                s_failStep = step + 1;
                break;
            }
        }
        if (!MrValidProfile(rep, MR_CONFIRM, s_session, step, Profile) ||
            int64_t(MrGet64(rep + MR_DATA_OFFSET)) != u_q32) {
            s_failReason = 907; s_failStep = step + 1; break;
        }
        uint32_t confUs = uint32_t(esp_timer_get_time() - tSample64);
        if (step < PhaseDbgCap) {
            s_phaseDbg[step] = {
                uint16_t(tSample64 % 1000ULL), uint16_t(tSendMeasUs),
                uint16_t(s_pTakeMeas), uint16_t(s_pResReply), uint16_t(tRxResUs),
                uint16_t(tSendRdUs), uint16_t(s_pTakeRd), uint16_t(s_pCnfReply), uint16_t(confUs),
                uint32_t(tSample64)
            };
        }

        if (cmdUs >= 9000U) {
            flags |= 4U;
            ++s_over9ms;
            if (!s_firstOver9) s_firstOver9 = step + 1;
        }
        if (cmdUs >= 10000U) ++s_over10ms;
        if (cmdUs >= 12000U) ++s_over12ms;
        if (cmdUs >= 15000U) ++s_over15ms;
        if (cmdUs >= 20000U) ++s_over20ms;
        if (cmdUs > s_maxCmd) { s_maxCmd = cmdUs; s_worstRow = step + 1; }
        if (cmdUs < s_minCmd) s_minCmd = cmdUs;
        if (s_cmdUs) s_cmdUs[step] = cmdUs;
        if (s_confirmUs) s_confirmUs[step] = uint16_t(confUs > 65535U ? 65535U : confUs);
        if (s_flags) s_flags[step] = flags;

        /* Wait until exact s_applyUs apply boundary (10,000 us default; tunable in diag_full). */
        uint64_t tApply = tSample64 + uint64_t(s_applyUs);
        int64_t wApply = int64_t(tApply - esp_timer_get_time());
        if (wApply > 2000) vTaskDelay(pdMS_TO_TICKS(uint32_t((wApply - 1000) / 1000)));
        while (int64_t(tApply - esp_timer_get_time()) > 0) {}
        uint16_t boundaryTick = uint16_t(esp_timer_get_time());
        uint16_t resultTick = uint16_t(sampleTick + (cmdUs < 65535U ? cmdUs : 65534U));
        uint32_t supply = 12000U;
        int32_t pwm = MrDrivePwm(u_q32, supply);

        uint8_t ap[64] = {};
        MrFrameProfile(ap, MR_APPLIED, s_session, step, Profile);
        MrPut64(ap + MR_DATA_OFFSET, uint64_t(u_q32));
        MrPut16(ap + MR_DATA_OFFSET + 8, boundaryTick);
        MrPut32(ap + MR_DATA_OFFSET + 10, uint32_t(pwm));
        MrPut32(ap + MR_DATA_OFFSET + 14, supply);
        MrPut16(ap + MR_DATA_OFFSET + 18, resultTick);
        MrSealFor(ap, s_session);
        sendToG(ap, MrFrameBytes(MR_APPLIED));
#if defined(FC_DIAG_FULL) && FC_DIAG_FULL
        {
            uint32_t tw0 = uint32_t(esp_timer_get_time());
            while (Gateway_State() != GW_FLOW_READY && uint32_t(esp_timer_get_time()) - tw0 < 40000U && !g_motor_test.error) {
                vTaskDelay(pdMS_TO_TICKS(1));
            }
            if (Gateway_State() == GW_FLOW_READY) {
                uint32_t cyc = uint32_t(esp_timer_get_time() - tSample64);
                s_cycSum += cyc; ++s_cycCnt;
                if (cyc > s_maxCyc) s_maxCyc = cyc;
                if (cyc >= 20000U) ++s_cycOver20;
                if (cyc >= 25000U) ++s_cycOver25;
                if (cyc >= 30000U) ++s_cycOver30;
            }
        }
#endif
        s_doneSteps = step + 1;
    }
    s_endUs = uint32_t(esp_timer_get_time());
    s_running = false;
    s_finished = true;
    /* Print summary line immediately once complete */
    Serial.printf("REPLAY_DONE steps=%u/%u fail=%u fail_step=%u gw_err=%u m_err=%u\n",
                  unsigned(s_doneSteps), TotalSteps, unsigned(s_failReason),
                  unsigned(s_failStep), unsigned(g_gateway_records.first_error),
                  unsigned(g_motor_test.error));
    vTaskDelete(nullptr);
}

static void printSummary() {
    uint32_t n = s_doneSteps;
    uint32_t p50 = 0, p95 = 0, p99 = 0, p999 = 0;
    uint64_t sum = 0;
    if (n && s_cmdUs) {
        static uint32_t sorted[TotalSteps];
        memcpy(sorted, s_cmdUs, n * sizeof(uint32_t));
        std::sort(sorted, sorted + n);
        for (uint32_t i = 0; i < n; ++i) sum += sorted[i];
        p50  = sorted[n * 50 / 100];
        p95  = sorted[n * 95 / 100];
        p99  = sorted[n * 99 / 100];
        p999 = sorted[(n * 999) / 1000];
    }
    Serial.printf(
        "REPLAY run=%u fin=%u steps=%u/%u fail=%u fail_step=%u gw_err=%u m_err=%u "
        "min=%u avg=%u p50=%u p95=%u p99=%u p999=%u max=%u worst=%u "
        "over9=%u over10=%u over12=%u over15=%u first9=%u over20=%u cyc_avg=%u cyc_max=%u cyc_o20=%u cyc_o25=%u cyc_o30=%u retry=%u skip=%u "
        "gw_cmd_max=%u gw_prep_max=%u gw_gap_min=%u gw_retry=%u "
        "ref_cnt=%u ref_min=%u ref_max=%u ref_avg=%u ref_empty=%u ref_minstk=%u ref_inv=%u\n",
        unsigned(s_running), unsigned(s_finished), unsigned(n), TotalSteps,
        unsigned(s_failReason), unsigned(s_failStep),
        unsigned(g_gateway_records.first_error), unsigned(g_motor_test.error),
        n ? unsigned(s_minCmd) : 0U, n ? unsigned(sum / n) : 0U,
        unsigned(p50), unsigned(p95), unsigned(p99), unsigned(p999),
        unsigned(s_maxCmd), unsigned(s_worstRow),
        unsigned(s_over9ms), unsigned(s_over10ms), unsigned(s_over12ms), unsigned(s_over15ms), unsigned(s_firstOver9), unsigned(s_over20ms), s_cycCnt ? unsigned(s_cycSum / s_cycCnt) : 0U, unsigned(s_maxCyc), unsigned(s_cycOver20), unsigned(s_cycOver25), unsigned(s_cycOver30),
        unsigned(s_retries), unsigned(s_skipped),
        unsigned(g_motor_budget.max_command_us), unsigned(g_motor_budget.max_prepare_us),
        unsigned(g_motor_budget.min_gap_us), unsigned(g_motor_budget.retry_count),
        unsigned(g_gateway_refill_timing.count), unsigned(g_gateway_refill_timing.min_us),
        unsigned(g_gateway_refill_timing.max_us),
        g_gateway_refill_timing.count ? unsigned(g_gateway_refill_timing.sum_us / g_gateway_refill_timing.count) : 0U,
        unsigned(g_gateway_refill_timing.empty_before_next),
        unsigned(g_gateway_refill_timing.min_stock_before_next),
        unsigned(g_gateway_refill_timing.invalid));
}
} /* namespace */

extern "C" {
void GmFreeze(unsigned reason, unsigned phase, unsigned row) {
    if (!g_gm_failure.reason) {
        g_gm_failure.reason = reason;
        g_gm_failure.phase  = phase;
        g_gm_failure.row    = row;
    }
}
void GmStop(void) { s_enabled = false; }
int GmInit(void) {
    if (!s_toG) {
        s_toG   = xQueueCreate(8, sizeof(Msg));
        s_fromG = xQueueCreate(1, 64);
        s_enabled = true;
        xTaskCreatePinnedToCore(simTask, "sim-m", 8192, nullptr, 17, nullptr, 1);
    }
    return 0;
}
int GmTake(uint8_t frame[64]) {
    if (!s_enabled || !s_toG) return -1;
    Msg m;
    if (xQueueReceive(s_toG, &m, 0) != pdTRUE) return 0;
    memcpy(frame, m.frame, 64);
    if (s_pdbgCur < PhaseDbgCap) {
        uint8_t t = MrFrameType(frame);
        uint32_t dt = uint32_t(esp_timer_get_time()) - s_pT0;
        if (t == MR_MEAS && !s_pTakeMeas) s_pTakeMeas = dt;
        else if (t == MR_READ && !s_pTakeRd) s_pTakeRd = dt;
    }
    g_gm_taken_cs_us = uint16_t(m.end_us);
    return 1;
}
int GmReply(const uint8_t frame[64], int ready) {
    if (!s_enabled) return -1;
    portENTER_CRITICAL(&s_mux); memcpy(s_adv, frame, 64); portEXIT_CRITICAL(&s_mux);
    if (ready && s_fromG) {
        if (s_pdbgCur < PhaseDbgCap) {
            uint8_t t = MrFrameType(frame);
            uint32_t dt = uint32_t(esp_timer_get_time()) - s_pT0;
            if (t == MR_RESULT && !s_pResReply) s_pResReply = dt;
            else if (t == MR_CONFIRM && !s_pCnfReply) s_pCnfReply = dt;
        }
        uint8_t tmp[64]; memcpy(tmp, frame, 64);
        xQueueOverwrite(s_fromG, tmp);
        if (s_simTask) { xTaskNotifyGive(s_simTask); taskYIELD(); }
    }
    return 0;
}
void GmCSIRQ(void) {}
void GmDmaIRQ(void) {}
void GmErrorIRQ(void) {}

void SimM_Cli(const char *cmd) {
    if (!strcmp(cmd, "replay start")) {
        if (s_running || s_finished) { Serial.println("ERR already run; send reset first"); return; }
        s_wantStart = true;
        Serial.println("OK replay armed");
    } else if (!strcmp(cmd, "replay info")) {
        printSummary();
    } else if (!strncmp(cmd, "replay period ", 14)) {
        unsigned ms = strtoul(cmd + 14, nullptr, 10);
#if defined(FC_DIAG_FULL) && FC_DIAG_FULL
        if (ms >= 15U && ms <= 50U && !s_running) { s_periodUs = ms * 1000U; Serial.printf("OK period=%u us\n", unsigned(s_periodUs)); }
        else Serial.println("ERR period 15..50 while stopped");
#else
        (void)ms; Serial.println("ERR diag_full only");
#endif
    } else if (!strncmp(cmd, "replay apply ", 13)) {
        unsigned ms = strtoul(cmd + 13, nullptr, 10);
#if defined(FC_DIAG_FULL) && FC_DIAG_FULL
        if (ms >= 10U && ms <= 18U && !s_running) { s_applyUs = ms * 1000U; Serial.printf("OK apply=%u us\n", unsigned(s_applyUs)); }
        else Serial.println("ERR apply 10..18 while stopped");
#else
        (void)ms; Serial.println("ERR diag_full only");
#endif
    } else if (!strcmp(cmd, "replay phase")) {
        uint32_t cnt = s_doneSteps < PhaseDbgCap ? s_doneSteps : PhaseDbgCap;
        for (uint32_t i = 0; i < cnt; ++i) {
            const PhaseDbg &d = s_phaseDbg[i];
            Serial.printf("PH %u t0mod=%u sm=%u tm=%u rr=%u xr=%u sr=%u tr=%u cr=%u xc=%u\n",
                          unsigned(i + 1), unsigned(d.t0mod), unsigned(d.sendMeas),
                          unsigned(d.takeMeas), unsigned(d.resReply), unsigned(d.rxRes),
                          unsigned(d.sendRd), unsigned(d.takeRd), unsigned(d.cnfReply), unsigned(d.rxCnf));
        }
        Serial.println("PH_END");
    } else if (!strncmp(cmd, "replay dump ", 12)) {
        unsigned start = 0, cnt = 0;
        if (sscanf(cmd + 12, "%u %u", &start, &cnt) != 2 || !s_cmdUs || start >= s_doneSteps) {
            Serial.println("ERR bad range"); return;
        }
        if (cnt > 256) cnt = 256;
        if (start + cnt > s_doneSteps) cnt = s_doneSteps - start;
        for (unsigned i = start; i < start + cnt; ++i) {
            Serial.printf("R %u %u %u %u\n", i + 1, unsigned(s_cmdUs[i]), unsigned(s_confirmUs[i]), unsigned(s_flags[i]));
        }
        Serial.println("END");
    }
}
} /* extern "C" */
#endif
