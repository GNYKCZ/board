#include "gateway.h"
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
#include "gateway_config.h"
#include "board.h"
#include "timebase.h"
#include "records.h"
#include "usart1_debug.h"
#include "usart2_p1.h"
#include "spi2_p2.h"
#include "field.h"
#include "wire.h"
#include "r3_v45_types.h"
#include "three_board_test.h"
#if GW_ENABLE_MOTOR_SPI
#include "motor_test.h"
#endif
#include "../../Build/r3_v45/gateway_fixture.inc"
#include <string.h>

R3GatewayState g_r3_gateway;
volatile GatewayCommand g_gateway_command;
uint16_t g_r3_fault_step;
int8_t g_r3_last_error;
uint32_t g_r3_diag_code;
#if LIVE52_BENCH
uint8_t g_r3_tamper_mode;
uint16_t g_r3_tamper_step = 50U;
#endif
#if GW_LIVE_REFILL_TRACE
GatewayRefillTiming g_gateway_refill_timing;
#endif

static uint8_t r3_p1_tx[R3_SPI_BUF_BYTES], r3_p1_rx[R3_SPI_BUF_BYTES];
static uint8_t r3_p2_tx[R3_SPI_BUF_BYTES], r3_p2_rx[R3_SPI_BUF_BYTES];
static enum GatewayFlow r3_flow;
static uint8_t r3_meas_pending, r3_output_ready, r3_fb_pending;
static uint8_t r3_precomp_armed, r3_precomp_done;
static uint8_t r3_committed, r3_s05_started, r3_s05_p1_sent, r3_s05_p2_step;
static uint8_t r3_r6_p1_sent, r3_r6_p2_step;
static uint8_t r3_p1_rx_armed, r3_p1_rx_done;
static uint16_t r3_p1_rx_len;
static uint32_t r3_p1_rx_started;
static uint8_t r3_p2_busy, r3_p2_done; /* 0=idle, 1=tx, 2=rx */
static uint8_t r3_substep, r3_terminal_state;
static uint32_t r3_terminal_started;
static int32_t r3_meas_q16[R3_NM];
static int64_t r3_output_q32;
static uint64_t r3_output_step;
static uint16_t r3_init_ticks[5], r3_init_attempts[4];

static size_t r3_spi2_frame_len(const uint8_t *buf, size_t max_len)
{
    uint16_t plen;
    size_t flen;
    if (buf == NULL || max_len < R3_FRAME_HDR_BYTES + R3_FRAME_CRC_BYTES) { return max_len; }
    plen = (uint16_t)(((uint16_t)buf[6] << 8) | (uint16_t)buf[7]);
    flen = (size_t)R3_FRAME_HDR_BYTES + (size_t)plen + (size_t)R3_FRAME_CRC_BYTES;
    if (flen >= R3_FRAME_HDR_BYTES + R3_FRAME_CRC_BYTES && flen <= max_len) { return flen; }
    return max_len;
}

#if LIVE52_BENCH
static void r3_tamper_flip_and_reseal(uint8_t *buf, size_t len, size_t byte_off)
{
    uint16_t crc;
    if (buf == NULL || len < R3_FRAME_HDR_BYTES + R3_FRAME_CRC_BYTES || byte_off >= len - 2U) { return; }
    buf[byte_off] ^= 0x01U;
    crc = wire_crc16_ccitt_false(buf, len - 2U);
    buf[len - 2U] = (uint8_t)(crc >> 8);
    buf[len - 1U] = (uint8_t)(crc & 0xFFU);
}
#endif

static void r3_gw_arm_p1_rx(uint16_t len, uint32_t now)
{
    r3_p1_rx_done = 0U;
    r3_p1_rx_len = 0U;
    if (GatewayUart2_Receive(r3_p1_rx, len) == 0) {
        r3_p1_rx_armed = 1U;
        r3_p1_rx_started = now;
    } else {
        r3_p1_rx_armed = 0U;
    }
}

static void r3_gw_broadcast_abort(int8_t err, uint32_t now)
{
    size_t len = 0U;
    uint32_t t0 = g_gateway_ms;
    if (g_r3_last_error == 0) {
        g_r3_last_error = err;
        g_r3_fault_step = g_r3_gateway.step;
    }
    g_r3_diag_code = ((uint32_t)g_r3_gateway.phase << 24) |
                     ((uint32_t)((unsigned)(-err) & 0xFFU) << 16) |
                     ((uint32_t)((unsigned)g_spi2_p2.error & 0xFFU) << 8) |
                     ((uint32_t)((unsigned)g_gateway_uart_error & 0xFFU));
    r3_gw_abort(&g_r3_gateway, err);
    if (r3_gw_build_control_msg(&g_r3_gateway, R3_MSG_ABORT, r3_p1_tx, sizeof(r3_p1_tx), &len) == R3_OK) {
        memcpy(r3_p2_tx, r3_p1_tx, len);
        if (g_gateway_uart_error == GW_UART_OK && g_gateway_uart_tx != GW_UART_ACTIVE) {
            (void)GatewayUart2_Send(r3_p1_tx, (uint16_t)len);
        }
        if (g_spi2_p2.state == SPI2_IDLE || g_spi2_p2.state == SPI2_DONE) {
            (void)SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len, now, 3U);
        }
        while ((g_gateway_uart_tx == GW_UART_ACTIVE ||
                (g_spi2_p2.state >= SPI2_WAIT_READY && g_spi2_p2.state <= SPI2_ACTIVE)) &&
               (uint32_t)(g_gateway_ms - t0) < 3U) {
            if (g_spi2_p2.state >= SPI2_WAIT_READY && g_spi2_p2.state <= SPI2_ACTIVE) {
                SPI2P2_Poll(g_gateway_ms);
            }
        }
    }
    r3_p1_rx_armed = r3_p1_rx_done = 0U;
    r3_p2_busy = r3_p2_done = 0U;
    r3_meas_pending = r3_output_ready = r3_fb_pending = 0U;
    r3_flow = GW_FLOW_FAULT;
    g_gateway_business_records.fault_phase = GW_FLOW_FAULT;
    g_gateway_business_records.first_error = (uint32_t)(-err);
}

static void r3_gw_reset_io_state(void)
{
    r3_meas_pending = r3_output_ready = r3_fb_pending = 0U;
    r3_precomp_armed = r3_precomp_done = 0U;
    r3_committed = r3_s05_started = r3_s05_p1_sent = r3_s05_p2_step = 0U;
    r3_r6_p1_sent = r3_r6_p2_step = 0U;
    r3_p1_rx_armed = r3_p1_rx_done = 0U;
    r3_p1_rx_len = 0U;
    r3_p2_busy = r3_p2_done = 0U;
    r3_substep = 0U;
    r3_terminal_state = 0U;
    g_r3_fault_step = 0U;
    g_r3_last_error = 0;
    memset(r3_init_ticks, 0, sizeof(r3_init_ticks));
    memset(r3_init_attempts, 0, sizeof(r3_init_attempts));
}

void Gateway_Init(void)
{
    Records_Init();
    memset((void *)&g_gateway_command, 0, sizeof(g_gateway_command));
    memset(&g_r3_gateway, 0, sizeof(g_r3_gateway));
    r3_gw_reset_io_state();
    r3_flow = GW_FLOW_OFF;
    if (GatewayBoard_Init() != 0) { Records_Fail(1U); Records_Freeze(); return; }
    if (field_self_test() != 0U || wire_self_test() != 0U) { Records_Fail(3U); Records_Freeze(); return; }
    if (GatewayUart2_Init() != 0 || SPI2P2_Init() != 0) { Records_Fail(4U); Records_Freeze(); return; }
    g_spi2_p2.synchronized = 1U;
    g_gateway_records.status = GW_READY;
#if GW_TEST_THREE_BOARD
    Records_Progress(PROGRESS_INIT);
#if GW_ENABLE_MOTOR_SPI
    if (MotorTest_Init(g_gateway_ms) != 0)
#else
    if (ThreeBoardTest_Prepare(g_gateway_ms) != 0)
#endif
    { Records_Fail(4U); Records_Freeze(); return; }
#endif
}

int Gateway_LoadSession(const GatewaySessionConfig *config, const GatewayLinkDriver *driver, uint32_t now)
{
    int32_t zero_x[R3_NO] = {0, 0};
    int rc;
    (void)config; (void)driver; (void)now;
    /* Preserve verified Stage 0 across pre-commit M-link startup retries. */
    if (g_r3_gateway.phase == R3_GW_S05_SEND_INIT && !r3_committed && r3_s05_started == 0U) {
        r3_flow = GW_FLOW_READY;
        g_gateway_records.status = GW_RUNNING;
        return 0;
    }
    r3_gw_reset_io_state();
    if (GatewayUart2_Init() != 0 || SPI2P2_Init() != 0) { r3_flow = GW_FLOW_FAULT; return -1; }
    g_spi2_p2.synchronized = 1U;
    rc = r3_gw_init(&g_r3_gateway, (uint16_t)R3_STEPS_DEFAULT,
                    &r3_gw_delta, &r3_gw_alpha, r3_gw_L_q30,
                    r3_gw_key_p1, r3_gw_key_p2, r3_gw_key_mask,
                    0U, zero_x, 0);
    if (rc != R3_OK) { r3_flow = GW_FLOW_FAULT; return -1; }
#if GW_LIVE_REFILL_TRACE
    memset(&g_gateway_refill_timing, 0, sizeof(g_gateway_refill_timing));
    g_gateway_refill_timing.min_stock_before_next = 1U;
#endif
    g_gateway_business_records.min_stock = 1U;
    g_gateway_business_records.first_error = 0U;
    g_gateway_records.status = GW_RUNNING;
    r3_flow = GW_FLOW_BIND;
    return 0;
}

void Gateway_StopSession(void)
{
    if (g_r3_gateway.phase == R3_GW_S05_SEND_INIT && !r3_committed && r3_s05_started == 0U) {
        if (g_gateway_records.status != GW_FAIL && g_gateway_records.status != GW_PASS) {
            g_gateway_records.status = GW_READY;
        }
        return;
    }
    GatewayUart2_Stop();
    SPI2P2_Stop();
    r3_flow = GW_FLOW_STOPPED;
    if (g_gateway_records.status != GW_FAIL && g_gateway_records.status != GW_PASS) {
        g_gateway_records.status = GW_READY;
    }
}

void Gateway_RenewStartupWait(uint32_t now) { (void)now; }

int Gateway_R3SeedInitial(const int32_t preview_state[4], uint32_t now)
{
    uint8_t warm;
    int32_t x0[R3_NO];
    int rc;
    (void)now;
    if (preview_state == NULL || g_r3_gateway.phase != R3_GW_S05_SEND_INIT || r3_s05_started != 0U) {
        return -1;
    }
    warm = (preview_state[0] != 0 || preview_state[1] != 0) ? 1U : 0U;
    x0[0] = preview_state[0];
    x0[1] = preview_state[1];
    rc = r3_gw_s05_configure_initial(&g_r3_gateway, warm, x0, preview_state[2]);
    if (rc != R3_OK) {
        r3_gw_broadcast_abort((int8_t)rc, g_gateway_ms);
        return -1;
    }
    r3_init_ticks[0] = Timebase_Microseconds();
    r3_s05_started = 1U;
    r3_s05_p1_sent = 0U;
    r3_s05_p2_step = 0U;
    r3_flow = GW_FLOW_PRELOAD;
    return 0;
}

int Gateway_R3ReadyToRun(void)
{
    return (r3_s05_started == 2U && g_r3_gateway.phase == R3_GW_R3_SEND_FM && r3_flow == GW_FLOW_READY) ? 1 : 0;
}

void Gateway_R3CommitStartup(void)
{
    r3_committed = 1U;
}

int Gateway_R3TerminalBegin(uint32_t now)
{
    size_t len = 0U;
    int rc;
    if (g_r3_gateway.phase != R3_GW_DONE || r3_terminal_state != 0U) { return -1; }
    rc = r3_gw_build_control_msg(&g_r3_gateway, R3_MSG_DONE, r3_p1_tx, sizeof(r3_p1_tx), &len);
    if (rc != R3_OK) { return -1; }
    memcpy(r3_p2_tx, r3_p1_tx, len);
    if (GatewayUart2_Send(r3_p1_tx, (uint16_t)len) != 0) { return -1; }
    if (SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len, now, 100U) != 0) { return -1; }
    r3_terminal_state = 1U;
    r3_terminal_started = now;
    return 0;
}

int Gateway_R3TerminalPoll(uint32_t now)
{
    if (r3_terminal_state == 0U) { return 0; }
    if (r3_terminal_state == 2U) { return 1; }
    if (g_gateway_uart_error != GW_UART_OK || g_spi2_p2.state == SPI2_FAULT ||
        (uint32_t)(now - r3_terminal_started) >= 100U) {
        return -1;
    }
    if (g_gateway_uart_tx == GW_UART_DONE && g_spi2_p2.state == SPI2_DONE) {
        r3_terminal_state = 2U;
        return 1;
    }
    return 0;
}

unsigned Gateway_R3BootStage(void)
{
    return (unsigned)g_r3_gateway.phase;
}

void Gateway_R3InitialTiming(uint16_t ticks[5], uint16_t attempts[4], uint32_t *stage)
{
    memcpy(ticks, r3_init_ticks, sizeof(r3_init_ticks));
    memcpy(attempts, r3_init_attempts, sizeof(r3_init_attempts));
    if (stage != NULL) { *stage = (uint32_t)(r3_s05_started == 2U ? 5U : r3_s05_started); }
}

int Gateway_SubmitMeasurement(uint64_t step, const int32_t y_q16[2], uint32_t sample_ms, uint32_t now)
{
    (void)now;
    if (y_q16 == NULL || r3_flow != GW_FLOW_READY || r3_meas_pending ||
        g_r3_gateway.phase != R3_GW_R3_SEND_FM) {
        return -1;
    }
    r3_meas_q16[0] = y_q16[0];
    r3_meas_q16[1] = y_q16[1];
    r3_output_step = step;
    r3_meas_pending = 1U;
    r3_output_ready = 0U;
    r3_precomp_armed = 0U;
    r3_precomp_done = 0U;
    g_gateway_business_records.sample_ms = sample_ms;
    g_gateway_business_records.step = step;
    Records_TraceBegin(step, y_q16, sample_ms, 20U);
    r3_flow = GW_FLOW_ROUND;
    return 0;
}

int Gateway_TakeOutput(uint64_t *step, int64_t *output_q32, uint32_t now)
{
    (void)now;
    if (r3_flow == GW_FLOW_FAULT) { return -1; }
    if (!r3_output_ready) { return 0; }
    if (step != NULL) { *step = r3_output_step; }
    if (output_q32 != NULL) { *output_q32 = r3_output_q32; }
    r3_output_ready = 0U;
    return 1;
}

int Gateway_ConfirmApplied(uint64_t step, int accepted, uint32_t now)
{
    if (!accepted) { r3_gw_broadcast_abort(R3_ERR_ABORTED, now); return -1; }
    return Gateway_ConfirmAppliedQ32(step, r3_output_q32, now);
}

int Gateway_PrepareDriveMasks(uint64_t step, uint64_t epoch, uint32_t now)
{
    (void)step; (void)epoch; (void)now;
    r3_precomp_armed = 1U;
    return 0;
}

int Gateway_ConfirmAppliedQ32(uint64_t step, int64_t applied_q32, uint32_t now)
{
    int rc;
    if (step != r3_output_step) { return -1; }
    if (g_r3_gateway.phase == R3_GW_DONE) {
        r3_flow = GW_FLOW_DONE;
        return 0;
    }
    if (g_r3_gateway.phase != R3_GW_R6_SEND_FB) { return -1; }
    rc = r3_gw_r6_prepare_feedback(&g_r3_gateway, applied_q32);
    if (rc != R3_OK) {
        r3_gw_broadcast_abort((int8_t)rc, now);
        return -1;
    }
    r3_fb_pending = 1U;
    r3_r6_p1_sent = 0U;
    r3_r6_p2_step = 0U;
    r3_flow = GW_FLOW_MAINTENANCE;
    return 0;
}

#if LIVE52_RECEIPT
int Gateway_ConfirmVoltage(uint64_t step, uint64_t epoch, int32_t applied_q16, uint32_t now)
{
    (void)epoch;
    return Gateway_ConfirmAppliedQ32(step, ((int64_t)applied_q16) << 16, now);
}
#else
int Gateway_ConfirmDriveApplied(uint64_t step, uint64_t epoch, int32_t delta_q16, int32_t r_delta_q16, uint32_t now)
{
    (void)epoch; (void)delta_q16; (void)r_delta_q16;
    return Gateway_ConfirmAppliedQ32(step, r3_output_q32, now);
}
#endif

enum GatewayFlow Gateway_State(void)
{
    return r3_flow;
}

static int r3_gw_poll_p1_rx(uint32_t now, uint32_t timeout_ms)
{
    if (!r3_p1_rx_armed) { return 0; }
    if (g_gateway_uart_error != GW_UART_OK) {
        r3_p1_rx_armed = 0U;
        return -1;
    }
    if (g_gateway_uart_rx == GW_UART_DONE) {
        r3_p1_rx_armed = 0U;
        r3_p1_rx_done = 1U;
        r3_p1_rx_len = g_gateway_uart_rx_received;
        return 1;
    }
    if ((uint32_t)(now - r3_p1_rx_started) >= timeout_ms) {
        r3_p1_rx_armed = 0U;
        return -2;
    }
    return 0;
}

static int r3_gw_drive_step(uint32_t now)
{
    size_t len1 = 0U, len2 = 0U;
    int rc, p1s;

    if (r3_flow == GW_FLOW_FAULT) { return 0; }

    /* Idle-window background precomputation of Y_{k+1}^prep after MR_CONFIRM, before ACK. */
    if (r3_flow == GW_FLOW_APPLY && !r3_output_ready && r3_precomp_armed && !r3_precomp_done) {
        r3_precomp_done = 1U;
        if (g_r3_gateway.step < g_r3_gateway.total_steps) {
            uint16_t t0 = Timebase_Microseconds();
            rc = r3_gw_precompute_step(&g_r3_gateway, (uint16_t)(g_r3_gateway.step + 1U));
            if (rc != R3_OK) { r3_gw_broadcast_abort((int8_t)rc, now); return 1; }
#if GW_LIVE_REFILL_TRACE
            {
                uint32_t dt = (uint16_t)(Timebase_Microseconds() - t0);
                if (g_gateway_refill_timing.count == 0U || dt < g_gateway_refill_timing.min_us) {
                    g_gateway_refill_timing.min_us = dt;
                }
                if (dt > g_gateway_refill_timing.max_us) { g_gateway_refill_timing.max_us = dt; }
                g_gateway_refill_timing.sum_us += dt;
                ++g_gateway_refill_timing.count;
            }
#else
            (void)t0;
#endif
        }
        return 1;
    }

    /* Track completion of in-flight P2 SPI2 transactions. */
    if (r3_p2_busy != 0U) {
        if (g_spi2_p2.state == SPI2_FAULT) {
            uint8_t was = r3_p2_busy;
            r3_p2_busy = 0U;
            if (was == 2U) {
                r3_gw_broadcast_abort(R3_ERR_MISSING_PEER, now);
            } else {
                r3_gw_broadcast_abort(R3_ERR_MISSING_PEER, now);
            }
            return 1;
        }
        if (g_spi2_p2.state == SPI2_DONE) {
            uint8_t was = r3_p2_busy;
            r3_p2_busy = 0U;
            if (was == 2U) { r3_p2_done = 1U; }
        }
    }

    switch (g_r3_gateway.phase) {
    case R3_GW_S0_SEND_GAMMA_U2:
        if (r3_p2_busy == 0U) {
            uint32_t budget = (r3_substep == 0U) ? 15000U : 1000U;
            if (r3_substep == 4U && !r3_p1_rx_armed && !r3_p1_rx_done) {
                (void)GatewayUart2_Init();
                r3_gw_arm_p1_rx(R3_MAX_FRAME_BYTES, now);
            }
            rc = r3_gw_s0_build_gamma_u2_frag(&g_r3_gateway, r3_substep, r3_p2_tx, sizeof(r3_p2_tx), &len2);
            if (rc != R3_OK) { r3_gw_broadcast_abort((int8_t)rc, now); return 1; }
            if (SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len2, now, budget) != 0) {
                r3_gw_broadcast_abort(R3_ERR_ORDER, now);
                return 1;
            }
            r3_p2_busy = 1U;
            ++r3_substep;
            return 1;
        }
        return 0;

    case R3_GW_S0_RECV_SIGMA0: {
        uint8_t frag = g_r3_gateway.s0_frags_verified;
        uint32_t timeout_ms = (frag == 0U) ? 15000U : 1000U;
        if (!r3_p1_rx_armed && !r3_p1_rx_done) {
            r3_gw_arm_p1_rx(R3_MAX_FRAME_BYTES, now);
            if (!r3_p1_rx_armed) { r3_gw_broadcast_abort(R3_ERR_ORDER, now); return 1; }
        }
        if (r3_p2_busy == 0U && !r3_p2_done) {
            memset(r3_p2_tx, 0, R3_MAX_FRAME_BYTES);
            if (SPI2P2_Start(r3_p2_tx, r3_p2_rx, R3_MAX_FRAME_BYTES, now, timeout_ms) != 0) {
                r3_gw_broadcast_abort(R3_ERR_ORDER, now);
                return 1;
            }
            r3_p2_busy = 2U;
        }
        p1s = r3_gw_poll_p1_rx(now, timeout_ms);
        if (p1s < 0) {
            r3_gw_broadcast_abort(p1s == -2 ? R3_ERR_MISSING_PEER : R3_ERR_CRC, now);
            return 1;
        }
        if (r3_p1_rx_done && r3_p2_done) {
            size_t p2_len = r3_spi2_frame_len(r3_p2_rx, g_spi2_p2.transferred);
            rc = r3_gw_s0_recv_sigma0_pair(&g_r3_gateway, frag,
                                           r3_p1_rx, r3_p1_rx_len, 1,
                                           r3_p2_rx, p2_len, 1);
            r3_p1_rx_done = 0U;
            r3_p2_done = 0U;
            if (rc != R3_OK) { r3_gw_broadcast_abort((int8_t)rc, now); return 1; }
            if (g_r3_gateway.phase == R3_GW_S0_RECV_SIGMA0) {
                r3_gw_arm_p1_rx(R3_MAX_FRAME_BYTES, now);
                memset(r3_p2_tx, 0, R3_MAX_FRAME_BYTES);
                if (SPI2P2_Start(r3_p2_tx, r3_p2_rx, R3_MAX_FRAME_BYTES, now, 1000U) != 0) {
                    r3_gw_broadcast_abort(R3_ERR_ORDER, now);
                    return 1;
                }
                r3_p2_busy = 2U;
            } else if (g_r3_gateway.phase == R3_GW_S05_SEND_INIT) {
                r3_s05_started = 0U;
                r3_flow = GW_FLOW_READY;
            }
            return 1;
        }
        return 0;
    }

    case R3_GW_S05_SEND_INIT:
        if (r3_s05_started != 1U) { return 0; }
        if (!r3_s05_p1_sent && g_gateway_uart_tx != GW_UART_ACTIVE) {
            r3_gw_arm_p1_rx((uint16_t)(R3_FRAME_HDR_BYTES + R3_NO * FIELD_BYTES + R3_FRAME_CRC_BYTES), now);
            if (!r3_p1_rx_armed) { r3_gw_broadcast_abort(R3_ERR_ORDER, now); return 1; }
            rc = r3_gw_s05_build_p1_init(&g_r3_gateway, r3_p1_tx, sizeof(r3_p1_tx), &len1);
            if (rc != R3_OK || GatewayUart2_Send(r3_p1_tx, (uint16_t)len1) != 0) {
                r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                return 1;
            }
            r3_s05_p1_sent = 1U;
            ++r3_init_attempts[2];
            r3_init_ticks[3] = Timebase_Microseconds();
        }
        if (r3_p2_busy == 0U) {
            if (r3_s05_p2_step == 0U) {
                rc = r3_gw_s05_build_p2_init(&g_r3_gateway, r3_p2_tx, sizeof(r3_p2_tx), &len2);
                if (rc != R3_OK || SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len2, now, 100U) != 0) {
                    r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                    return 1;
                }
                r3_p2_busy = 1U;
                r3_s05_p2_step = g_r3_gateway.warm_start ? 1U : 2U;
                ++r3_init_attempts[0];
                r3_init_ticks[1] = Timebase_Microseconds();
                return 1;
            }
            if (r3_s05_p2_step == 1U) {
                rc = r3_gw_s05_build_p2_warm(&g_r3_gateway, r3_p2_tx, sizeof(r3_p2_tx), &len2);
                if (rc != R3_OK || SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len2, now, 100U) != 0) {
                    r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                    return 1;
                }
                r3_p2_busy = 1U;
                r3_s05_p2_step = 2U;
                ++r3_init_attempts[1];
                r3_init_ticks[2] = Timebase_Microseconds();
                return 1;
            }
            {
                uint8_t frag = (uint8_t)(r3_s05_p2_step - 2U);
                rc = r3_gw_build_prep_frag(&g_r3_gateway, 1U, frag, r3_p2_tx, sizeof(r3_p2_tx), &len2);
                if (rc != R3_OK || SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len2, now, 100U) != 0) {
                    r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                    return 1;
                }
                r3_p2_busy = 1U;
                ++r3_s05_p2_step;
                return 1;
            }
        }
        return 0;

    case R3_GW_R2_RECV_SIGMAF: {
        uint16_t expect_r2 = (uint16_t)(R3_FRAME_HDR_BYTES + R3_NO * FIELD_BYTES + R3_FRAME_CRC_BYTES);
        if (r3_p2_busy == 0U && !r3_p2_done) {
            memset(r3_p2_tx, 0, expect_r2);
            if (SPI2P2_Start(r3_p2_tx, r3_p2_rx, expect_r2, now, 40U) != 0) {
                r3_gw_broadcast_abort(R3_ERR_ORDER, now);
                return 1;
            }
            r3_p2_busy = 2U;
        }
        p1s = r3_gw_poll_p1_rx(now, 40U);
        if (p1s < 0) {
            r3_gw_broadcast_abort(p1s == -2 ? R3_ERR_MISSING_PEER : R3_ERR_CRC, now);
            return 1;
        }
        if (r3_p1_rx_done && r3_p2_done) {
            size_t p2_len = r3_spi2_frame_len(r3_p2_rx, g_spi2_p2.transferred);
#if LIVE52_BENCH
            if (g_r3_tamper_mode == 1U && g_r3_gateway.step == g_r3_tamper_step) {
                r3_tamper_flip_and_reseal(r3_p1_rx, r3_p1_rx_len, R3_FRAME_HDR_BYTES);
            }
#endif
            rc = r3_gw_r2_verify_gate1(&g_r3_gateway,
                                       r3_p1_rx, r3_p1_rx_len, 1,
                                       r3_p2_rx, p2_len, 1);
            r3_p1_rx_done = 0U;
            r3_p2_done = 0U;
            if (rc != R3_OK) { r3_gw_broadcast_abort((int8_t)rc, now); return 1; }
            if (r3_s05_started == 1U) {
                r3_s05_started = 2U;
                r3_init_ticks[4] = Timebase_Microseconds();
                ++r3_init_attempts[3];
            }
            r3_flow = GW_FLOW_READY;
            return 1;
        }
        return 0;
    }

    case R3_GW_R3_SEND_FM:
        if (r3_meas_pending && r3_p2_busy == 0U && g_gateway_uart_tx != GW_UART_ACTIVE) {
            uint16_t expect_r5 = (uint16_t)((g_r3_gateway.step == g_r3_gateway.total_steps)
                                 ? (R3_FRAME_HDR_BYTES + 2U * FIELD_BYTES + R3_FRAME_CRC_BYTES)
                                 : R3_MAX_FRAME_BYTES);
            r3_meas_pending = 0U;
            rc = r3_gw_r3_build_fm(&g_r3_gateway, r3_meas_q16, r3_p1_tx, sizeof(r3_p1_tx), &len1);
            if (rc != R3_OK) { r3_gw_broadcast_abort((int8_t)rc, now); return 1; }
            memcpy(r3_p2_tx, r3_p1_tx, len1);
            r3_gw_arm_p1_rx(expect_r5, now);
            if (!r3_p1_rx_armed ||
                GatewayUart2_Send(r3_p1_tx, (uint16_t)len1) != 0 ||
                SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len1, now, 8U) != 0) {
                r3_gw_broadcast_abort(R3_ERR_ORDER, now);
                return 1;
            }
            r3_p2_busy = 1U;
            return 1;
        }
        return 0;

    case R3_GW_R5_RECV_VERIFY: {
        uint16_t expect_r5 = (uint16_t)((g_r3_gateway.step == g_r3_gateway.total_steps)
                             ? (R3_FRAME_HDR_BYTES + 2U * FIELD_BYTES + R3_FRAME_CRC_BYTES)
                             : R3_MAX_FRAME_BYTES);
        if (r3_p2_busy == 0U && !r3_p2_done) {
            memset(r3_p2_tx, 0, expect_r5);
            if (SPI2P2_Start(r3_p2_tx, r3_p2_rx, expect_r5, now, 8U) != 0) {
                r3_gw_broadcast_abort(R3_ERR_ORDER, now);
                return 1;
            }
            r3_p2_busy = 2U;
        }
        p1s = r3_gw_poll_p1_rx(now, 8U);
        if (p1s < 0) {
            r3_gw_broadcast_abort(p1s == -2 ? R3_ERR_MISSING_PEER : R3_ERR_CRC, now);
            return 1;
        }
        if (r3_p1_rx_done && r3_p2_done) {
            size_t p2_len = r3_spi2_frame_len(r3_p2_rx, g_spi2_p2.transferred);
            int p1_present = 1;
#if LIVE52_BENCH
            if (g_r3_gateway.step == g_r3_tamper_step) {
                if (g_r3_tamper_mode == 2U) {
                    r3_tamper_flip_and_reseal(r3_p1_rx, r3_p1_rx_len, R3_FRAME_HDR_BYTES);
                } else if (g_r3_tamper_mode == 3U) {
                    size_t u_off = (g_r3_gateway.step == g_r3_gateway.total_steps)
                                   ? R3_FRAME_HDR_BYTES : (R3_FRAME_HDR_BYTES + 2U * FIELD_BYTES);
                    r3_tamper_flip_and_reseal(r3_p2_rx, p2_len, u_off);
                } else if (g_r3_tamper_mode == 4U) {
                    p1_present = 0;
                }
            }
#endif
            rc = r3_gw_r5_verify_gate2(&g_r3_gateway,
                                       r3_p1_rx, r3_p1_rx_len, p1_present,
                                       r3_p2_rx, p2_len, 1,
                                       &r3_output_q32);
            r3_p1_rx_done = 0U;
            r3_p2_done = 0U;
            if (rc != R3_OK) { r3_gw_broadcast_abort((int8_t)rc, now); return 1; }
            g_gateway_business_records.result_ms = now;
            r3_output_ready = 1U;
            r3_flow = GW_FLOW_APPLY;
            return 1;
        }
        return 0;
    }

    case R3_GW_R6_SEND_FB:
        if (!r3_fb_pending) { return 0; }
        if (!r3_r6_p1_sent && g_gateway_uart_tx != GW_UART_ACTIVE) {
            r3_gw_arm_p1_rx((uint16_t)(R3_FRAME_HDR_BYTES + R3_NO * FIELD_BYTES + R3_FRAME_CRC_BYTES), now);
            if (!r3_p1_rx_armed) { r3_gw_broadcast_abort(R3_ERR_ORDER, now); return 1; }
            rc = r3_gw_r6_build_p1(&g_r3_gateway, r3_p1_tx, sizeof(r3_p1_tx), &len1);
            if (rc != R3_OK || GatewayUart2_Send(r3_p1_tx, (uint16_t)len1) != 0) {
                r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                return 1;
            }
            r3_r6_p1_sent = 1U;
        }
        if (r3_p2_busy == 0U) {
            if (r3_r6_p2_step == 0U) {
                rc = r3_gw_r6_build_p2_fb(&g_r3_gateway, r3_p2_tx, sizeof(r3_p2_tx), &len2);
                if (rc != R3_OK || SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len2, now, 20U) != 0) {
                    r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                    return 1;
                }
                r3_p2_busy = 1U;
                r3_r6_p2_step = 1U;
                return 1;
            }
            if (r3_r6_p2_step == 1U) {
                rc = r3_gw_r6_build_p2_fa(&g_r3_gateway, r3_p2_tx, sizeof(r3_p2_tx), &len2);
                if (rc != R3_OK || SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len2, now, 20U) != 0) {
                    r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                    return 1;
                }
                r3_p2_busy = 1U;
                r3_r6_p2_step = 2U;
                return 1;
            }
            {
                uint8_t frag = (uint8_t)(r3_r6_p2_step - 2U);
                uint16_t next_step = (uint16_t)(g_r3_gateway.step + 1U);
                rc = r3_gw_build_prep_frag(&g_r3_gateway, next_step, frag, r3_p2_tx, sizeof(r3_p2_tx), &len2);
                if (rc != R3_OK || SPI2P2_Start(r3_p2_tx, r3_p2_rx, (uint16_t)len2, now, 20U) != 0) {
                    r3_gw_broadcast_abort((int8_t)(rc != R3_OK ? rc : R3_ERR_ORDER), now);
                    return 1;
                }
                r3_p2_busy = 1U;
                ++r3_r6_p2_step;
                if (g_r3_gateway.phase == R3_GW_R2_RECV_SIGMAF) {
                    r3_fb_pending = 0U;
                }
                return 1;
            }
        }
        return 0;

    default:
        return 0;
    }
}

int Gateway_Poll(void)
{
    int progressed = 0;
    if (g_spi2_p2.state >= SPI2_WAIT_READY && g_spi2_p2.state <= SPI2_ACTIVE) {
        SPI2P2_Poll(g_gateway_ms);
    }
    USART1Debug_Poll();
#if GW_TEST_THREE_BOARD
#if GW_ENABLE_MOTOR_SPI
    progressed |= MotorTest_Poll(g_gateway_ms);
#else
    progressed |= ThreeBoardTest_Poll(g_gateway_ms);
#endif
#endif
    if (r3_flow >= GW_FLOW_BIND && r3_flow <= GW_FLOW_MAINTENANCE) {
        progressed |= r3_gw_drive_step(g_gateway_ms);
    }
    if (g_spi2_p2.state >= SPI2_WAIT_READY && g_spi2_p2.state <= SPI2_ACTIVE) {
        SPI2P2_Poll(g_gateway_ms);
        if (g_spi2_p2.state == SPI2_SELECTED || g_spi2_p2.needs_poll) {
            progressed = 1;
        }
    }
    return progressed;
}
#else
/* Last modified: 2026-11-07 22:01:13 UTC+8. */
#include "gateway.h"
#include "gateway_config.h"
#include "board.h"
#include "timebase.h"
#include "records.h"
#include "usart1_debug.h"
#include "usart2_p1.h"
#include "field.h"
#include "wire.h"
#include "public_replay.h"
#include "dealer_test.h"
#include "uart_link_test.h"
#include "refill.h"
#include "../../Common/inventory_trace.h"
#include "p1_link.h"
#include "three_board_test.h"
#if GW_ENABLE_MOTOR_SPI
#include "motor_test.h"
#if THREE_BOARD_IP570_STATE3 && !SC_DRIVE_NO_CORRECTION
#include "drive_correction_seed.h"
#endif
#endif
#include <string.h>

#if GW_PREFILL_STOCK < 1U || GW_PREFILL_STOCK > REFILL_SLOTS
#error Confirmed material stock must fit the refill window
#endif

typedef struct {
    GatewayLinkRequest request;
    uint8_t response[WIRE_P2_COMPACT_RESULT_BYTES];
    size_t length;
    unsigned pending, acquired, completed;
} GatewayPending;
static struct {
    GatewaySession session;
    ClientRound round;
    MaterialRefill cache;
    ClientDealer dealer;
    GatewayLinkDriver driver;
    GatewayPending links[GW_PORTS];
    enum GatewayFlow state;
    uint32_t started, maintenance_started, refill_started_cycle, credit_started_cycle;
    uint32_t p1_received_cycle, dealer_cpu_cycles;
    uint64_t dealer_step, output_step;
    int64_t output;
    unsigned bound, generating, output_taken, target_stock, prequery, refill_active;
#if GW_LIVE_REFILL_TRACE
    uint32_t refill_trace_ms;
    uint16_t refill_trace_us;
    unsigned refill_trace_active;
#endif
#if THREE_BOARD_IP570_STATE3
#if !SC_DRIVE_NO_CORRECTION
    uint8_t drive_share[CLIENT_DRIVE_CORRECTION_BYTES];
    unsigned drive_share_pending;
    FieldElement drive_masks[SC_DRIVE_WORDS];
    uint64_t mask_epoch, mask_step;
#endif
#if GW_ENABLE_MOTOR_SPI
    uint8_t queued_permit[WIRE_P2_COMPACT_OVERHEAD];
    unsigned permit_queued;
#endif
#endif
} business;
/* Not reset on session reload, so an old completion cannot match a new request. */
static uint32_t next_token;
static unsigned hardware_ready;
volatile GatewayCommand g_gateway_command;
#if GW_LIVE_REFILL_TRACE
GatewayRefillTiming g_gateway_refill_timing;
#endif
static int business_poll(uint32_t now);

static void dispatch_command(uint32_t now)
{
    int result = -1;
    uint64_t step;
    int64_t output;
    int32_t y[2];
    if (g_gateway_command.state != GW_COMMAND_PENDING) { return; }
    switch (g_gateway_command.kind) {
    case GW_COMMAND_START:
        result = Gateway_LoadSession(g_gateway_command.config, g_gateway_command.driver, now);
        break;
    case GW_COMMAND_SAMPLE:
        y[0] = g_gateway_command.y_q16[0]; y[1] = g_gateway_command.y_q16[1];
        result = Gateway_SubmitMeasurement(g_gateway_command.step, y, g_gateway_command.sample_ms, now);
        break;
    case GW_COMMAND_TAKE_OUTPUT:
        result = Gateway_TakeOutput(&step, &output, now);
        if (result == 1) { g_gateway_command.step = step; g_gateway_command.output_q32 = output; }
        break;
    case GW_COMMAND_APPLIED:
        result = Gateway_ConfirmApplied(g_gateway_command.step, g_gateway_command.accepted, now);
        break;
    case GW_COMMAND_STOP:
        Gateway_StopSession();
        result = 0;
        break;
    }
    g_gateway_command.result = result;
    g_gateway_command.state = GW_COMMAND_DONE;
}

#if GW_TEST_PUBLIC_REPLAY
static ClientRound public_round;
static uint32_t next_public;
#endif

void Gateway_Init(void)
{
    Records_Init();
    memset((void *)&g_gateway_command, 0, sizeof(g_gateway_command));
    hardware_ready = 0U;
    if (GatewayBoard_Init() != 0) { Records_Fail(1U); Records_Freeze(); return; }
    if (field_self_test() != 0U || wire_self_test() != 0U) { Records_Fail(3U); Records_Freeze(); return; }
    hardware_ready = 1U;
    g_gateway_records.status = GW_READY;
#if GW_TEST_THREE_BOARD
    Records_Progress(PROGRESS_INIT);
    #if GW_ENABLE_MOTOR_SPI
    if (MotorTest_Init(g_gateway_ms)!=0)
#else
    if (ThreeBoardTest_Prepare(g_gateway_ms)!=0)
#endif
    { Records_Fail(4U); Records_Freeze(); return; }
#endif
#if GW_TEST_PUBLIC_REPLAY
    if (client_replay_init(&public_round) != REPLAY_OK) { Records_Fail(10U); return; }
    next_public = g_gateway_ms + GW_PUBLIC_PERIOD_MS;
#endif
#if GW_TEST_DEALER
    if (DealerTest_Init(g_gateway_ms) != 0) { Records_Fail(20U); return; }
#endif
#if GW_TEST_UART
    UartLinkTest_Init(g_gateway_ms);
#endif
#if GW_TEST_PUBLIC_REPLAY || GW_TEST_DEALER || GW_TEST_UART
    g_gateway_records.status = GW_TESTING;
#endif
}

int Gateway_Poll(void)
{
    unsigned complete = 1U;
    int immediate = 0;
    USART1Debug_Poll();
#if GW_TEST_THREE_BOARD
#if GW_ENABLE_MOTOR_SPI
    (void)MotorTest_Poll(g_gateway_ms);
#else
    (void)ThreeBoardTest_Poll(g_gateway_ms);
#endif
#endif
    dispatch_command(g_gateway_ms);
    if (business.state >= GW_FLOW_BIND && business.state <= GW_FLOW_MAINTENANCE) {
        int progressed=business_poll(g_gateway_ms);
#if GW_ENABLE_MOTOR_SPI
        progressed |= MotorTest_Poll(g_gateway_ms);
#endif
        return progressed;
    }
    if (g_gateway_records.status != GW_TESTING) { return 0; }
#if GW_TEST_PUBLIC_REPLAY
    if (g_gateway_records.public_completed < GW_PUBLIC_STEPS) {
        uint32_t now = g_gateway_ms;
        if ((int32_t)(now - next_public) >= 0) {
            int64_t output;
            if (client_replay_prepare(&public_round) != REPLAY_OK ||
                client_replay_step(&public_round, g_gateway_records.public_completed, now, &output) != REPLAY_OK) {
                Records_Fail(11U); return 0;
            }
            g_gateway_records.public_output_q32[g_gateway_records.public_completed++] = output;
            next_public = g_gateway_ms + GW_PUBLIC_PERIOD_MS;
        }
        complete = 0U;
    }
#endif
#if GW_TEST_DEALER
    {
        int status = DealerTest_Poll(g_gateway_ms);
        g_gateway_records.dealer_completed = g_dealer_test.completed;
        g_gateway_records.dealer_max_group_ms = g_dealer_test.max_group_ms;
        if (status < 0) { Records_Fail(21U); return 0; }
        if (status == 0) { complete = 0U; immediate = 1; }
    }
#endif
#if GW_TEST_UART
    {
        int status = UartLinkTest_Poll(g_gateway_ms);
        g_gateway_records.uart_completed = UartLinkTest_Completed();
        if (status < 0) { GatewayUart2_Stop(); Records_Fail(30U); return 0; }
        if (status == 0) { complete = 0U; }
    }
#endif
    if (complete) { g_gateway_records.status = GW_PASS; }
    return immediate;
}

static void flow(enum GatewayFlow state)
{
    business.state = state;
    g_gateway_business_records.phase = state;
}

static void wipe(void *memory, size_t length)
{
    volatile uint8_t *data = (volatile uint8_t *)memory;
    size_t i;
    for (i = 0U; i < length; ++i) { data[i] = 0U; }
}

static void clear_sensitive(void)
{
    business.driver.stop(business.driver.context);
    session_stop(&business.session);
    client_dealer_clear(&business.dealer);
    wipe(&business.round, sizeof(business.round));
#if LIVE52_INVENTORY_TRACE
    {
        unsigned i;
        for (i = 0U; i < GW_REFILL_CACHE_SLOTS; ++i) {
            if (business.cache.slots[i].state) { InventoryTrace_Event('X', business.cache.slots[i].step); }
        }
        InventoryTrace_End();
    }
#endif
    wipe(&business.cache, sizeof(business.cache));
    wipe(business.links, sizeof(business.links));
    business.refill_active = business.generating = business.prequery = business.target_stock = 0U;
#if THREE_BOARD_IP570_STATE3
#if !SC_DRIVE_NO_CORRECTION
    business.drive_share_pending = 0U;
    wipe(business.drive_share, sizeof(business.drive_share));
    wipe(business.drive_masks, sizeof(business.drive_masks));
    business.mask_epoch = business.mask_step = 0U;
#endif
#if GW_ENABLE_MOTOR_SPI
    business.permit_queued = 0U;
    wipe(business.queued_permit, sizeof(business.queued_permit));
#endif
#endif
}

static int business_fail(unsigned reason, uint32_t now)
{
    unsigned port;
    if (business.state == GW_FLOW_FAULT) { return -1; }
    g_gateway_business_records.first_error = reason;
    g_gateway_business_records.fault_ms = now;
    g_gateway_business_records.fault_phase = business.state;
    for (port = 0U; port < GW_PORTS; ++port) {
        if (business.links[port].pending) { g_gateway_business_records.pending_mask |= 1U << port; }
    }
    flow(GW_FLOW_FAULT);
    clear_sensitive();
    Records_Fail(100U + reason);
    return -1;
}

static int expired(uint32_t now)
{
    if (business.state == GW_FLOW_ROUND || business.state == GW_FLOW_APPLY) {
        return now - g_gateway_business_records.sample_ms >= business.session.round_budget_ms;
    }
    if (business.state == GW_FLOW_BIND || business.state == GW_FLOW_PRELOAD) {
        return now - business.started >= business.session.startup_budget_ms;
    }
    if (business.state == GW_FLOW_MAINTENANCE) {
        return now - business.maintenance_started >= business.session.maintenance_budget_ms;
    }
    return 0;
}

static int issue(enum GatewayPort port, enum GatewayIOKind kind, uint16_t tx_length, uint16_t rx_length)
{
    GatewayPending *pending = &business.links[port];
    if (pending->pending || next_token == UINT32_MAX) { return -1; }
    memset(pending, 0, sizeof(*pending));
    pending->request.kind = kind;
    pending->request.token = ++next_token;
    pending->request.step = business.round.step;
    pending->request.tx_length = tx_length;
    pending->request.rx_length = rx_length;
    memcpy(pending->request.binding, business.session.binding, 32U);
    pending->pending = 1U;
    return 0;
}

enum GatewayFlow Gateway_State(void) { return business.state; }

const GatewayLinkRequest *Gateway_NextRequest(enum GatewayPort port)
{
    GatewayPending *pending;
    if ((unsigned)port >= GW_PORTS) { return NULL; }
    pending = &business.links[port];
    if (!pending->pending || pending->acquired) { return NULL; }
    pending->acquired = 1U;
    return &pending->request;
}

int Gateway_LinkComplete(enum GatewayPort port, uint32_t token, const uint8_t *data,
                         size_t length, int normal_end, uint32_t now)
{
    GatewayPending *pending;
    if (business.state < GW_FLOW_BIND || business.state > GW_FLOW_MAINTENANCE) { return -1; }
    if ((unsigned)port >= GW_PORTS) { return business_fail(GW_BUS_LINK, now); }
    g_gateway_business_records.event_port = port;
    g_gateway_business_records.event_kind = business.links[port].request.kind;
    g_gateway_business_records.event_token = token;
    if (expired(now)) { return business_fail(GW_BUS_TIMEOUT, now); }
    pending = &business.links[port];
    if (!pending->pending || !pending->acquired || pending->completed ||
        token != pending->request.token || normal_end != 1 ||
        length != pending->request.rx_length || length > sizeof(pending->response) ||
        (length != 0U && data == NULL)) { return business_fail(GW_BUS_LINK, now); }
    if (length) { memcpy(pending->response, data, length); }
    pending->length = length;
    pending->completed = 1U;
    return 0;
}

int Gateway_LoadSession(const GatewaySessionConfig *config, const GatewayLinkDriver *driver, uint32_t now)
{
#if LIVE52_COMPACT
    if (!config || config->first_step!=WIRE_FIRST_STEP || config->steps!=WIRE_STEP_COUNT) { return -1; }
#endif
    if (!hardware_ready || Records_ExportBusy() || driver == NULL || driver->poll == NULL || driver->stop == NULL ||
        (business.state != GW_FLOW_OFF && business.state != GW_FLOW_DONE && business.state != GW_FLOW_STOPPED) ||
        (g_gateway_records.status != GW_READY && g_gateway_records.status != GW_PASS)) { return -1; }
    memset(&business, 0, sizeof(business));
    if (session_configure(&business.session, config) != 0) { return -1; }
    business.driver = *driver;
    /* Rebinding also clears stale hardware requests before new buffers exist. */
    business.driver.stop(business.driver.context);
    Records_Init();
    memset((void *)&g_gateway_business_records, 0, sizeof(g_gateway_business_records));
    client_round_init(&business.round, business.session.binding, business.session.first_step);
    refill_init(&business.cache, business.session.first_step, business.session.end_step);
    business.started = now;
    business.target_stock = (unsigned)(config->steps < GW_PREFILL_STOCK ? config->steps : GW_PREFILL_STOCK);
#if GW_LIVE_REFILL_TRACE
    memset(&g_gateway_refill_timing, 0, sizeof(g_gateway_refill_timing));
    g_gateway_refill_timing.min_stock_before_next = business.target_stock;
#endif
    business.prequery = 1U;
    business.refill_active = 1U;
    g_gateway_business_records.min_stock = business.target_stock;
    g_gateway_business_records.step = business.round.step;
    g_gateway_records.status = GW_RUNNING;
    flow(GW_FLOW_BIND);
    if (issue(GW_PORT_P1, GW_IO_BIND, 0U, 32U) != 0 ||
        issue(GW_PORT_P2, GW_IO_BIND, 0U, 32U) != 0) { return business_fail(GW_BUS_LINK, now); }
    return 0;
}

void Gateway_StopSession(void)
{
    flow(GW_FLOW_STOPPED);
    if (business.session.active) { clear_sensitive(); }
    if (hardware_ready) { g_gateway_records.status = GW_READY; }
}
void Gateway_RenewStartupWait(uint32_t now)
{
    if (business.state==GW_FLOW_BIND) { business.started=now; }
}

int Gateway_SubmitMeasurement(uint64_t step, const int32_t y_q16[2], uint32_t sample_ms, uint32_t now)
{
    ClientInputFrames frames;
    GatewayLinkRequest *request;
    if (business.state != GW_FLOW_READY || y_q16 == NULL) { return -1; }
    if (step != business.round.step || business.cache.stock == 0U) { return business_fail(GW_BUS_SEQUENCE, now); }
    if (now - sample_ms >= business.session.round_budget_ms) { return business_fail(GW_BUS_TIMEOUT, now); }
    if (client_round_begin(&business.round, y_q16, sample_ms, business.session.round_budget_ms, &frames) != 0) {
        return business_fail(GW_BUS_SEQUENCE, now);
    }
    g_gateway_business_records.sample_ms = sample_ms;
    Records_TraceBegin(step, y_q16, sample_ms, business.session.round_budget_ms);
    g_gateway_business_records.step = step;
    g_gateway_business_records.received_mask = 0U;
    business.output_taken = 0U;
    business.p1_received_cycle = 0U;
    flow(GW_FLOW_ROUND);
    if (issue(GW_PORT_P1, GW_IO_INPUT, CLIENT_UART_INPUT_BYTES, CLIENT_UART_RESULT_BYTES) != 0) {
        return business_fail(GW_BUS_LINK, now);
    }
    request = &business.links[GW_PORT_P1].request;
    memcpy(request->tx, frames.p1, sizeof(frames.p1));
    if (client_uart_seal(request->tx, request->tx_length) != 0) { return business_fail(GW_BUS_LINK, now); }
#if THREE_BOARD_IP570_STATE3 && GW_ENABLE_MOTOR_SPI
    if (business.links[GW_PORT_P2].pending) {
        /* Send the UART input now. SPI2 must finish its current packet,
         * including the status read if a credit query has already started. */
        memcpy(business.queued_permit, frames.p2, sizeof(frames.p2));
        business.permit_queued = 1U;
        return 0;
    }
#endif
    if (issue(GW_PORT_P2, GW_IO_PERMIT, sizeof(frames.p2), 0U) != 0) {
        return business_fail(GW_BUS_LINK, now);
    }
    memcpy(business.links[GW_PORT_P2].request.tx, frames.p2, sizeof(frames.p2));
    return 0;
}

int Gateway_TakeOutput(uint64_t *step, int64_t *output_q32, uint32_t now)
{
    if (business.state != GW_FLOW_APPLY || business.output_taken || step == NULL || output_q32 == NULL) { return 0; }
    if (expired(now)) { return business_fail(GW_BUS_TIMEOUT, now); }
    *step = business.output_step;
    *output_q32 = business.output;
    business.output_taken = 1U;
    return 1;
}

int Gateway_ConfirmApplied(uint64_t step, int accepted, uint32_t now)
{
    if (business.state != GW_FLOW_APPLY) { return -1; }
    if (expired(now)) { return business_fail(GW_BUS_TIMEOUT, now); }
    if (!business.output_taken || step != business.output_step) { return business_fail(GW_BUS_SEQUENCE, now); }
    if (accepted != 1) { return business_fail(GW_BUS_REJECTED, now); }
    ++g_gateway_business_records.applied;
    Records_TraceApplied(now);
    if (business.round.step == business.session.end_step) {
        flow(GW_FLOW_DONE);
        clear_sensitive();
        g_gateway_records.status = GW_READY;
        return 0;
    }
    business.maintenance_started = now;
    /* The P2-result completion owns this round's refill target and progress.
     * Applying the output must not restart an in-flight fragment or query. */
    flow(GW_FLOW_MAINTENANCE);
    return 0;
}

#if THREE_BOARD_IP570_DRIVE && GW_ENABLE_MOTOR_SPI
#if THREE_BOARD_IP570_STATE3 && !SC_DRIVE_NO_CORRECTION
/* M has read the result. Only the next step and boot epoch are needed for
 * these masks. State correction still waits for validated applied feedback. */
int Gateway_PrepareDriveMasks(uint64_t step, uint64_t epoch, uint32_t now)
{
    if (business.state != GW_FLOW_APPLY) { return -1; }
    if (expired(now)) { return business_fail(GW_BUS_TIMEOUT, now); }
    if (!business.output_taken || !epoch || step != business.output_step || business.mask_epoch != 0U) {
        return business_fail(GW_BUS_SEQUENCE, now);
    }
    if (business.round.step == business.session.end_step) { return 0; }
    if (client_drive_masks(business.drive_masks, drive_correction_seed, epoch, business.round.step) != 0) {
        return business_fail(GW_BUS_MATERIAL, now);
    }
    business.mask_step = business.round.step;
    business.mask_epoch = epoch;
    return 0;
}
#endif

#if LIVE52_RECEIPT
int Gateway_ConfirmVoltage(uint64_t step, uint64_t epoch, int32_t applied_q16, uint32_t now)
#else
int Gateway_ConfirmDriveApplied(uint64_t step, uint64_t epoch, int32_t delta_q16, int32_t r_delta_q16, uint32_t now)
#endif
{
#if SC_DRIVE_NO_CORRECTION
    /* No state remasking or correction exchange in the M-net-drive profile. */
    (void)epoch;
    if (delta_q16 != 0 || r_delta_q16 != 0) { return business_fail(GW_BUS_REJECTED,now); }
    return Gateway_ConfirmApplied(step,1,now);
#else
    if (Gateway_ConfirmApplied(step, 1, now) != 0) { return -1; }
    if (business.state == GW_FLOW_MAINTENANCE) {
#if THREE_BOARD_IP570_STATE3 && !SC_DRIVE_NO_CORRECTION
        if (issue(GW_PORT_P1, GW_IO_DRIVE_CORRECTION,
                  IP570_SCHEDULE_REPLAY ? CLIENT_DRIVE_CORRECTION_ACK_BYTES : 0U,
                  CLIENT_DRIVE_CORRECTION_ACK_BYTES) != 0 ||
            client_drive_ack_encode(business.links[GW_PORT_P1].request.tx,
                                    business.round.step,epoch)!=0) { return business_fail(GW_BUS_LINK, now); }
        {
            FieldElement *shares=business.drive_masks;
            unsigned i;
            int status=-1;
#if LIVE52_RECEIPT
            int32_t correction[SC_DRIVE_WORDS] = {applied_q16};
#else
            int32_t correction[4];
            client_drive_state_correction(delta_q16,r_delta_q16,correction);
#endif
            if (business.mask_epoch != 0U) {
                if (business.mask_epoch != epoch || business.mask_step != business.round.step) {
                    return business_fail(GW_BUS_SEQUENCE, now);
                }
                status=0;
            } else {
                /* Other callers may not have an explicit MR_READ event. */
                status=client_drive_masks(shares,drive_correction_seed,epoch,business.round.step);
            }
            if (status==0) {
                status=-1;
                for (i=0U;i<SC_DRIVE_WORDS;++i) {
                    FieldElement value;
                    if (field_from_i64(&value,correction[i])!=FIELD_OK ||
                        field_sub(&shares[i],&value,&shares[i])!=FIELD_OK) { break; }
                }
                if (i==SC_DRIVE_WORDS) {
                    status=client_drive_share_encode(business.drive_share,business.round.step,epoch,shares);
                }
            }
            wipe(shares,sizeof(business.drive_masks));
            business.mask_epoch=business.mask_step=0U;
            wipe(correction,sizeof(correction));
            if (status!=0) { return business_fail(GW_BUS_MATERIAL,now); }
            business.drive_share_pending=1U;
        }
#else
        if (issue(GW_PORT_P1, GW_IO_DRIVE_CORRECTION, CLIENT_DRIVE_CORRECTION_BYTES,
                  CLIENT_DRIVE_CORRECTION_ACK_BYTES) != 0) { return business_fail(GW_BUS_LINK, now); }
        client_drive_correction_encode(business.links[GW_PORT_P1].request.tx,
                                       business.round.step, epoch, delta_q16, r_delta_q16);
#endif
    }
    return 0;
#endif
}
#endif

static int completed(enum GatewayPort port, uint32_t now)
{
    GatewayPending *pending = &business.links[port];
    enum GatewayIOKind kind = pending->request.kind;
    int status;
    if (!pending->pending || !pending->completed) { return 0; }
    g_gateway_business_records.event_port = port;
    g_gateway_business_records.event_kind = kind;
    g_gateway_business_records.event_token = pending->request.token;
    pending->pending = 0U;
    switch (kind) {
    case GW_IO_BIND:
        if (business.state != GW_FLOW_BIND || memcmp(pending->response, business.session.binding, 32U) != 0) {
            return business_fail(GW_BUS_CONFIG, now);
        }
        business.bound |= 1U << port;
        if (business.bound == 3U) { business.started=now; flow(GW_FLOW_PRELOAD); }
        break;
    case GW_IO_INPUT:
        if (business.state != GW_FLOW_ROUND || client_uart_check(pending->response, pending->length) != 0 ||
            client_round_result(&business.round, WIRE_P1, pending->response,
                                pending->length - 2U, 1, now) != 1) { return business_fail(GW_BUS_RESULT, now); }
        g_gateway_business_records.received_mask |= 1U;
        business.p1_received_cycle = RuntimeClock_WallCycles();
        if (business.refill_active) {
            Records_MetricIncrement(GW_METRIC_P1_DURING_REFILL);
        }
        Records_TracePeer(0U, now);
        break;
    case GW_IO_DRIVE_CORRECTION:
        if (business.state != GW_FLOW_MAINTENANCE) { return business_fail(GW_BUS_LINK, now); }
#if THREE_BOARD_IP570_STATE3 && !SC_DRIVE_NO_CORRECTION
        /* P2 is a write. P1 acknowledges corrected state with RX armed in B.
         * In C its ACK additionally waits for the corrected prefix. */
        if (port == GW_PORT_P1 && memcmp(pending->response, pending->request.tx,
                                        CLIENT_DRIVE_CORRECTION_ACK_BYTES) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
#else
        if (port != GW_PORT_P1 || client_uart_check(pending->response, pending->length) != 0 ||
            pending->response[0] != CLIENT_DRIVE_CORRECTION_ACK ||
            memcmp(pending->response + 1U, pending->request.tx + 1U,
                   CLIENT_DRIVE_CORRECTION_ACK_BYTES - 3U) != 0) { return business_fail(GW_BUS_LINK, now); }
#endif
        break;
    case GW_IO_PERMIT:
        if (issue(GW_PORT_P2, GW_IO_RESULT, 0U, WIRE_P2_COMPACT_RESULT_BYTES) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        break;
    case GW_IO_RESULT:
        status = client_round_result(&business.round, WIRE_P2, pending->response, pending->length, 1, now);
        if (status < 0) { return business_fail(GW_BUS_RESULT, now); }
        if (status == 1) {
            g_gateway_business_records.received_mask |= 2U;
            Records_TracePeer(1U, now);
            if (refill_consume(&business.cache, business.round.step) != 0) { return business_fail(GW_BUS_CREDIT, now); }
            if (business.cache.stock < g_gateway_business_records.min_stock) {
                g_gateway_business_records.min_stock = business.cache.stock;
            }
            /* Normal P2 result consumption initializes maintenance exactly once.
             * P2 publishes command READY only after its base/slot release. */
            if (business.round.step + 1U < business.session.end_step) {
                unsigned target = business.cache.stock;
#if GW_LIVE_REFILL_TRACE
                if (target < g_gateway_refill_timing.min_stock_before_next) {
                    g_gateway_refill_timing.min_stock_before_next = target;
                }
                if (!target) { ++g_gateway_refill_timing.empty_before_next; }
#endif
                if (target < GW_PREFILL_STOCK && target <= 2U && business.cache.next_send < business.cache.end) {
                    ++target;
                }
#if THREE_BOARD_IP570_STATE3 && GW_ENABLE_MOTOR_SPI
                if (business.refill_active && business.target_stock > target) {
                    uint64_t remaining = business.cache.end - business.cache.base;
                    target = remaining < business.target_stock ? (unsigned)remaining : business.target_stock;
                }
#endif
                business.target_stock = target;
                business.prequery = 0U;
                business.refill_active = 1U;
                business.refill_started_cycle = RuntimeClock_WallCycles();
            }
        } else if (issue(GW_PORT_P2, GW_IO_RESULT, 0U, WIRE_P2_COMPACT_RESULT_BYTES) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        break;
    case GW_IO_MATERIAL:
        if (refill_fragment_sent(&business.cache) != 0) { return business_fail(GW_BUS_MATERIAL, now); }
        ++g_gateway_business_records.fragments_sent;
        break;
    case GW_IO_QUERY:
        if (issue(GW_PORT_P2, GW_IO_CREDIT, 0U, WIRE_P2_COMPACT_STATUS_BYTES) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        break;
    case GW_IO_CREDIT:
        if (refill_credit(&business.cache, business.session.binding, pending->response, pending->length) != 0) {
            return business_fail(GW_BUS_CREDIT, now);
        }
#if GW_LIVE_REFILL_TRACE
        if (business.refill_trace_active) {
            if (g_gateway_ms - business.refill_trace_ms < 64U) {
                uint32_t us = (uint16_t)(Timebase_Microseconds() - business.refill_trace_us);
                GatewayRefillTiming *stats = &g_gateway_refill_timing;
                if (!stats->count || us < stats->min_us) { stats->min_us = us; }
                if (us > stats->max_us) { stats->max_us = us; }
                stats->sum_us += us;
                ++stats->count;
            } else {
                ++g_gateway_refill_timing.invalid;
            }
            business.refill_trace_active = 0U;
        }
#endif
        ++g_gateway_business_records.credit_queries;
        Records_MetricMax(GW_METRIC_CREDIT_ROUND_TRIP, RuntimeClock_WallCycles() - business.credit_started_cycle);
        business.prequery = 0U;
        break;
    }
    return 0;
}

static int generate_material(uint32_t now)
{
    int status;
    uint32_t started_cycle;
    if (!business.generating && business.cache.next_generate < business.cache.end && refill_space(&business.cache)) {
        const DealerSeed seeds[2] = {
            {business.session.dealer_keys[0], business.session.dealer_digests[0]},
            {business.session.dealer_keys[1], business.session.dealer_digests[1]}};
        business.dealer_step = business.cache.next_generate;
        if (client_dealer_begin(&business.dealer, seeds, business.dealer_step,
                                business.session.random, business.session.random_context) != 0) {
            return business_fail(GW_BUS_MATERIAL, now);
        }
        business.generating = 1U;
        business.dealer_cpu_cycles = 0U;
    }
    if (!business.generating) { return 0; }
    started_cycle = RuntimeClock_Cycles();
    status = client_dealer_poll(&business.dealer);
    {
        uint32_t elapsed = RuntimeClock_Cycles() - started_cycle;
        business.dealer_cpu_cycles += elapsed;
        Records_MetricMax(GW_METRIC_COMPUTE_SLICE, elapsed);
    }
    if (status < 0) { return business_fail(GW_BUS_MATERIAL, now); }
    if (status == 1) {
        const RuntimeCorrection *material = client_dealer_peek(&business.dealer);
        int stored = material == NULL ? -1 : refill_store(&business.cache, business.dealer_step, material);
        client_dealer_clear(&business.dealer);
        Records_MetricMax(GW_METRIC_DEALER_CPU, business.dealer_cpu_cycles);
        if (stored != 0) {
            return business_fail(GW_BUS_MATERIAL, now);
        }
        business.generating = 0U;
        ++g_gateway_business_records.generated;
    }
    return 1;
}

static int maintain(uint32_t now)
{
    GatewayLinkRequest *request;
    MaterialRefill *cache = &business.cache;
    if (business.links[GW_PORT_P2].pending) { return 0; }
#if THREE_BOARD_IP570_STATE3 && GW_ENABLE_MOTOR_SPI
    if (business.permit_queued) {
        if (issue(GW_PORT_P2, GW_IO_PERMIT, sizeof(business.queued_permit), 0U) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        memcpy(business.links[GW_PORT_P2].request.tx, business.queued_permit, sizeof(business.queued_permit));
        business.permit_queued = 0U;
        return 1;
    }
#endif
#if THREE_BOARD_IP570_STATE3 && !SC_DRIVE_NO_CORRECTION
    if (business.drive_share_pending) {
        if (issue(GW_PORT_P2, GW_IO_DRIVE_CORRECTION, CLIENT_DRIVE_CORRECTION_BYTES, 0U)!=0) {
            return business_fail(GW_BUS_LINK, now);
        }
        memcpy(business.links[GW_PORT_P2].request.tx,business.drive_share,sizeof(business.drive_share));
        wipe(business.drive_share,sizeof(business.drive_share));
        business.drive_share_pending=0U;
        return 1;
    }
#endif
    if (!business.refill_active) { return 0; }
    if (business.prequery || cache->provisional) {
        if (issue(GW_PORT_P2, GW_IO_QUERY, WIRE_P2_COMPACT_OVERHEAD, 0U) != 0 ||
            refill_encode_query(cache, business.session.binding, business.links[GW_PORT_P2].request.tx) != 0) {
            return business_fail(GW_BUS_CREDIT, now);
        }
        business.credit_started_cycle = RuntimeClock_WallCycles();
        return 1;
    }
    if (cache->stock < business.target_stock) {
        RefillSlot *slot = &cache->slots[(unsigned)(cache->next_send % GW_REFILL_CACHE_SLOTS)];
        if (slot->state != 1U || slot->step != cache->next_send) { return 0; }
        if (issue(GW_PORT_P2, GW_IO_MATERIAL, WIRE_P2_COMPACT_MAX_BYTES, 0U) != 0) {
            return business_fail(GW_BUS_LINK, now);
        }
        request = &business.links[GW_PORT_P2].request;
        if (cache->fragment == 0U && business.state != GW_FLOW_PRELOAD) {
#if GW_LIVE_REFILL_TRACE
            business.refill_trace_ms = g_gateway_ms;
            business.refill_trace_us = Timebase_Microseconds();
            business.refill_trace_active = 1U;
#endif
            Records_MetricMax(GW_METRIC_REFILL_START, RuntimeClock_WallCycles() - business.refill_started_cycle);
        }
        request->step = cache->next_send;
        if (refill_encode_fragment(cache, business.session.binding, request->tx) != 0) {
            return business_fail(GW_BUS_MATERIAL, now);
        }
        if (cache->fragment == 0U) { InventoryTrace_Event('C', request->step); }
        return 1;
    }
    business.refill_active = 0U;
    return 1;
}

static int next_round_ready(void)
{
    const GatewayPending *p2 = &business.links[GW_PORT_P2];
    if (!business.round.prepared || business.links[GW_PORT_P1].pending) { return 0; }
#if THREE_BOARD_IP570_STATE3 && !SC_DRIVE_NO_CORRECTION
    if (business.drive_share_pending) { return 0; }
#endif
#if THREE_BOARD_IP570_STATE3 && GW_ENABLE_MOTOR_SPI
    if (business.state == GW_FLOW_MAINTENANCE) {
        /* Confirmed stock covers the next absolute step. Future fragments and
         * credit checks can finish after READY, with permit priority at input. */
        return business.cache.base == business.round.step && business.cache.stock != 0U &&
            (!p2->pending || p2->request.kind == GW_IO_MATERIAL ||
             p2->request.kind == GW_IO_QUERY || p2->request.kind == GW_IO_CREDIT);
    }
#endif
    return (business.state == GW_FLOW_PRELOAD || business.state == GW_FLOW_MAINTENANCE) &&
        !business.refill_active && !p2->pending;
}

static int business_poll(uint32_t now)
{
    int work = 0;
    enum { MAX_TRANSITIONS = 4 };
    unsigned transition;
    if (expired(now)) { business_fail(GW_BUS_TIMEOUT, now); return 0; }
    /* Drain a bounded number of event transitions. P1 is always consumed before
     * P2 maintenance, and publishing never waits for the refill target. */
    for (transition = 0U; transition < MAX_TRANSITIONS; ++transition) {
        unsigned completions;
        int progress = business.driver.poll(business.driver.context, now);
        work |= progress;
        if (business.state == GW_FLOW_FAULT) { return 0; }
        completions = (business.links[GW_PORT_P1].pending && business.links[GW_PORT_P1].completed) ||
                      (business.links[GW_PORT_P2].pending && business.links[GW_PORT_P2].completed);
        if (completed(GW_PORT_P1, now) != 0 || completed(GW_PORT_P2, now) != 0) { return 0; }
        if (business.state == GW_FLOW_BIND) { return work; }
        if (business.state == GW_FLOW_ROUND && business.round.received == 3U) {
            business.output_step = business.round.step;
            if (client_round_take(&business.round, now, business.session.output_limit_q32, &business.output) != 1) {
                business_fail(GW_BUS_RESULT, now); return 0;
            }
            g_gateway_business_records.published_step = business.output_step;
            g_gateway_business_records.result_ms = now;
#if !THREE_BOARD_IP570_DRIVE || !GW_ENABLE_MOTOR_SPI
            Records_TraceOutput(business.output, now);
#endif
            Records_MetricMax(GW_METRIC_P1_PUBLISH, RuntimeClock_WallCycles() - business.p1_received_cycle);
            flow(GW_FLOW_APPLY);
            /* Give the caller its output before any further material CPU slice.
             * The already initialized refill resumes on the next poll. */
            return 1;
        }
        {
            int status = maintain(now);
            if (status < 0) { return 0; }
            work |= status;
        }
        /* Return to the transport before a dealer slice can stretch CS setup
         * or delay a just-queued transfer. Never skip processing completions. */
        if (progress == GW_LINK_URGENT) {
            if (transition + 1U == MAX_TRANSITIONS) { return 1; }
            continue;
        }
        if (!completions && (!business.links[GW_PORT_P2].pending ||
                             business.links[GW_PORT_P2].acquired)) { break; }
    }
    if (!business.round.active && !business.round.prepared && business.round.step < business.session.end_step) {
        uint32_t started_cycle = RuntimeClock_Cycles();
        if (client_round_prepare(&business.round, business.session.measurement_key) != 0) {
            business_fail(GW_BUS_MATERIAL, now); return 0;
        }
        Records_MetricMax(GW_METRIC_COMPUTE_SLICE, RuntimeClock_Cycles() - started_cycle);
    }
    {
        int generated = generate_material(now);
        if (generated < 0) { return 0; }
        work |= generated;
    }
    if (next_round_ready()) {
        g_gateway_business_records.prepared_ms = now;
        Records_TracePrepared(now, business.cache.stock);
        flow(GW_FLOW_READY);
        work = 1;
    }
    return work;
}

#endif
