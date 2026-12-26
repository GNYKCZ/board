/* Last modified: 2026-11-08 12:21:33 UTC+8. */
#include "three_board_test.h"
#include "gateway.h"
#include "hardware_links.h"
#include "gateway_config.h"
#include "records.h"
#include "p1_link.h"
#if THREE_BOARD_IP570_STATE3
#include "refill.h"
#endif
#include <string.h>
#if GW_ENABLE_MOTOR_SPI
#include "motor_remote.h"
#endif

#if THREE_BOARD_LONG_RUN
#if THREE_BOARD_IP570_BDF2
#include "three_session_ip570_drive3_bdf2.inc"
#elif THREE_BOARD_IP570_VENDOR_AUG
#include "three_session_ip570_drive3_vendor_aug.inc"
#elif THREE_BOARD_IP570_S0
#include "three_session_ip570_drive3_s0.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 8
#if LIVE52_RECEIPT
#include "../../Build/receipt/gateway.inc"
#else
#include "three_session_ip570_drive3_m_netdrive_qx26480.inc"
#endif
#elif THREE_BOARD_IP570_VENDOR_MATCH == 7
#include "three_session_ip570_drive3_m_netdrive_qx22500.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 6
#include "three_session_ip570_drive3_m_netdrive.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 5
#include "three_session_ip570_drive3_vendor_match_qx22000_request_only_r4.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 4
#include "three_session_ip570_drive3_vendor_match_qx22000_request_only_obs24.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 3
#include "three_session_ip570_drive3_vendor_match_qx22000_request_only.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH == 2
#include "three_session_ip570_drive3_vendor_match_qx22000.inc"
#elif THREE_BOARD_IP570_VENDOR_MATCH
#include "three_session_ip570_drive3_vendor_match.inc"
#elif THREE_BOARD_IP570_QOMEGA400_S4
#include "three_session_ip570_drive3_qomega400_s4.inc"
#elif THREE_BOARD_IP570_S4
#include "three_session_ip570_drive3_s4.inc"
#elif THREE_BOARD_IP570_QX20000
#include "three_session_ip570_drive3_qx20000.inc"
#elif THREE_BOARD_IP570_QX24000_R32
#include "three_session_ip570_drive3_qx24000_r32.inc"
#elif THREE_BOARD_IP570_QX38000
#include "three_session_ip570_drive3_qx38000.inc"
#elif THREE_BOARD_IP570_STATE3
#include "three_session_ip570_drive3.inc"
#elif THREE_BOARD_IP570_DRIVE
#include "three_session_ip570_drive.inc"
#elif THREE_BOARD_IP570_SHADOW
#include "three_session_ip570_shadow.inc"
#elif THREE_BOARD_IP570
#include "three_session_ip570.inc"
#else
#include "three_session_long.inc"
#endif
#if !THREE_BOARD_IP570_STATE3
static int32_t reference_state[SC_STATE];
#if THREE_BOARD_IP570_DRIVE
static int32_t reference_velocity_state[2];
void ThreeBoardTest_EstimatedVelocity(const int32_t y[2], int32_t velocity[2])
{
    static const int32_t j_gain[2][2]=IP570_OBSERVER_J_Q16;
    unsigned i;
    for (i=0U;i<2U;++i) {
        int64_t jy=(int64_t)j_gain[i][0]*y[0]+(int64_t)j_gain[i][1]*y[1];
        int64_t value=(int64_t)reference_velocity_state[i]+(jy+(jy<0?-32768:32768))/65536;
        if (value>INT32_MAX) { value=INT32_MAX; }
        if (value<INT32_MIN) { value=INT32_MIN; }
        velocity[i]=(int32_t)value;
    }
}
#endif

/* Public test oracle. This signed fixed-point recurrence is independent of
 * the P boards' field arithmetic and keeps only four states in RAM. */
static int reference_output(unsigned index, const int32_t y[2], int64_t *expected)
{
    WireSeedStream stream;
    uint8_t masks[SC_TRUNC_MASK_BYTES];
    int32_t next[SC_STATE];
    unsigned row, col;
#if THREE_BOARD_IP570_DRIVE
    /* 先交付控制结果，速度日志在 SPI READY 拉起后再计算。 */
    memcpy(reference_velocity_state,reference_state,sizeof(reference_velocity_state));
#endif
    if (wire_seed_stream_init_id(&stream, three_mask_key, three_first + index, 4U) != 0 ||
        wire_seed_read(&stream, masks, sizeof(masks)) != 0) { return -1; }
    memset(&stream, 0, sizeof(stream));
    for (row = 0U; row < SC_ROWS; ++row) {
        int64_t value = 0;
        for (col = 0U; col < SC_INNER; ++col) {
            int32_t input = col < SC_STATE ? reference_state[col] : y[col - SC_STATE];
int32_t coefficient=three_matrix[row][col];
            value += (int64_t)coefficient * input;
        }
        if (row == SC_STATE) { *expected = value; }
        else {
            int32_t noise = (int32_t)((unsigned)masks[SC_TRUNC_MASK_STRIDE * row + SC_TRUNC_R_BYTES] |
                                      ((unsigned)masks[SC_TRUNC_MASK_STRIDE * row + SC_TRUNC_R_BYTES + 1U] << 8)) - 32768;
            int64_t rounded = value + noise + 32768;
            int64_t scaled = rounded / 65536;
            if (rounded < 0 && rounded % 65536 != 0) { --scaled; }
            if (scaled < INT32_MIN || scaled > INT32_MAX) { return -1; }
            next[row] = (int32_t)scaled;
        }
    }
    memcpy(reference_state, next, sizeof(next));
    return 0;
}
#endif
#else
#include "three_session.inc"
#endif
static unsigned active, random_offset, run_requested;
#if !THREE_BOARD_IP570_STATE3
static unsigned row, missed_periods, sample_started, prepared_reported;
static uint32_t next_sample;
#endif

unsigned ThreeBoardTest_RandomBytes(void) { return random_offset; }
#if THREE_BOARD_IP570_STATE3
#if !LIVE52_RECEIPT
/* The dealer can hold a full local window beyond the confirmed peer window.
 * The current step remains live until the applied PWM arrives. */
enum { THIRD_MASK_WINDOW = 2U * REFILL_SLOTS + 1U };
static uint16_t third_mask[THIRD_MASK_WINDOW];

int ThreeBoardTest_DriveThirdCorrection(unsigned index, int64_t requested_q32,
                                       int32_t delta_q16, int32_t applied_q16, int32_t *r_delta_q16)
{
    unsigned generated=random_offset/SC_TRUNC_MASK_BYTES;
    int64_t rounded, pending, correction;
    if (index>=generated || generated-index>THIRD_MASK_WINDOW) { return -1; }
    /* Rows 2 and 3 are identical. The dealer r-prime mask give the
     * same rounding offset used when the two peers truncate row 2. */
    rounded=requested_q32+third_mask[index%THIRD_MASK_WINDOW];
    pending=rounded/65536;
    if (rounded<0 && rounded%65536!=0) { --pending; }
    correction=(int64_t)applied_q16-pending;
    if (correction<(int64_t)delta_q16-1 || correction>(int64_t)delta_q16+1) { return -1; }
    *r_delta_q16=(int32_t)correction;
    return 0;
}
#endif
#else
int ThreeBoardTest_SetInitialState(const int32_t state[4])
{
#if THREE_BOARD_IP570_DRIVE
    if (!state || active!=1U || row || run_requested) { return -1; }
    memcpy(reference_state,state,sizeof(reference_state));
    return 0;
#else
    (void)state; return -1;
#endif
}

int ThreeBoardTest_CheckOutput(unsigned index, int64_t actual)
{
    int64_t expected=0;
    if (index >= THREE_RUN_STEPS) { return -1; }
#if THREE_BOARD_LONG_RUN
    if (reference_output(index, three_y[index % THREE_INPUT_STEPS], &expected) != 0 ||
        (index >= THREE_RUN_STEPS - 24U && expected != three_expected[index - (THREE_RUN_STEPS - 24U)])) { return -1; }
#else
    expected = three_expected[index];
#endif
    return actual == expected ? 0 : -1;
}

int ThreeBoardTest_CheckMeasurementOutput(unsigned index, const int32_t y[2], int64_t actual)
{
#if THREE_BOARD_IP570_SHADOW
    int64_t expected=0;
    if (index >= THREE_RUN_STEPS || y == NULL || reference_output(index, y, &expected) != 0) { return -1; }
    return actual == expected ? 0 : -1;
#else
    (void)y;
    return ThreeBoardTest_CheckOutput(index, actual);
#endif
}

#if THREE_BOARD_IP570_DRIVE
int ThreeBoardTest_ApplyDriveCorrection(int32_t delta_q16, int32_t applied_q16, int32_t *r_delta_q16)
{
    int32_t correction[4];
    int32_t next[SC_STATE];
    int64_t r_delta=(int64_t)applied_q16-reference_state[2];
    unsigned i;
    /* Row 3 was truncated by 2PC. Cancel that actual value to keep r exact. */
    if (r_delta<delta_q16-1 || r_delta>delta_q16+1) { return -1; }
    *r_delta_q16=(int32_t)r_delta;
    client_drive_state_correction(delta_q16,*r_delta_q16,correction);
    for (i=0U;i<SC_STATE;++i) {
        int64_t value=(int64_t)reference_state[i]+correction[i];
        if (value<INT32_MIN || value>INT32_MAX) { return -1; }
        next[i]=(int32_t)value;
    }
    memcpy(reference_state,next,sizeof(next));
    return 0;
}
#endif
#endif

void ThreeBoardTest_Cancel(void)
{
    active=run_requested=0;
    Gateway_StopSession();
}

static int public_random(void *context, uint8_t *out, size_t length)
{
    WireSeedStream stream;
    int result;
    (void)context;
    if (length!=SC_TRUNC_MASK_BYTES || random_offset>=THREE_RUN_STEPS*SC_TRUNC_MASK_BYTES || (random_offset%SC_TRUNC_MASK_BYTES)!=0U) { return -1; }
    if (wire_seed_stream_init_id(&stream,three_mask_key,three_first+random_offset/SC_TRUNC_MASK_BYTES,4U)!=0) { return -1; }
    result=wire_seed_read(&stream,out,SC_TRUNC_MASK_BYTES);
    memset(&stream,0,sizeof(stream));
    if (result!=0) { return -1; }
#if THREE_BOARD_IP570_STATE3 && !LIVE52_RECEIPT
    third_mask[(random_offset/SC_TRUNC_MASK_BYTES)%THIRD_MASK_WINDOW]=(uint16_t)((unsigned)out[2U*SC_TRUNC_MASK_STRIDE+SC_TRUNC_R_BYTES] | ((unsigned)out[2U*SC_TRUNC_MASK_STRIDE+SC_TRUNC_R_BYTES+1U]<<8));
#endif
    random_offset+=SC_TRUNC_MASK_BYTES;
    return 0;
}
#if !THREE_BOARD_IP570_STATE3
static int fail(unsigned reason)
{
    unsigned phase = Gateway_State();
    Gateway_StopSession();
    g_gateway_business_records.fault_phase = phase;
    Records_Fail(reason); Records_Progress(PROGRESS_FAIL);
    Records_TestCounters(missed_periods, random_offset);
    Records_Freeze();
    active = 0U;
    return -1;
}
#endif
int ThreeBoardTest_Prepare(uint32_t now)
{
    GatewaySessionConfig config;
    GatewaySession checked = {0};
    if (active || Records_ExportBusy() ||
        (g_gateway_records.status != GW_READY && g_gateway_records.status != GW_PASS &&
         g_gateway_records.status != GW_FAIL)) { return -1; }
    memset(&config, 0, sizeof(config));
    config.run = three_run; config.identity = three_identity; config.epoch = three_epoch;
    config.first_step = three_first; config.steps = THREE_RUN_STEPS; config.output_limit_q32 = 10LL << 32;
#if THREE_BOARD_IP570
#if !GW_ENABLE_MOTOR_SPI
#error IP570 public replay requires the M transport
#endif
    config.output_limit_q32 = MR_U_LIMIT_Q32;
#endif
    config.round_budget_ms = THREE_BOARD_LONG_RUN ? GW_TEST_PERIOD_MS : GW_TEST_ROUND_BUDGET_MS;
#if GW_ENABLE_MOTOR_SPI && MR_LONG_RUN
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    config.round_budget_ms = 55U;
#else
    config.round_budget_ms = MR_PERIOD_US / 1000U;
#endif
#endif
    config.startup_budget_ms = GW_BOOT_TIMEOUT_MS;
    config.maintenance_budget_ms = GW_BOOT_TIMEOUT_MS;
    memcpy(config.dealer_keys, three_keys, sizeof(three_keys));
    memcpy(config.measurement_key, three_measurement_key, sizeof(three_measurement_key));
    config.random = public_random;
    if (session_configure(&checked, &config) != 0) { return -1; }
    if (memcmp(checked.binding, three_binding, 32U) != 0) { session_stop(&checked); return -1; }
    session_stop(&checked);
    Gateway_StopSession();
    if (GatewayLinks_Configure(three_binding, three_first, three_boot) != 0) { return -1; }
    random_offset = run_requested = 0U;
#if !THREE_BOARD_IP570_STATE3
    row = missed_periods = sample_started = prepared_reported = 0U;
#endif
#if THREE_BOARD_IP570_STATE3 && !LIVE52_RECEIPT
    if (memcmp(three_matrix[2],three_matrix[3],sizeof(three_matrix[2]))!=0) { return -1; }
#elif THREE_BOARD_LONG_RUN && !THREE_BOARD_IP570_STATE3
    memcpy(reference_state, three_initial, sizeof(reference_state));
#endif
    if (Gateway_LoadSession(&config, GatewayLinks_Driver(), now) != 0) { return -1; }
    Records_Metadata(three_binding, three_manifest, three_controller, three_first);
    active = 1U;
#if !THREE_BOARD_IP570_STATE3
    next_sample = now;
#endif
    return 0;
}
int ThreeBoardTest_Start(uint32_t now)
{
    if (active!=1U || run_requested || Gateway_State()!=GW_FLOW_READY ||
        GatewayLinks_StartupLost() || Records_ExportBusy()) { return -1; }
    run_requested=1U;
    GatewayLinks_RequestStart(now);
    return 0;
}
#if !THREE_BOARD_IP570_STATE3
int ThreeBoardTest_Poll(uint32_t now)
{
    uint64_t step;
    int64_t output;
    enum GatewayFlow state;
    int status;
    if (!active) { return 0; }
    if (!sample_started && Gateway_State()==GW_FLOW_FAULT &&
        g_gateway_business_records.first_error==GW_BUS_MATERIAL) {
        /* A bounded PRG failure is terminal, never an automatic startup retry. */
        Records_Progress(PROGRESS_FAIL); Records_Freeze(); active=0U; return -1;
    }
    if (!sample_started && (Gateway_State()==GW_FLOW_FAULT || GatewayLinks_StartupLost())) {
        active=0U; Gateway_StopSession(); Records_Progress(PROGRESS_RETRY);
        return ThreeBoardTest_Prepare(now);
    }
    Gateway_RenewStartupWait(now);
    if (active == 2U) {
        status = GatewayLinks_TerminalPoll(now);
        if (status < 0) { return fail(303U); }
        if (status == 1) {
            g_gateway_records.status = GW_PASS;
            Records_Progress(PROGRESS_PASS);
            Records_TestCounters(missed_periods, random_offset);
            Records_Freeze();
            active = 0U;
        }
        return 0;
    }
    state = Gateway_State();
    if (state == GW_FLOW_FAULT) {
        Records_TestCounters(missed_periods, random_offset);
        Records_Progress(PROGRESS_FAIL); Records_Freeze(); active = 0U; return -1;
    }
    if (state==GW_FLOW_READY && !prepared_reported) {
        prepared_reported=1U; Records_Progress(PROGRESS_PREPARED);
    }
    if (!run_requested || (!sample_started && !GatewayLinks_ReadyToRun())) { return 0; }
    if (!sample_started) { GatewayLinks_CommitStartup(); Records_Progress(PROGRESS_REPLAY_START); }
    if (THREE_BOARD_LONG_RUN && sample_started && row < THREE_RUN_STEPS &&
        (int32_t)(now - next_sample) >= (int32_t)GW_TEST_PERIOD_MS) {
        ++missed_periods; return fail(304U);
    }
    if (state == GW_FLOW_READY && row < THREE_RUN_STEPS && (!sample_started || (int32_t)(now - next_sample) >= 0)) {
        if (sample_started && now != next_sample) { ++missed_periods; }
        if (Gateway_SubmitMeasurement(three_first + row, three_y[row % THREE_INPUT_STEPS], now, now) != 0) { return fail(300U); }
        next_sample = THREE_BOARD_LONG_RUN && sample_started ? next_sample + GW_TEST_PERIOD_MS : now + GW_TEST_PERIOD_MS;
        sample_started = 1U;
    }
    status = Gateway_TakeOutput(&step, &output, now);
    if (status < 0) { return fail(301U); }
    if (status == 1) {
        if (step != three_first + row || ThreeBoardTest_CheckOutput(row,output) != 0) { return fail(302U); }
        if (Gateway_ConfirmApplied(step, 1, now) != 0) { return fail(301U); }
        g_gateway_records.public_output_q32[row % 24U] = output;
        g_gateway_records.public_completed = ++row;
    }
    if (Gateway_State() == GW_FLOW_DONE) {
        Records_Progress(PROGRESS_REPLAY_COMPLETE);
        if (row != THREE_RUN_STEPS || GatewayLinks_TerminalBegin(three_first + THREE_RUN_STEPS - 1U, three_manifest, 1U, row, 0U, now) != 0) {
            return fail(303U);
        }
        active = 2U;
    }
    return 0;
}
#endif
