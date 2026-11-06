#include "three_board_test.h"
#include "gateway.h"
#include "hardware_links.h"
#include "gateway_config.h"
#include "records.h"
#include <string.h>

#include "three_session.inc"
static unsigned active, row, random_offset, missed_periods, sample_started, run_requested, prepared_reported;
static uint32_t next_sample;

static int public_random(void *context, uint8_t *out, size_t length)
{
    WireSeedStream stream;
    int result;
    (void)context;
    if (length!=64U || random_offset>=24U*64U || (random_offset%64U)!=0U) { return -1; }
    if (wire_seed_stream_init_id(&stream,three_mask_key,three_first+random_offset/64U,4U)!=0) { return -1; }
    result=wire_seed_read(&stream,out,64U);
    memset(&stream,0,sizeof(stream));
    if (result!=0) { return -1; }
    random_offset+=64U;
    return 0;
}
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
int ThreeBoardTest_Prepare(uint32_t now)
{
    GatewaySessionConfig config;
    GatewaySession checked = {0};
    if (active || Records_ExportBusy() ||
        (g_gateway_records.status != GW_READY && g_gateway_records.status != GW_PASS &&
         g_gateway_records.status != GW_FAIL)) { return -1; }
    memset(&config, 0, sizeof(config));
    config.run = three_run; config.identity = three_identity; config.epoch = three_epoch;
    config.first_step = three_first; config.steps = 24U; config.output_limit_q32 = 10LL << 32;
    config.round_budget_ms = GW_TEST_ROUND_BUDGET_MS;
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
    random_offset = row = missed_periods = sample_started = run_requested = prepared_reported = 0U;
    if (Gateway_LoadSession(&config, GatewayLinks_Driver(), now) != 0) { return -1; }
    Records_Metadata(three_binding, three_manifest, three_controller, three_first);
    active = 1U;
    next_sample = now;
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
    if (state == GW_FLOW_READY && row < 24U && (!sample_started || (int32_t)(now - next_sample) >= 0)) {
        if (sample_started && now != next_sample) { ++missed_periods; }
        if (Gateway_SubmitMeasurement(three_first + row, three_y[row], now, now) != 0) { return fail(300U); }
        sample_started = 1U;
        next_sample = now + GW_TEST_PERIOD_MS;
    }
    status = Gateway_TakeOutput(&step, &output, now);
    if (status < 0) { return fail(301U); }
    if (status == 1) {
        if (row >= 24U || step != three_first + row || output != three_expected[row]) { return fail(302U); }
        if (Gateway_ConfirmApplied(step, 1, now) != 0) { return fail(301U); }
        g_gateway_records.public_output_q32[row] = output;
        g_gateway_records.public_completed = ++row;
    }
    if (Gateway_State() == GW_FLOW_DONE) {
        Records_Progress(PROGRESS_REPLAY_COMPLETE);
        if (row != 24U || GatewayLinks_TerminalBegin(three_first + 23U, three_manifest, 1U, row, 0U, now) != 0) {
            return fail(303U);
        }
        active = 2U;
    }
    return 0;
}
