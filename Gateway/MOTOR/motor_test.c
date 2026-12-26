/* Last modified: 2026-11-08 13:15:11 UTC+8. */
#include "motor_test.h"
#include "motor_remote.h"
#include "spi1_m.h"
#include "gateway.h"
#include "gateway_config.h"
#if GW_DEADZONE_TRIM
#include "dz_trim.h"
#endif
#include "three_board_test.h"
#include "hardware_links.h"
#include "records.h"
#include "timebase.h"
#include "stm32f10x.h"
#include <string.h>
#if GW_ENABLE_MOTOR_SPI
#if THREE_BOARD_IP570_BDF2 && (GW_DEADZONE_TRIM || GW_POSITION_INTEGRAL || MR_LOW_SPEED_COMP || !GW_STATE3_FULL_TRACE)
#error The BDF2 drive test requires full trace and no supplemental control
#endif
#if MR_LONG_RUN != THREE_BOARD_LONG_RUN
#error M and Gateway replay lengths must agree
#endif
#if THREE_BOARD_IP570_DRIVE && MR_DRIVE_WARMUP_STEPS != IP570_DRIVE_WARMUP_STEPS
#error Drive warmup length must agree across all boards
#endif
#if (THREE_BOARD_IP570_QX24000_R32 || THREE_BOARD_IP570_QX20000 || \
     THREE_BOARD_IP570_S4 || THREE_BOARD_IP570_QOMEGA400_S4 || THREE_BOARD_IP570_VENDOR_MATCH) && \
    (MR_LOW_SPEED_COMP || GW_DEADZONE_TRIM || GW_POSITION_INTEGRAL)
#error This observer retune uses the uncompensated actuator
#endif
#if MR_LOW_SPEED_COMP && (!THREE_BOARD_IP570_STATE3 || !GW_STATE3_FULL_TRACE || GW_POSITION_INTEGRAL || THREE_BOARD_IP570_QX38000)
#error Unsupported controller configuration for the low-speed trial
#endif
#if MR_LOW_SPEED_COMP
static MrLowSpeedState low_speed;
static int16_t low_speed_trim_q14;
#endif
#if GW_DEADZONE_TRIM
#if MR_LOW_SPEED_COMP
#error The dead-zone supplement and the M-side low-speed trial must not share a run
#endif
static DzTrimState dz_trim;
static int32_t dz_position_q16, dz_angle_q16;
static int64_t dz_trim_q32;
static int64_t sent_voltage_q32;
#endif
#if THREE_BOARD_IP570_STATE3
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
#else
#include "three_session_ip570_drive3.inc"
#endif
static uint16_t sample_tick;
#elif THREE_BOARD_IP570_DRIVE
#include "three_session_ip570_drive.inc"
static uint16_t sample_tick;
#elif THREE_BOARD_IP570_SHADOW
#include "three_session_ip570_shadow.inc"
#elif THREE_BOARD_IP570
#include "three_session_ip570.inc"
#elif THREE_BOARD_LONG_RUN
#include "three_session_long.inc"
#else
#include "three_session.inc"
#endif

volatile MotorTestDiagnostics g_motor_test;
enum { WAIT_HELLO, WAIT_FIRST, WAIT_OUTPUT, WAIT_READ, WAIT_ACK,
       WAIT_NEXT, TERMINAL, DONE, FAILED, WAIT_PREPARATION, WAIT_RETRY_READ, WAIT_RETRY_MEAS,
       WAIT_REPLAY, WAIT_REREAD
};
static unsigned hello_seen, start_requested, committed, row, m_confirmed, ready_reported;
static uint32_t phase_started, last_hello, retry_at, start_at;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
volatile uint32_t g_wl_misses;
volatile uint16_t g_wl_hist[10]; /* <3,3-5,5-7,7-9,9-10.5,10.5-11.5,11.5-12.5,12.5-15,15-20,>=20 ms */
#endif
#if GW_E3_DISTURBANCE
#if !(THREE_BOARD_IP570_DRIVE && GW_STATE3_DISPLAY_TRACE && THREE_BOARD_IP570_VENDOR_MATCH == 8) || \
    IP570_EXPERIMENT_C || IP570_SCHEDULE_REPLAY || !GW_LIVE_REFILL_TRACE
#error The E3 disturbance requires the Live52 drive-correction baseline
#endif
static unsigned disturbance_state;

unsigned MotorTest_DisturbanceState(void)
{
    return disturbance_state;
}

void MotorTest_DisturbanceArm(void)
{
    if (disturbance_state==0U && MotorTest_KeyReady() && !start_requested && !committed) {
        disturbance_state=1U;
    }
}
#endif
#if IP570_SCHEDULE_REPLAY || (defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13)
static int32_t held_measurement[SC_INPUT];
#endif
static uint64_t m_boot, generation;
static unsigned retry_needed;
static unsigned m_key_ready;
static uint32_t preview_sequence,initial_sequence;
#if THREE_BOARD_IP570_DRIVE
static uint32_t preview_at;
static int32_t preview_state[4];
MotorTiming g_motor_timing, g_motor_first_failure;
MotorBudget g_motor_budget;
const char *g_motor_startup_retry="none";
static void save_failed_timing(unsigned reason)
{
    if (g_motor_timing.flags && !g_motor_first_failure.flags) {
        g_motor_timing.fault=reason;
        g_motor_timing.m_fault=g_motor_test.m_fault;
        g_motor_timing.spi_error=g_gm.error;
        g_motor_timing.flow=Gateway_State();
        GatewayLinks_InitialTiming(g_motor_timing.init_ticks,g_motor_timing.init_attempts,&g_motor_timing.init_stage);
        g_motor_first_failure=g_motor_timing;
    }
}
#endif
static int restart(uint32_t now);
static uint8_t response[64];
#if IP570_EXPERIMENT_C
#include "experiment_c.inc"
#endif

#if GW_POSITION_INTEGRAL
/* K_i = 13 V/(m*s), at 20 ms. Position is Q16; voltage state is Q32. */
#define POSITION_INTEGRAL_GAIN_Q16 17039
#define POSITION_INTEGRAL_CAP_Q32 (INT64_C(3) << 31)
#define POSITION_INTEGRAL_Q14_SCALE INT64_C(262144)
static int64_t integral_voltage_q32, sent_voltage_q32;
static int32_t integral_position_q16, integral_angle_q16;
static unsigned integral_dwell;

static void update_position_integral(int32_t pwm)
{
    /* Require 0.5 s of valid near-upright ACKs before accumulating.
     * Hold the previous trim during excursions. */
    if (integral_angle_q16 < -2288 || integral_angle_q16 > 2288 ||
        integral_position_q16 < -7864 || integral_position_q16 > 7864) {
        integral_dwell=0U;
        return;
    }
    if (integral_dwell<25U && ++integral_dwell<25U) { return; }
    if (integral_position_q16>=-131 && integral_position_q16<=131) { return; }
    /* Skip only increments that worsen a voltage or PWM rail limit. */
    if ((integral_position_q16>0 &&
         (sent_voltage_q32>MR_DRIVE_VOLTAGE_Q32 || pwm==MR_DRIVE_PWM_MAX)) ||
        (integral_position_q16<0 &&
         (sent_voltage_q32< -MR_DRIVE_VOLTAGE_Q32 || pwm== -MR_DRIVE_PWM_MAX))) { return; }
    integral_voltage_q32+=(int64_t)POSITION_INTEGRAL_GAIN_Q16*integral_position_q16;
    if (integral_voltage_q32>POSITION_INTEGRAL_CAP_Q32) { integral_voltage_q32=POSITION_INTEGRAL_CAP_Q32; }
    if (integral_voltage_q32< -POSITION_INTEGRAL_CAP_Q32) { integral_voltage_q32= -POSITION_INTEGRAL_CAP_Q32; }
}
#endif

static int public_profile(uint32_t profile) { return profile==MR_WIRE_PROFILE; }
int MotorTest_KeyReady(void)
{
    return g_motor_test.ready && ready_reported && (!THREE_BOARD_IP570_DRIVE || m_key_ready);
}

static int fail(unsigned reason)
{
    if (g_motor_test.phase!=FAILED) {
#if IP570_EXPERIMENT_C
        c_fault(reason);
#endif
#if THREE_BOARD_IP570_DRIVE
        save_failed_timing(reason);
#endif
#if LIVE52_GUARD
        GmFreeze(reason,g_motor_test.phase,row+1U);
#endif
        g_motor_test.error=reason; g_motor_test.last_error=reason;
        retry_needed=1;
        g_motor_test.phase=FAILED;
        GmStop();
        g_gateway_business_records.fault_phase=Gateway_State();
        Gateway_StopSession();
        Records_TestCounters(0U,ThreeBoardTest_RandomBytes());
        Records_Fail(reason); Records_Progress(PROGRESS_FAIL); Records_Freeze();
    }
    return -1;
}
static void make_reply(uint8_t type)
{
    MrFrameProfile(response,type,g_motor_test.session,row,g_motor_test.profile);
    if (type==MR_START || type==MR_PREPARED || type==MR_ARMED) { MrPut64(response+32,m_boot); }
    if (type==MR_START) { MrPut32(response+40,initial_sequence); }
}
int MotorTest_Init(uint32_t now)
{
    memset((void *)&g_motor_test,0,sizeof(g_motor_test));
#if THREE_BOARD_IP570_DRIVE
    memset(&g_motor_timing,0,sizeof(g_motor_timing));
    memset(&g_motor_first_failure,0,sizeof(g_motor_first_failure));
    g_motor_startup_retry="none";
#endif
    generation=(uint64_t)(((uint32_t)BKP->DR3<<16)|BKP->DR2)<<32;
    retry_at=now; retry_needed=0;
    (void)GmInit();
    return restart(now);
}
#if LIVE52_SHARED_RETRY
/* The READY slot after READ carries either a grant or a retry notice.
 * Preserve response, the original sealed RESULT, until a valid READ. */
static int request_read_retry(void)
{
    uint8_t notice[MR_FRAME_BYTES];
    MrFrameProfile(notice,MR_RESEND_READ,g_motor_test.session,row,g_motor_test.profile);
    MrSealFor(notice,g_motor_test.session);
    if (GmReply(notice,1)!=0) { return fail(420U); }
    ++g_motor_budget.retry_count;
    g_motor_budget.last_retry_row=row+1U;
    g_motor_test.phase=WAIT_REPLAY;
    return 0;
}

/* M has drained the grant/notice slot. An explicit, CRC-checked request
 * reopens only the cached result exchange, never the controller round. */
static int replay_result(const uint8_t *f,uint32_t now)
{
    uint64_t reason=MrGet64(f+MR_DATA_OFFSET);
    int prepared=(g_motor_test.phase==WAIT_ACK);
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    if (now-phase_started>=52U) { return fail(427U); }
#else
    if (now-phase_started>=9U) { return fail(427U); }
#endif
    if (prepared) {
        if ((reason!=MR_RESULT && reason!=MR_CONFIRM) ||
            g_motor_budget.last_retry_row==row+1U) { return fail(412U); }
        if (!MrValidProfile(response,MR_CONFIRM,g_motor_test.session,row,g_motor_test.profile)) {
            return fail(420U);
        }
        g_motor_budget.rejected_row=row+1U;
        g_motor_budget.rejected_type=(uint32_t)reason;
        g_motor_budget.rejected_fields=16U;
        ++g_motor_budget.retry_count;
        g_motor_budget.last_retry_row=row+1U;
        response[MR_SHORT_TYPE]=MR_RESULT;
        MrSealFor(response,g_motor_test.session);
    } else {
        if (g_motor_test.phase!=WAIT_REPLAY || reason!=MR_READ ||
            g_motor_budget.last_retry_row!=row+1U) { return fail(412U); }
        if (!MrValidProfile(response,MR_RESULT,g_motor_test.session,row,g_motor_test.profile)) {
            return fail(420U);
        }
    }
    if (GmReply(response,1)!=0) { return fail(420U); }
    g_motor_test.phase=prepared?WAIT_REREAD:WAIT_READ;
    return 0;
}
#endif
static int receive(const uint8_t f[64],uint32_t now)
{
    uint8_t type=MrFrameType(f);
    int32_t y[2];
#if !LIVE52_COMPACT
    uint32_t profile=MrGet32(f+24);
#endif
    if (type==MR_HELLO) {
#if LIVE52_COMPACT
        uint32_t profile=MrGet32(f+24);
#endif
        uint64_t boot=MrGet64(f+32), acknowledged=MrGet64(f+48);
        if ((!public_profile(profile) && (MR_LONG_RUN || profile!=MR_SENSOR_PROFILE)) || !boot ||
            !MrValidProfile(f,MR_HELLO,0,0,profile)) { return 0; }
        g_motor_test.m_fault=MrGet32(f+44);
        g_motor_test.m_state=MrGet32(f+40);
        g_motor_test.m_adc_detail=MrGet32(f+56)>>8;
        m_key_ready=(MrGet32(f+56)&2U)!=0;
        if (committed || (hello_seen && (boot!=m_boot || profile!=g_motor_test.profile ||
            (m_confirmed && acknowledged!=g_motor_test.session)))) {
            if (MR_LONG_RUN && committed) {
                if (g_motor_test.phase==DONE ||
                    (g_motor_test.phase==TERMINAL && boot==m_boot &&
                     acknowledged==g_motor_test.session && MrGet32(f+40)==MR_DONE)) { return 0; }
                return fail(414U);
            }
            if (g_motor_test.phase==DONE && boot==m_boot) { return 0; }
#if THREE_BOARD_IP570_DRIVE
            g_motor_startup_retry=boot!=m_boot?"m_boot_changed":"m_session_changed";
#endif
            if (restart(now)!=0) { return -1; }
        }
#if !THREE_BOARD_IP570_DRIVE
        if (!hello_seen) { Records_Progress(PROGRESS_M_OK); }
#endif
        g_motor_test.profile=profile; m_boot=boot; hello_seen=1; last_hello=now;
        if (!m_confirmed && acknowledged==g_motor_test.session) {
            m_confirmed=1;
#if THREE_BOARD_IP570_DRIVE
            Records_Progress(PROGRESS_M_OK);
#endif
        }
        if (!start_requested) {
            make_reply(THREE_BOARD_IP570_DRIVE && g_motor_test.ready
#if IP570_EXPERIMENT_C
                && c_can_start(now)
#endif
                ?MR_ARMED:MR_PREPARED);
            MrSealFor(response,g_motor_test.session);
            if (GmReply(response,0)!=0) { return 0; }
        }
        return 0;
    }
#if THREE_BOARD_IP570_DRIVE
    if (type==MR_PREVIEW && !committed) {
        unsigned i;
        uint64_t sequence=MrGet64(f+16);
        if (!hello_seen || sequence>UINT32_MAX || !sequence ||
            !MrValidProfile(f,MR_PREVIEW,g_motor_test.session,sequence,g_motor_test.profile)) { return 0; }
        if (start_requested || (preview_sequence && sequence<=preview_sequence)) { return 0; }
        preview_sequence=(uint32_t)sequence; preview_at=now;
        for (i=0;i<4U;++i) {
            preview_state[i]=(int32_t)MrGet32(f+32U+4U*i);
            g_motor_test.preview_state[i]=preview_state[i];
        }
#if IP570_SCHEDULE_REPLAY
        if (preview_state[0]!=IP570_FIXTURE_Z1 || preview_state[1]!=IP570_FIXTURE_Z2 ||
            preview_state[2] || preview_state[3] || MrGet32(f+48) || MrGet32(f+56)) { return fail(404U); }
#endif
        ++g_motor_test.previews;
        g_motor_test.preview_position=(int32_t)MrGet32(f+48);
        g_motor_test.preview_angle=(int32_t)MrGet32(f+56);
        if (MrGet32(f+52)==1U && g_motor_test.ready) {
            g_motor_timing.session_hi=(uint32_t)(g_motor_test.session>>32);
            g_motor_timing.session_lo=(uint32_t)g_motor_test.session;
            g_motor_timing.seq=preview_sequence;
            g_motor_timing.preview_ms=now;
            g_motor_timing.preview_tick=Timebase_Microseconds();
            g_motor_timing.flags=MOTOR_TIMING_PREVIEW;
            if (MotorTest_Start(now)==0) { Records_Progress(PROGRESS_KEY_START); }
        }
        return 0;
    }
#endif
    if (!hello_seen || !MrValidProfile(f,type,g_motor_test.session,row,g_motor_test.profile)) {
#if THREE_BOARD_IP570_DRIVE
        if (committed) {
            /* Capture metadata only. Reject the frame exactly as before.
             * Bit 0 header, 1 session, 2 step, 3 profile/version, 4 CRC. */
            uint8_t expected[MR_FRAME_BYTES];
            MrFrameProfile(expected,type,g_motor_test.session,row,g_motor_test.profile);
            g_motor_budget.rejected_row=row+1U;
            g_motor_budget.rejected_type=type;
#if LIVE52_COMPACT
            if (MrFrameBytes(type)!=MR_FRAME_BYTES) {
                unsigned n=MrFrameBytes(type)-4U;
#if LIVE52_MG1125
                /* A stale session or mode also fails the bound CRC. */
                g_motor_budget.rejected_fields=
                    (f[2]!=expected[2]?1U:0U) |
                    (MrGet16(f)!=row?4U:0U) |
                    (MrGet32(f+n)!=MrBoundCrc(f,n,g_motor_test.session)?16U:0U);
#else
                g_motor_budget.rejected_fields=
                    (memcmp(f+2,expected+2,2)!=0?1U:0U) |
                    (memcmp(f+4,expected+4,8)!=0?2U:0U) |
                    (memcmp(f,expected,2)!=0?4U:0U) |
                    (MrGet32(f+n)!=MrCrc(f,n)?16U:0U);
#endif
            } else
#endif
            g_motor_budget.rejected_fields=
                (memcmp(f,expected,8)!=0?1U:0U) |
                (memcmp(f+8,expected+8,8)!=0?2U:0U) |
                (memcmp(f+16,expected+16,8)!=0?4U:0U) |
                (memcmp(f+24,expected+24,8)!=0?8U:0U) |
                (MrGet32(f+60)!=MrCrc(f,60)?16U:0U);
#if LIVE52_RETRY
#if LIVE52_SHARED_RETRY
            /* M enforces 7500 us on its own sample timer before sending
             * MR_REPLAY. This coarse G bound includes transfer and tick skew. */
            if (hello_seen && type==MR_READ && g_motor_test.phase==WAIT_READ &&
                g_motor_budget.rejected_fields==16U &&
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
                g_motor_budget.last_retry_row!=row+1U && now-phase_started<52U) {
#else
                g_motor_budget.last_retry_row!=row+1U && now-phase_started<9U) {
#endif
                return request_read_retry();
            }
#endif
            /* Never consume a rejected measurement. Only ask for another
             * copy before submission and only once per committed round. */
            if (type==MR_MEAS && g_motor_test.phase==WAIT_NEXT &&
                g_motor_budget.rejected_fields==16U &&
                g_motor_budget.last_retry_row!=row+1U) {
                make_reply(MR_RESEND_MEAS);
                MrSealFor(response,g_motor_test.session);
                if (GmReply(response,1)!=0) { return fail(420U); }
                ++g_motor_budget.retry_count;
                g_motor_budget.last_retry_row=row+1U;
                g_motor_test.phase=WAIT_RETRY_READ;
                phase_started=now;
                return 0;
            }
#endif
        }
#endif
        return committed?fail(404U):0;
    }
#if LIVE52_RETRY
#if LIVE52_SHARED_RETRY
    if (type==MR_REPLAY) { return replay_result(f,now); }
    if (type==MR_READ && MrGet64(f+MR_DATA_OFFSET)!=0) { return fail(412U); }
#endif
    if (g_motor_test.phase==WAIT_RETRY_READ) {
        if (type!=MR_READ) { return fail(412U); }
        g_motor_test.phase=WAIT_RETRY_MEAS;
        return 0;
    }
    if (g_motor_test.phase==WAIT_RETRY_MEAS) {
        if (type!=MR_MEAS) { return fail(412U); }
        g_motor_test.phase=WAIT_NEXT;
    }
#endif
    if (type==MR_MEAS &&
        (g_motor_test.phase==WAIT_FIRST || g_motor_test.phase==WAIT_NEXT)) {
        y[0]=(int32_t)MrGet32(f+MR_DATA_OFFSET); y[1]=(int32_t)MrGet32(f+MR_DATA_OFFSET+4);
        unsigned slot=row%MR_RECORD_STEPS;
#if IP570_SCHEDULE_REPLAY
        int32_t position, angle;
        Ip570FixtureMeasurement(row,&position,&angle);
        if (y[0]!=position || y[1]!=angle) { return fail(405U); }
#endif
#if GW_DEADZONE_TRIM
        /* The supplement only needs the public measurement and the request,
         * so it stays valid without the full three-state trace build. */
        dz_position_q16=y[0]; dz_angle_q16=y[1];
#endif
#if !THREE_BOARD_IP570_STATE3 || GW_STATE3_FULL_TRACE
        g_motor_test.y[slot][0]=y[0]; g_motor_test.y[slot][1]=y[1];
#endif
#if GW_POSITION_INTEGRAL
        integral_position_q16=y[0]; integral_angle_q16=y[1];
#endif
#if GW_E3_DISTURBANCE
        g_motor_test.trace[slot].disturbance_result=E3_DIST_OFF;
#endif
        g_motor_test.submitted_ms[slot]=now;
#if IP570_SCHEDULE_TELEMETRY
        memset((void *)&g_motor_test.trace[slot],0,sizeof(g_motor_test.trace[slot]));
        g_motor_test.trace[slot].g_measurement=Timebase_Microseconds();
#endif
#if THREE_BOARD_IP570_DRIVE
#if LIVE52_MG1125
        sample_tick=MrGet16(f+MR_DATA_OFFSET+8);
#else
        if (MrGet32(f+MR_DATA_OFFSET+8)>UINT16_MAX) { return fail(405U); }
        sample_tick=(uint16_t)MrGet32(f+MR_DATA_OFFSET+8);
#endif
        /* Compare G timestamps only. This is the gap to receipt of the next
         * validated measurement, including its transfer, not M sample slack. */
        if (row && public_profile(g_motor_test.profile)) {
            if ((g_motor_timing.flags&MOTOR_TIMING_READY) && g_motor_timing.ack_row==row &&
                now-g_motor_timing.ready_ms<64U) {
                unsigned gap=(uint16_t)(Timebase_Microseconds()-g_motor_timing.ready_tick);
                if (!g_motor_budget.gaps || gap<g_motor_budget.min_gap_us) {
                    g_motor_budget.min_gap_us=gap;
                    g_motor_budget.gap_row=row;
                }
                ++g_motor_budget.gaps;
            } else { ++g_motor_budget.missing; }
        }
#if !THREE_BOARD_IP570_STATE3
        {
            unsigned i;
            for (i=0U;i<2U;++i) {
                int32_t previous=g_motor_test.y[(row+23U)%24U][i];
                g_motor_test.trace[slot].difference[i]=row?(y[i]-previous)*50:0;
            }
        }
#endif
#endif
        g_motor_test.published_ms[slot]=g_motor_test.ready_ms[slot]=0U;
        g_motor_test.u[slot]=0;
#if LIVE52_RETRY
        if (g_motor_budget.last_retry_row!=row+1U)
#endif
        { phase_started=now; }
        if (public_profile(g_motor_test.profile)) {
            if (row>=THREE_RUN_STEPS ||
#if !THREE_BOARD_IP570_SHADOW
                y[0]!=three_y[slot][0] || y[1]!=three_y[slot][1] ||
#endif
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
                (Gateway_State()!=GW_FLOW_READY &&
                 !(committed && Gateway_State()==GW_FLOW_MAINTENANCE))) {
                return fail(405U);
            }
#else
                (Gateway_State()!=GW_FLOW_READY &&
                 !(IP570_SCHEDULE_REPLAY && committed && Gateway_State()==GW_FLOW_MAINTENANCE))) {
                return fail(405U);
            }
#endif
#if IP570_SCHEDULE_REPLAY || (defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13)
            if (Gateway_State()==GW_FLOW_MAINTENANCE) {
                /* One validated input can arrive while the previous round's
                 * correction or material credit is still in flight. */
                memcpy(held_measurement,y,sizeof(held_measurement));
                g_motor_test.phase=WAIT_PREPARATION;
                return 0;
            }
#endif
            if (!committed) { GatewayLinks_CommitStartup(); }
            if (Gateway_SubmitMeasurement(three_first+row,y,now,now)!=0) { return fail(406U); }
            g_motor_test.phase=WAIT_OUTPUT;
        } else {
            /* Acquisition-only profile. No CTMS force is represented as volts. */
            make_reply(MR_RESULT); MrPut64(response+MR_DATA_OFFSET,0);
            MrSealFor(response,g_motor_test.session);
            g_motor_test.published_ms[slot]=now;
            if (GmReply(response,1)!=0) { return fail(407U); }
            g_motor_test.phase=WAIT_READ;
        }
        committed=1;
#if LIVE52_SHARED_RETRY
    } else if (type==MR_READ && (g_motor_test.phase==WAIT_READ || g_motor_test.phase==WAIT_REREAD)) {
#else
    } else if (type==MR_READ && g_motor_test.phase==WAIT_READ) {
#endif
#if !LIVE52_GUARD
        g_motor_test.phase=WAIT_ACK;
#endif
#if THREE_BOARD_IP570_STATE3 && !SC_DRIVE_NO_CORRECTION
        if (public_profile(g_motor_test.profile) &&
#if LIVE52_SHARED_RETRY
            g_motor_test.phase!=WAIT_REREAD &&
#endif
            Gateway_PrepareDriveMasks(three_first+row,GatewayLinks_BootEpoch(),now)!=0) {
            return fail(409U);
        }
#endif
#if LIVE52_GUARD
        /* Grant only the exact result previously advertised for this row. */
        if (!MrValidProfile(response,MR_RESULT,g_motor_test.session,row,g_motor_test.profile)) {
            return fail(420U);
        }
        response[MR_SHORT_TYPE]=MR_CONFIRM;
        MrSealFor(response,g_motor_test.session);
        if (GmReply(response,1)!=0) { return fail(420U); }
        g_motor_test.phase=WAIT_ACK;
#endif
    } else if (type==(THREE_BOARD_IP570_DRIVE && !IP570_SCHEDULE_REPLAY?MR_APPLIED:MR_VIRTUAL_APPLIED) && g_motor_test.phase==WAIT_ACK) {
        unsigned slot=row%MR_RECORD_STEPS;
#if IP570_EXPERIMENT_C
        int64_t sent=c_run.sent_q32;
#elif GW_E3_DISTURBANCE
        int64_t sent=g_motor_test.u[slot];
        if (g_motor_test.trace[slot].disturbance_result==E3_DIST_INJECTED) { sent-=E3_DIST_MAG_Q32; }
#elif GW_POSITION_INTEGRAL || GW_DEADZONE_TRIM
        int64_t sent=sent_voltage_q32;
#else
        int64_t sent=g_motor_test.u[slot];
#endif
        if ((int64_t)MrGet64(f+MR_DATA_OFFSET)!=sent) { return fail(408U); }
#if THREE_BOARD_IP570_DRIVE
        {
#if LIVE52_MG1125
            int32_t pwm=(int32_t)MrGet32(f+MR_DATA_OFFSET+10);
            uint32_t supply=MrGet32(f+MR_DATA_OFFSET+14);
#else
            int32_t pwm=(int32_t)MrGet32(f+MR_DATA_OFFSET+12);
            uint32_t supply=MrGet32(f+MR_DATA_OFFSET+16);
#endif
#if !GW_STATE3_DISPLAY_TRACE || (THREE_BOARD_IP570_VENDOR_MATCH < 3 || THREE_BOARD_IP570_VENDOR_MATCH == 8)
            int64_t applied_q32;
#endif
#if LIVE52_RECEIPT
            int32_t applied_q16;
#elif (THREE_BOARD_IP570_VENDOR_MATCH < 3 || THREE_BOARD_IP570_VENDOR_MATCH == 8)
            int64_t difference_q32;
            int32_t delta_q16, applied_q16, r_delta_q16;
#endif
#if LIVE52_MG1125
            uint32_t boundary=MrGet16(f+MR_DATA_OFFSET+8), result=MrGet16(f+MR_DATA_OFFSET+18);
#else
            uint32_t boundary=MrGet32(f+MR_DATA_OFFSET+8), result=MrGet32(f+MR_DATA_OFFSET+20);
#endif
            unsigned apply_age=(uint16_t)(boundary-sample_tick);
            unsigned command_age=(uint16_t)(result-sample_tick);
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            int wl_missed=(command_age>=MR_COMMAND_DEADLINE_US);
#endif
            g_motor_timing.ack_tick=Timebase_Microseconds();
            g_motor_timing.ack_ms=now;
            g_motor_timing.ack_row=row+1U;
            g_motor_timing.ready_ms=g_motor_timing.ready_tick=0U;
            g_motor_timing.flags=(g_motor_timing.flags&~MOTOR_TIMING_READY)|MOTOR_TIMING_ACK;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            if (boundary>UINT16_MAX || result>UINT16_MAX ||
                apply_age<MR_APPLY_US || apply_age>MR_BOUNDARY_LATEST_US ||
                (wl_missed && (command_age>=MR_WIRELESS_DRAIN_US || pwm!=0))) { return fail(408U); }
            if (wl_missed) { ++g_wl_misses; }
#else
            if (boundary>UINT16_MAX || result>UINT16_MAX ||
                apply_age<MR_APPLY_US || apply_age>MR_BOUNDARY_LATEST_US ||
                command_age>=MR_COMMAND_DEADLINE_US) { return fail(408U); }
#endif
            if (supply<7000U || supply>14000U) { return fail(408U); }
#if MR_LOW_SPEED_COMP
            sent+=(int64_t)low_speed_trim_q14*MR_TRIM_Q32_SCALE;
#endif
#if IP570_SCHEDULE_REPLAY
            if (pwm!=IP570_FIXTURE_PWM(row) || supply!=IP570_FIXTURE_SUPPLY_MV) { return fail(408U); }
#elif defined(MR_MOTION_FF_LIMIT_MV)
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            if (!wl_missed && (pwm < MrDrivePwm(sent-MR_MOTION_FF_LIMIT_Q32,supply) ||
                pwm > MrDrivePwm(sent+MR_MOTION_FF_LIMIT_Q32,supply))) { return fail(408U); }
#else
            if (pwm < MrDrivePwm(sent-MR_MOTION_FF_LIMIT_Q32,supply) ||
                pwm > MrDrivePwm(sent+MR_MOTION_FF_LIMIT_Q32,supply)) { return fail(408U); }
#endif
#else
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            if (!wl_missed && pwm!=MrDrivePwm(sent,supply)) { return fail(408U); }
#else
            if (pwm!=MrDrivePwm(sent,supply)) { return fail(408U); }
#endif
#endif
#if !GW_STATE3_DISPLAY_TRACE || (THREE_BOARD_IP570_VENDOR_MATCH < 3 || THREE_BOARD_IP570_VENDOR_MATCH == 8)
            applied_q32=(int64_t)pwm*supply*INT64_C(4294967296)/7200000;
#endif
#if LIVE52_RECEIPT
            applied_q16=(int32_t)((applied_q32+(applied_q32<0?-32768:32768))/65536);
            if (Gateway_ConfirmVoltage(three_first+row,GatewayLinks_BootEpoch(),applied_q16,now)!=0) {
                return fail(409U);
            }
#elif THREE_BOARD_IP570_VENDOR_MATCH >= 3 && THREE_BOARD_IP570_VENDOR_MATCH != 8
            /* Complete the same maintenance exchange with a zero state delta. */
            if (Gateway_ConfirmDriveApplied(three_first+row,GatewayLinks_BootEpoch(),0,0,now)!=0) {
                return fail(409U);
            }
#else
            /* Use the acknowledged PWM and supply, including duty quantization. */
            difference_q32=applied_q32-g_motor_test.u[slot];
            delta_q16=(int32_t)((difference_q32+(difference_q32<0?-32768:32768))/65536);
            applied_q16=(int32_t)((applied_q32+(applied_q32<0?-32768:32768))/65536);
#if THREE_BOARD_IP570_STATE3
            if (ThreeBoardTest_DriveThirdCorrection(row,g_motor_test.u[slot],delta_q16,applied_q16,&r_delta_q16)!=0 ||
#else
            if (ThreeBoardTest_ApplyDriveCorrection(delta_q16,applied_q16,&r_delta_q16)!=0 ||
#endif
                Gateway_ConfirmDriveApplied(three_first+row,GatewayLinks_BootEpoch(),delta_q16,r_delta_q16,now)!=0) {
                return fail(409U);
            }
#endif
#if GW_POSITION_INTEGRAL
            update_position_integral(pwm);
#endif
#if IP570_SCHEDULE_TELEMETRY
            g_motor_test.trace[slot].m_sample=sample_tick;
            g_motor_test.trace[slot].m_command=(uint16_t)result;
            g_motor_test.trace[slot].m_boundary=(uint16_t)boundary;
            g_motor_test.trace[slot].g_ack=(uint16_t)g_motor_timing.ack_tick;
            g_motor_test.trace[slot].pwm=(int16_t)pwm;
            g_motor_test.trace[slot].supply_mv=(uint16_t)supply;
#elif GW_IP570_MODEL_TRACE
            g_motor_test.trace[slot].apply_age_us=(uint16_t)apply_age;
#endif
#if IP570_EXPERIMENT_C
            c_accept(pwm,(uint16_t)supply,sample_tick,(uint16_t)boundary,now);
#endif
#if GW_E3_DISTURBANCE
            g_motor_test.trace[slot].disturbance_sample=sample_tick;
            g_motor_test.trace[slot].disturbance_boundary=(uint16_t)boundary;
            g_motor_test.trace[slot].disturbance_supply=(uint16_t)supply;
            g_motor_test.trace[slot].disturbance_pwm=(int16_t)pwm;
#endif
            Records_TraceDriveActuator(pwm,supply);
            Records_TraceDriveTiming(sample_tick,(uint16_t)result,(uint16_t)boundary);
            if (!g_motor_budget.commands || command_age>g_motor_budget.max_command_us) {
                g_motor_budget.max_command_us=command_age;
                g_motor_budget.command_row=row+1U;
            }
            ++g_motor_budget.commands;
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
            {
                unsigned b = (command_age < 3000U) ? 0U : (command_age < 5000U) ? 1U :
                             (command_age < 7000U) ? 2U : (command_age < 9000U) ? 3U :
                             (command_age < 10500U) ? 4U : (command_age < 11500U) ? 5U :
                             (command_age < 12500U) ? 6U : (command_age < 15000U) ? 7U :
                             (command_age < 20000U) ? 8U : 9U;
                ++g_wl_hist[b];
            }
#endif
#if !THREE_BOARD_IP570_STATE3
            g_motor_test.trace[slot].pwm=(int16_t)pwm;
            g_motor_test.trace[slot].supply_mv=(uint16_t)supply;
            g_motor_test.trace[slot].limit_flags=(uint8_t)(
                (g_motor_test.u[slot]>MR_DRIVE_VOLTAGE_Q32 || g_motor_test.u[slot]<-MR_DRIVE_VOLTAGE_Q32?1U:0U) |
                (pwm==MR_DRIVE_PWM_MAX || pwm==-MR_DRIVE_PWM_MAX?2U:0U));
#endif
#if GW_STATE3_DISPLAY_TRACE
            /* pwm / 7200 times supply in mV, rounded to tenths of a mV. */
            {
                int32_t voltage=pwm*(int32_t)supply;
                g_motor_test.trace[slot].applied_deci_mv=(voltage+(voltage<0?-360:360))/720;
            }
#else
            g_motor_test.trace[slot].applied_mv=(int32_t)(applied_q32*1000/INT64_C(4294967296));
#endif
#if THREE_BOARD_IP570_BDF2
            g_motor_test.trace[slot].bdf2_supply_mv=(uint16_t)supply;
#endif
#if MR_LOW_SPEED_COMP
            g_motor_test.trace[slot].low_speed_trim_q14=low_speed_trim_q14;
#endif
        }
#endif
        if (public_profile(g_motor_test.profile)) {
#if !THREE_BOARD_IP570_DRIVE
            if (Gateway_ConfirmApplied(three_first+row,1,now)!=0) { return fail(409U); }
#endif
            g_gateway_records.public_output_q32[slot]=g_motor_test.u[slot];
            g_gateway_records.public_completed=row+1U;
        }
        ++row; g_motor_test.completed=row;
#if THREE_BOARD_IP570_DRIVE
        if (row==MR_DRIVE_WARMUP_STEPS+1U) { Records_Progress(PROGRESS_DRIVE_ACTIVE); }
#endif
        memset(response,0,sizeof(response));
        if (GmReply(response,0)!=0) { return fail(410U); }
        if (row==MR_MAX_STEPS) {
            if (public_profile(g_motor_test.profile)) {
                if (GatewayLinks_TerminalBegin(three_first+THREE_RUN_STEPS-1U,three_manifest,1U,row,0U,now)!=0) {
                    return fail(411U);
                }
                Records_Progress(PROGRESS_REPLAY_COMPLETE);
                g_motor_test.phase=TERMINAL;
            } else {
                Gateway_StopSession();
                g_motor_test.phase=DONE;
            }
        } else { g_motor_test.phase=WAIT_NEXT; }
    } else { return fail(412U); }
    return 0;
}
static int restart(uint32_t now)
{
#if IP570_EXPERIMENT_C
    c_restart();
#endif
#if THREE_BOARD_IP570_DRIVE
    if (g_motor_test.phase!=DONE) { save_failed_timing(g_motor_test.error); }
    memset(&g_motor_timing,0,sizeof(g_motor_timing));
#endif
    ThreeBoardTest_Cancel();
    if (Records_ExportBusy()) { return -1; }
    if (ThreeBoardTest_Prepare(now)!=0) { return fail(400U); }
    retry_needed=0;
    g_motor_test.completed=g_motor_test.terminal_done=g_motor_test.error=0;
#if MR_LOW_SPEED_COMP
    memset(&low_speed,0,sizeof(low_speed));
    low_speed_trim_q14=0;
#endif
#if GW_POSITION_INTEGRAL
    integral_voltage_q32=sent_voltage_q32=0;
    integral_dwell=0U;
#endif
#if GW_DEADZONE_TRIM
    DzTrimReset(&dz_trim);
    dz_position_q16=dz_angle_q16=dz_trim_q32=0;
    sent_voltage_q32=0;
#endif
    memset((void *)g_motor_test.submitted_ms,0,sizeof(g_motor_test.submitted_ms));
    memset((void *)g_motor_test.ready_ms,0,sizeof(g_motor_test.ready_ms));
    ++generation;
    if (!generation) { return fail(425U); }
    g_motor_test.session=generation;
    g_motor_test.phase=WAIT_HELLO; g_motor_test.ready=0;
    ++g_motor_test.restarts;
    hello_seen=start_requested=committed=row=m_confirmed=ready_reported=0;
#if GW_E3_DISTURBANCE
    disturbance_state=0U;
#endif
    m_key_ready=0;
    preview_sequence=initial_sequence=0;
    g_motor_test.previews=g_motor_test.initial_preview=g_motor_test.initial_sync_ms=0;
    phase_started=last_hello=now;
    memset(response,0,sizeof(response));
    (void)GmReply(response,0);
    Records_Progress(PROGRESS_RETRY);
    return 0;
}
int MotorTest_Start(uint32_t now)
{
#if GW_E3_DISTURBANCE
    if (disturbance_state!=1U) { return -1; }
#endif
#if IP570_EXPERIMENT_C
    if (!c_can_start(now)) { return -1; }
#endif
    if (!g_motor_test.ready || (THREE_BOARD_IP570_DRIVE && !ready_reported) || start_requested || committed || Records_ExportBusy() ||
        now-last_hello>=400U || Gateway_State()!=GW_FLOW_READY ||
        GatewayLinks_StartupLost()) { return -1; }
#if THREE_BOARD_IP570_DRIVE
    {
        WireSeedStream seed;
        uint8_t shares[INIT_STATE_BYTES]={0};
        unsigned i;
        uint64_t nonce=g_motor_test.session|UINT64_C(0x8000000000000000);
        if (!preview_sequence || now-preview_at>=20U || (g_motor_test.session>>63)) { return -1; }
        if (wire_seed_stream_init_id(&seed,three_keys[0],nonce,1U)!=0) { return -1; }
        for (i=0;i<SC_STATE;++i) {
            FieldElement mask,value;
            int accepted=0; unsigned attempts;
            for (attempts=0;attempts<128U && !accepted;++attempts) {
                accepted=wire_seed_field(&seed,&mask);
                if (accepted<0) { return -1; }
            }
            if (!accepted || field_from_i64(&value,preview_state[i])!=0 ||
                field_sub(&value,&value,&mask)!=0 || field_to_bytes_be(shares+FIELD_BYTES*i,&value)!=0) { return -1; }
        }
        memset(&seed,0,sizeof(seed));
        if (GatewayLinks_SeedInitial(shares,nonce,now)!=0) { return -1; }
#if !THREE_BOARD_IP570_STATE3
        if (ThreeBoardTest_SetInitialState(preview_state)!=0) { return fail(426U); }
#endif
        initial_sequence=preview_sequence; g_motor_test.initial_preview=initial_sequence;
        memset(&g_motor_budget,0,sizeof(g_motor_budget));
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
        g_wl_misses=0U;
        memset((void *)g_wl_hist,0,sizeof(g_wl_hist));
#endif
    }
#endif
    if (ThreeBoardTest_Start(now)!=0) { return -1; }
#if IP570_EXPERIMENT_C
    c_begin(now);
#endif
    start_requested=1; start_at=now; g_motor_test.ready=0;
    return 0;
}
int MotorTest_Poll(uint32_t now)
{
    uint8_t f[64];
    uint64_t output_step;
    int64_t u;
    int status,work=0;
    if (Records_ExportBusy()) { return 0; }
#if IP570_EXPERIMENT_C
    if (c_run.mode && !c_run.active && !c_can_start(now)) {
        return restart(now)==0?1:-1;
    }
#endif
    if (MR_LONG_RUN && committed && g_motor_test.phase==FAILED) { return 0; }
    if (g_gm.error || retry_needed) {
#if THREE_BOARD_IP570_DRIVE
        save_failed_timing(g_motor_test.error);
#endif
        if (MR_LONG_RUN && committed) { return fail(414U); }
        if ((int32_t)(now-retry_at)<0) { return 0; }
        retry_at=now+50U;
#if THREE_BOARD_IP570_DRIVE
        g_motor_startup_retry=g_gm.error?"m_spi_error":"motor_test_error";
#endif
        if (GmInit()!=0) { return 0; }
        if (restart(now)!=0) { return -1; }
        return 1;
    }
    if (Gateway_State()==GW_FLOW_FAULT || GatewayLinks_StartupLost()) {
        if (committed) {
            (void)fail(414U);
            if (MR_LONG_RUN) { return 0; }
        }
#if THREE_BOARD_IP570_DRIVE
        g_motor_startup_retry=GatewayLinks_StartupLost()?"peer_link_lost":"gateway_fault";
#endif
        if (restart(now)!=0) { return -1; }
        return 1;
    }
    if (!committed) { Gateway_RenewStartupWait(now); }
#if THREE_BOARD_IP570_DRIVE
    /* These coarse G watchdogs include one tick of margin. M enforces the
     * actual deadlines on its own sample clock and reports its timestamps. */
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    if (now-phase_started>=55U) {
#else
    if (now-phase_started>=MR_COMMAND_DEADLINE_US/1000U+1U) {
#endif
        if (g_motor_test.phase==WAIT_OUTPUT || g_motor_test.phase==WAIT_PREPARATION) {
            return fail(421U);
        }
        if (g_motor_test.phase==WAIT_READ || g_motor_test.phase==WAIT_RETRY_READ ||
#if LIVE52_SHARED_RETRY
            g_motor_test.phase==WAIT_REPLAY || g_motor_test.phase==WAIT_REREAD ||
#endif
            g_motor_test.phase==WAIT_RETRY_MEAS) { return fail(427U); }
    }
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    if (g_motor_test.phase==WAIT_ACK && now-phase_started>=55U) {
#else
    if (g_motor_test.phase==WAIT_ACK && now-phase_started>=MR_ACK_DEADLINE_US/1000U+1U) {
#endif
        return fail(428U);
    }
#endif
    while ((status=GmTake(f))==1) {
        work=1;
#if LIVE52_BENCH && LIVE52_RETRY
#if LIVE52_SHARED_RETRY
        if (committed && g_motor_budget.last_retry_row!=row+1U &&
            ((g_motor_test.phase==WAIT_NEXT && MrFrameType(f)==MR_MEAS && MR_INJECT_ROW(row,128U)) ||
             (g_motor_test.phase==WAIT_READ && MrFrameType(f)==MR_READ && MR_INJECT_ROW(row,256U))) &&
            MrValidProfile(f,MrFrameType(f),g_motor_test.session,row,g_motor_test.profile)) {
            f[MrFrameBytes(MrFrameType(f))-1U]^=1U;
        }
#else
        /* Motor-disabled qualification: damage the first copy every 128 rows. */
        if (committed && g_motor_test.phase==WAIT_NEXT && MrFrameType(f)==MR_MEAS &&
            ((row+1U)%128U)==0U && MrValidProfile(f,MR_MEAS,g_motor_test.session,row,g_motor_test.profile)) {
            f[MR_DATA_OFFSET]^=1U;
        }
#endif
#endif
        if (receive(f,now)!=0) { return -1; }
    }
    if (status<0) { return 0; }
#if IP570_EXPERIMENT_C
    /* A local M stop between rounds can leave no pending result deadline. */
    if (c_reply_timed_out(now)) { return fail(430U); }
#endif
    if (g_motor_test.phase==FAILED || g_motor_test.phase==DONE) { return 0; }
    if (!committed && hello_seen && now-last_hello>=400U) {
#if THREE_BOARD_IP570_DRIVE
        g_motor_startup_retry="m_hello_timeout";
#endif
        if (restart(now)!=0) { return -1; }
        return 1;
    }
    if (!committed && m_confirmed && Gateway_State()==GW_FLOW_READY &&
        !GatewayLinks_StartupLost() && !start_requested) {
        g_motor_test.ready=1;
        if (!ready_reported && (!THREE_BOARD_IP570_DRIVE || (m_key_ready && preview_sequence))) {
            ready_reported=1; Records_Progress(PROGRESS_PREPARED);
        }
    }
    if (start_requested && g_motor_test.phase==WAIT_HELLO &&
        GatewayLinks_ReadyToRun() && m_confirmed && (int32_t)(last_hello-start_at)>=0) {
        g_motor_test.initial_sync_ms=now-start_at;
        make_reply(MR_START); MrSealFor(response,g_motor_test.session);
        if (GmReply(response,0)!=0) { return 0; }
#if THREE_BOARD_IP570_DRIVE
        g_motor_timing.start_ms=now;
        g_motor_timing.start_tick=Timebase_Microseconds();
        g_motor_timing.flags|=MOTOR_TIMING_START;
        GatewayLinks_InitialTiming(g_motor_timing.init_ticks,g_motor_timing.init_attempts,&g_motor_timing.init_stage);
#endif
        g_motor_test.phase=WAIT_FIRST; phase_started=now;
        Records_Progress(PROGRESS_REPLAY_START);
    }
    if (g_motor_test.phase==WAIT_OUTPUT) {
        status=Gateway_TakeOutput(&output_step,&u,now);
        if (status<0) { return fail(418U); }
        if (status==1) {
            int64_t command=u;
#if GW_POSITION_INTEGRAL
            {
                int16_t trim_q14=(int16_t)(integral_voltage_q32/POSITION_INTEGRAL_Q14_SCALE);
                command=u+(int64_t)trim_q14*POSITION_INTEGRAL_Q14_SCALE;
            }
#endif
#if GW_DEADZONE_TRIM
            /* Lift the plain request to just above the static-friction band.
             * The state recurrence keeps using the plain request, so the
             * existing drive correction already accounts for the difference. */
            dz_trim_q32=DzTrimUpdate(&dz_trim,dz_position_q16,dz_angle_q16,u);
            command+=dz_trim_q32;
#endif
            if (command < -MR_U_LIMIT_Q32 || command > MR_U_LIMIT_Q32) { return fail(419U); }
#if !THREE_BOARD_IP570_STATE3
            int32_t y[2];
            y[0]=g_motor_test.y[row%MR_RECORD_STEPS][0];
            y[1]=g_motor_test.y[row%MR_RECORD_STEPS][1];
            if (ThreeBoardTest_CheckMeasurementOutput(row,y,u)!=0) { return fail(419U); }
#endif
            if (output_step!=three_first+row) { return fail(419U); }
#if MR_LOW_SPEED_COMP
            low_speed_trim_q14=MrLowSpeedTrim(&low_speed,g_motor_test.y[row%MR_RECORD_STEPS][0],
                                              g_motor_test.y[row%MR_RECORD_STEPS][1],u);
#endif
#if IP570_EXPERIMENT_C
            command=c_command(command,now);
#endif
#if GW_E3_DISTURBANCE
            if (row+1U==E3_DIST_FIRST || row+1U==E3_DIST_FIRST+1U) {
                unsigned slot=row%MR_RECORD_STEPS;
                unsigned previous=(row+MR_RECORD_STEPS-1U)%MR_RECORD_STEPS;
                uint8_t result=E3DisturbanceDecision(
                    row+1U,g_motor_test.y,slot,command,
                    g_motor_test.trace[previous].disturbance_result);
                g_motor_test.trace[slot].disturbance_result=result;
                disturbance_state=2U;
                if (result==E3_DIST_INJECTED) { command-=E3_DIST_MAG_Q32; }
            }
#endif
            make_reply(MR_RESULT); MrPut64(response+MR_DATA_OFFSET,(uint64_t)command);
            MrSealFor(response,g_motor_test.session);
            if (GmReply(response,1)!=0) { return fail(420U); }
            g_motor_test.phase=WAIT_READ;
            g_motor_test.u[row%MR_RECORD_STEPS]=u;
#if GW_POSITION_INTEGRAL
            sent_voltage_q32=command;
            Records_TraceDriveTrim((int16_t)(integral_voltage_q32/POSITION_INTEGRAL_Q14_SCALE));
#elif GW_DEADZONE_TRIM
            sent_voltage_q32=command;
            g_motor_test.trace[row%MR_RECORD_STEPS].dz_trim_mv=dz_trim.last_mv;
            Records_TraceDriveTrim((int16_t)(dz_trim_q32>>18));
#elif MR_LOW_SPEED_COMP
            Records_TraceDriveTrim(low_speed_trim_q14);
#endif
            g_motor_test.published_ms[row%MR_RECORD_STEPS]=g_gateway_ms;
#if IP570_SCHEDULE_TELEMETRY
            g_motor_test.trace[row%MR_RECORD_STEPS].g_publish=Timebase_Microseconds();
#endif
#if THREE_BOARD_IP570_DRIVE && !THREE_BOARD_IP570_STATE3
            {
                int32_t velocity[2];
                ThreeBoardTest_EstimatedVelocity(y,velocity);
                g_motor_test.trace[row%24U].velocity[0]=velocity[0];
                g_motor_test.trace[row%24U].velocity[1]=velocity[1];
            }
#endif
#if THREE_BOARD_IP570_DRIVE
            Records_TraceOutput(u,g_gateway_business_records.result_ms);
            Records_TraceDriveResultReady(g_motor_test.published_ms[row%MR_RECORD_STEPS]-
                                          g_motor_test.submitted_ms[row%MR_RECORD_STEPS]);
#endif
            work=1;
        }
    }
    if (row<MR_MAX_STEPS &&
        (g_motor_test.phase==WAIT_NEXT || g_motor_test.phase==WAIT_PREPARATION) &&
        (g_motor_test.profile==MR_SENSOR_PROFILE || Gateway_State()==GW_FLOW_READY) &&
        g_motor_test.ready_ms[(row-1U)%MR_RECORD_STEPS]==0) {
        g_motor_test.ready_ms[(row-1U)%MR_RECORD_STEPS]=now;
#if THREE_BOARD_IP570_DRIVE
        g_motor_timing.ready_ms=now;
        g_motor_timing.ready_tick=Timebase_Microseconds();
        g_motor_timing.flags|=MOTOR_TIMING_READY;
        if (now-g_motor_timing.ack_ms<64U) {
            unsigned elapsed=(uint16_t)(g_motor_timing.ready_tick-g_motor_timing.ack_tick);
            if (elapsed>g_motor_budget.max_prepare_us) {
                g_motor_budget.max_prepare_us=elapsed;
                g_motor_budget.prepare_row=row;
            }
        } else { ++g_motor_budget.missing; }
#if IP570_SCHEDULE_TELEMETRY
        g_motor_test.trace[(row-1U)%MR_RECORD_STEPS].g_ready=(uint16_t)g_motor_timing.ready_tick;
        g_motor_test.trace[(row-1U)%MR_RECORD_STEPS].stock=(uint16_t)g_gateway_business_records.min_stock;
#endif
#endif
    }
#if !THREE_BOARD_IP570_DRIVE
    if ((g_motor_test.phase==WAIT_OUTPUT || g_motor_test.phase==WAIT_READ ||
         g_motor_test.phase==WAIT_ACK) && now-phase_started>=12U) { return fail(421U); }
#endif
#if IP570_SCHEDULE_REPLAY || (defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13)
    if (g_motor_test.phase==WAIT_PREPARATION && Gateway_State()==GW_FLOW_READY) {
        if (Gateway_SubmitMeasurement(three_first+row,held_measurement,phase_started,now)!=0) {
            return fail(406U);
        }
        g_motor_test.phase=WAIT_OUTPUT;
        work=1;
    }
#endif
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
    if (g_motor_test.phase==WAIT_NEXT && now-phase_started>=80U) { return fail(422U); }
#else
    if (g_motor_test.phase==WAIT_NEXT && now-phase_started>=40U) { return fail(422U); }
#endif
    if (g_motor_test.phase==WAIT_FIRST && now-phase_started>=2000U) {
        return restart(now);
    }
    if (g_motor_test.phase==TERMINAL) {
        status=GatewayLinks_TerminalPoll(now);
        if (status<0) { return fail(424U); }
        if (status==1) {
            g_motor_test.terminal_done=1;
            g_motor_test.phase=DONE;
            g_gateway_records.status=GW_PASS;
            Records_TestCounters(0U,ThreeBoardTest_RandomBytes());
            Records_Progress(PROGRESS_PASS); Records_Freeze();
        }
    }
    return work;
}
#endif
