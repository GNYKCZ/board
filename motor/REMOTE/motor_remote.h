/* Last modified: 2026-11-08 21:08:33 UTC+8. */
#ifndef MOTOR_REMOTE_H
#define MOTOR_REMOTE_H
#include <stdint.h>
#include "../../Common/ip570_schedule.h"

#define MR_FRAME_BYTES 64U
#ifndef IP570_B_OPENLOOP
#define IP570_B_OPENLOOP 0
#endif
#ifndef IP570_EXPERIMENT_D
#define IP570_EXPERIMENT_D 0
#endif
#define IP570_LOCAL_EXPERIMENT (IP570_B_OPENLOOP || IP570_EXPERIMENT_D)
#ifndef MR_INPUT_PUBLIC
#define MR_INPUT_PUBLIC 1
#endif
#ifndef MR_LONG_RUN
#define MR_LONG_RUN 0
#endif
#ifndef THREE_BOARD_IP570
#define THREE_BOARD_IP570 0
#endif
#ifndef THREE_BOARD_IP570_SHADOW
#define THREE_BOARD_IP570_SHADOW 0
#endif
#ifndef THREE_BOARD_IP570_DRIVE
#define THREE_BOARD_IP570_DRIVE 0
#endif
#ifndef MR_LOW_SPEED_COMP
#define MR_LOW_SPEED_COMP 0
#endif
#ifndef MR_STATIONARY_TAKEOVER
#define MR_STATIONARY_TAKEOVER 0
#endif
#if MR_STATIONARY_TAKEOVER && (!THREE_BOARD_IP570_DRIVE || THREE_BOARD_IP570_BDF2 || MR_INPUT_PUBLIC)
#error Stationary takeover requires the live observer controller
#endif
#if MR_LOW_SPEED_COMP && !THREE_BOARD_IP570_DRIVE
#error Low-speed compensation requires live drive mode
#endif
#define MR_DRIVE_WARMUP_STEPS 0U
#if MR_STATIONARY_TAKEOVER
#define MR_DRIVE_CAPTURE_ANGLE_Q16 17157 /* 15 degrees at takeover. */
#else
#define MR_DRIVE_CAPTURE_ANGLE_Q16 13726 /* 12 degrees at takeover. */
#endif
#define MR_DRIVE_ANGLE_LIMIT_Q16 22876 /* 20 degrees. */
#if MR_STATIONARY_TAKEOVER
/* Legacy switch name: bounded-motion capture, not a zero-velocity gate.
 * Q16 units: m, rad, m/s and rad/s respectively. No wire fields added. */
#define MR_TAKEOVER_POSITION_SPAN_Q16 131 /* 2 mm over the preview window. */
#define MR_TAKEOVER_ANGLE_SPAN_Q16 1144 /* 1 degree over the preview window. */
#define MR_TAKEOVER_ANGLE_Q16 4575 /* +/-4 degrees at handover. */
#define MR_TAKEOVER_SPEED_Q16 1966 /* +/-30 mm/s estimated cart speed. */
#define MR_TAKEOVER_ANGULAR_SPEED_Q16 22876 /* +/-20 degrees/s estimated rate. */
#define MR_TAKEOVER_POSITION_ERROR_Q16 66 /* 1 mm first-sample innovation. */
#define MR_TAKEOVER_ANGLE_ERROR_Q16 400 /* 0.35 degree innovation. */
#endif
#if THREE_BOARD_IP570_DRIVE && (!THREE_BOARD_IP570_SHADOW || MR_INPUT_PUBLIC)
#error Drive requires IP570 live-input mode
#endif
#if THREE_BOARD_IP570_SHADOW && (!THREE_BOARD_IP570 || !MR_LONG_RUN || MR_INPUT_PUBLIC)
#error IP570 shadow requires real input and the long-run controller
#endif
#if THREE_BOARD_IP570 && !MR_LONG_RUN
#error IP570 requires the public long-run profile
#endif
#define MR_PUBLIC_PROFILE 0x43544d53UL
#define MR_LONG_PROFILE 0x4c32304dUL
#define MR_IP570_PROFILE 0x49503230UL
#define MR_IP570_SHADOW_PROFILE 0x49505330UL
#define MR_IP570_DRIVE_PROFILE 0x49504439UL
#define MR_IP570_LOW_SPEED_PROFILE 0x4950443AUL
#define MR_IP570_BDF2_PROFILE 0x4950443CUL
#define MR_IP570_VENDOR_MATCH_PROFILE 0x4950443DUL
#define MR_IP570_REQUEST_ONLY_PROFILE 0x4950443EUL
#define MR_IP570_OBSERVER_24_PROFILE 0x4950443FUL
#define MR_IP570_M_NETDRIVE_PROFILE 0x49504452UL
#define MR_SENSOR_PROFILE 0x53454e53UL
#if IP570_SCHEDULE_REPLAY && (THREE_BOARD_IP570_VENDOR_MATCH || MR_STATIONARY_TAKEOVER || MR_LOW_SPEED_COMP)
#error The scheduling fixture requires the base three-state applied-voltage controller
#endif
#if MR_LONG_RUN
#if !MR_INPUT_PUBLIC && !THREE_BOARD_IP570_SHADOW
#error The 4096-step profile uses public input and virtual application only
#endif
#if THREE_BOARD_IP570_DRIVE
#if THREE_BOARD_IP570_BDF2
#if MR_LOW_SPEED_COMP
#error BDF2 baseline excludes the M low-speed supplement
#endif
#define MR_PROFILE MR_IP570_BDF2_PROFILE
#elif THREE_BOARD_IP570_VENDOR_MATCH
#if MR_LOW_SPEED_COMP
#error Vendor voltage matching excludes the M low-speed supplement
#endif
#if THREE_BOARD_IP570_VENDOR_MATCH >= 6 && THREE_BOARD_IP570_VENDOR_MATCH <= 8
#define MR_PROFILE MR_IP570_M_NETDRIVE_PROFILE
#elif THREE_BOARD_IP570_VENDOR_MATCH == 4
#define MR_PROFILE MR_IP570_OBSERVER_24_PROFILE
#elif THREE_BOARD_IP570_VENDOR_MATCH >= 3
#define MR_PROFILE MR_IP570_REQUEST_ONLY_PROFILE
#else
#define MR_PROFILE MR_IP570_VENDOR_MATCH_PROFILE
#endif
#elif MR_LOW_SPEED_COMP
#define MR_PROFILE MR_IP570_LOW_SPEED_PROFILE
#else
#define MR_PROFILE MR_IP570_DRIVE_PROFILE
#endif
#elif THREE_BOARD_IP570_SHADOW
#define MR_PROFILE MR_IP570_SHADOW_PROFILE
#elif THREE_BOARD_IP570
#define MR_PROFILE MR_IP570_PROFILE
#else
#define MR_PROFILE MR_LONG_PROFILE
#endif
#define MR_MAX_STEPS 4096U
#elif MR_INPUT_PUBLIC
#define MR_PROFILE MR_PUBLIC_PROFILE
#define MR_MAX_STEPS 24U
#else
#define MR_PROFILE MR_SENSOR_PROFILE
#define MR_MAX_STEPS 24U
#endif
#ifndef LIVE52_BENCH
#define LIVE52_BENCH 0
#endif
#ifndef LIVE52_RETRY
#define LIVE52_RETRY 0
#endif
#if LIVE52_SHARED_RETRY
#if !LIVE52_GUARD
#error Shared retry requires Guard
#endif
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
#define MR_REPLAY_BEFORE_US 48000U
#else
#define MR_REPLAY_BEFORE_US 7500U
#endif
#if LIVE52_BENCH
/* One fault per 128 rows, cycling through the four eligible directions. */
#define MR_INJECT_ROW(i,offset) (((i)+1U)%512U==(offset))
#endif
#endif
#if LIVE52_GUARD && !LIVE52_COMPACT
#error Guard requires compact RT07 frames
#endif
#if LIVE52_COMPACT
#if !LIVE52_RECEIPT || MR_MAX_STEPS != 4096U
#error Short frames require the 4096-step RT07 receipt build
#endif
#if LIVE52_MG1125
#if !LIVE52_SHARED_RETRY
#error MG1125 requires shared retry
#endif
#define MR_DATA_OFFSET 3U
#define MR_MODE_BYTE (LIVE52_BENCH ? 0xf2U : 0xf1U)
#define MR_SHORT_TYPE 2U
/* Long startup frames retain the MG v2 header. Type 2 only exists there. */
#define MrFrameType(p) ((p)[2]==2U && (p)[0]=='M' && (p)[1]=='G' ? (p)[3] : (p)[2])
uint32_t MrBoundCrc(const uint8_t *data, uint32_t length, uint64_t session);
void MrSealFor(uint8_t *frame, uint64_t session);
void MrPut16(uint8_t *p, uint16_t v);
uint16_t MrGet16(const uint8_t *p);
#else
#define MR_DATA_OFFSET 12U
#if LIVE52_SHARED_RETRY
#define MR_MODE_BYTE (LIVE52_BENCH ? 0xe2U : 0xe1U)
#elif LIVE52_GUARD
#define MR_MODE_BYTE (LIVE52_BENCH ? 0xd2U : 0xd1U)
#else
#define MR_MODE_BYTE (LIVE52_BENCH ? 0xc2U : 0xc1U)
#endif
void MrSeal(uint8_t *frame);
#endif
unsigned MrFrameBytes(uint8_t type);
#else
#define MR_DATA_OFFSET 32U
#define MrSeal(frame) MrPut32((frame)+60,MrCrc((frame),60))
#endif
#if !LIVE52_MG1125
#define MR_SHORT_TYPE 3U
#define MrFrameType(p) ((p)[3])
#define MrSealFor(frame,session) MrSeal(frame)
#endif
#if LIVE52_RECEIPT && (!LIVE52_RETRY || LIVE52_FAST_LINKS != 7)
#error Receipt variant requires RT07 retry
#endif
#if LIVE52_RETRY && (!THREE_BOARD_IP570_DRIVE || !MR_LONG_RUN || IP570_SCHEDULE_REPLAY || IP570_LOCAL_EXPERIMENT || MR_INPUT_PUBLIC)
#error Measurement retry requires the Live52 scheduling path
#endif
#if LIVE52_BENCH
#if !THREE_BOARD_IP570_DRIVE || !MR_LONG_RUN || IP570_SCHEDULE_REPLAY || IP570_LOCAL_EXPERIMENT || MR_INPUT_PUBLIC
#error Bench requires the Live52 four-board scheduling path
#endif
/* Reject a mismatched live motor or gateway during the initial handshake. */
#if LIVE52_MG1125
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
#ifndef FC_WIRELESS_APPLY_MS
#define FC_WIRELESS_APPLY_MS 13
#endif
#if FC_WIRELESS_APPLY_MS == 10
#define MR_WIRE_PROFILE 0x52585730UL
#elif FC_WIRELESS_APPLY_MS == 11
#define MR_WIRE_PROFILE 0x52585731UL
#elif FC_WIRELESS_APPLY_MS == 12
#define MR_WIRE_PROFILE 0x52585732UL
#elif FC_WIRELESS_APPLY_MS == 13
#define MR_WIRE_PROFILE 0x52585736UL
#else
#error Unsupported FC_WIRELESS_APPLY_MS (expected 10, 11, 12, or 13)
#endif
#else
#define MR_WIRE_PROFILE 0x52584236UL
#endif
#elif LIVE52_SHARED_RETRY
#define MR_WIRE_PROFILE 0x52584235UL
#elif LIVE52_GUARD
#define MR_WIRE_PROFILE 0x52584234UL
#elif LIVE52_COMPACT
#define MR_WIRE_PROFILE 0x52584233UL
#elif LIVE52_RECEIPT
#define MR_WIRE_PROFILE 0x52584232UL
#else
#define MR_WIRE_PROFILE (0x52544230UL + LIVE52_RETRY)
#endif
#elif LIVE52_MG1125
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
#ifndef FC_WIRELESS_APPLY_MS
#define FC_WIRELESS_APPLY_MS 13
#endif
#if FC_WIRELESS_APPLY_MS == 11
#define MR_WIRE_PROFILE 0x5258574AUL
#elif FC_WIRELESS_APPLY_MS == 12
#define MR_WIRE_PROFILE 0x5258574BUL
#elif FC_WIRELESS_APPLY_MS == 13
#define MR_WIRE_PROFILE 0x5258574CUL
#else
#error Unsupported live FC_WIRELESS_APPLY_MS (expected 11, 12, or 13)
#endif
#else
#define MR_WIRE_PROFILE 0x52584D36UL
#endif
#elif LIVE52_SHARED_RETRY
#define MR_WIRE_PROFILE 0x52584D35UL
#elif LIVE52_GUARD
#define MR_WIRE_PROFILE 0x52584D34UL
#elif LIVE52_COMPACT
#define MR_WIRE_PROFILE 0x52584D33UL
#elif LIVE52_RECEIPT
#define MR_WIRE_PROFILE 0x52584D32UL
#elif LIVE52_RETRY
#define MR_WIRE_PROFILE 0x52544D31UL
#elif IP570_SCHEDULE_REPLAY
#define MR_WIRE_PROFILE (MR_PROFILE ^ (0x80000000UL | (IP570_SCHEDULE_B << 24)))
#include "ip570_schedule_fixture.h"
#else
#define MR_WIRE_PROFILE MR_PROFILE
#endif
#define MR_PERIOD_US 20000U
#define MR_DEADLINE_US 9000U
#if THREE_BOARD_IP570_DRIVE
#include "prearm_observer_ip570.h"
#if THREE_BOARD_IP570_BDF2
#include "bdf2_ip570.h"
#endif
#if defined(FC_WIRELESS_20_13) && FC_WIRELESS_20_13
#if FC_WIRELESS_APPLY_MS == 10
#define MR_COMMAND_DEADLINE_US 9000U
#define MR_APPLY_US 10000U
#define MR_ACK_DEADLINE_US 12000U
#elif FC_WIRELESS_APPLY_MS == 11
#define MR_COMMAND_DEADLINE_US 10850U
#define MR_APPLY_US 11000U
#define MR_ACK_DEADLINE_US 13000U
#elif FC_WIRELESS_APPLY_MS == 12
#define MR_COMMAND_DEADLINE_US 11500U
#define MR_APPLY_US 12000U
#define MR_ACK_DEADLINE_US 14000U
#else
#define MR_COMMAND_DEADLINE_US 12500U
#define MR_APPLY_US 13000U
#define MR_ACK_DEADLINE_US 15000U
#endif
#define MR_BOUNDARY_LATEST_US (MR_APPLY_US + 150U)
#define MR_WIRELESS_DRAIN_US 54000U
#define MR_WIRELESS_MAX_CONSEC_MISS 6U
#else
#define MR_COMMAND_DEADLINE_US 9000U
#define MR_APPLY_US IP570_APPLY_DELAY_US
#define MR_BOUNDARY_LATEST_US (MR_APPLY_US + 150U)
#define MR_ACK_DEADLINE_US 12000U
#endif
#else
#define MR_ACK_DEADLINE_US MR_DEADLINE_US
#endif
#define MR_RECORD_STEPS 24U
#define MR_ANGLE_ZERO 3127 /* 3100 read -2.4 deg in closed-loop tails; 3127 is physical upright. */
#define MR_POSITION_ZERO 10000
/* Nominal vendor calibration. Sensor-only commissioning must verify these. */
#define MR_POSITION_Q16_NUMERATOR INT64_C(7126872)
#define MR_ANGLE_Q16_NUMERATOR INT64_C(100541688)
#if THREE_BOARD_IP570_DRIVE
/* Separate arithmetic sanity bound from the physical actuator limits. */
#define MR_U_LIMIT_Q32 (INT64_C(128) << 32)
#if THREE_BOARD_IP570_VENDOR_MATCH >= 3
#define MR_DRIVE_VOLTAGE_Q32 INT64_C(51539607552) /* 12 V */
#else
#define MR_DRIVE_VOLTAGE_Q32 INT64_C(49392123904) /* 11.5 V */
#endif
#define MR_DRIVE_PWM_MAX 6900
/* Caller validates supply (7 to 14 V) and the command frame first. */
int32_t MrDrivePwm(int64_t request, uint32_t supply_mv);
#if THREE_BOARD_IP570_VENDOR_MATCH >= 6 && THREE_BOARD_IP570_VENDOR_MATCH <= 8
#define MR_MOTION_FF_LIMIT_MV 0
#define MR_MOTION_FF_LIMIT_Q32 ((INT64_C(4294967296) * MR_MOTION_FF_LIMIT_MV) / 1000)
#define MR_MOTION_FF_ON_MV 600U
#define MR_MOTION_FF_OFF_MV 500U
#define MR_MOTION_FF_ON_COUNTS 3U
#define MR_MOTION_FF_OFF_COUNTS 1U
#define MR_MOTION_FF_CONFIRM 2U
#define MR_MOTION_FF_ZERO_SAMPLES 2U
#define MR_MOTION_FF_RISE_MV 150U
#ifndef MR_MOTION_FF_SPEED_WINDOW
#define MR_MOTION_FF_SPEED_WINDOW 3
#endif
#if MR_MOTION_FF_SPEED_WINDOW < 1 || MR_MOTION_FF_SPEED_WINDOW > 3
#error MR_MOTION_FF_SPEED_WINDOW must be 1, 2 or 3 samples
#endif
typedef struct {
    int32_t positions[4];
    uint64_t last_step;
    int32_t previous_mv;
    int8_t direction, candidate;
    uint8_t samples, confirmed, zero_samples;
} MrMotionFfState;
void MrMotionFfReset(MrMotionFfState *state);
/* Once per valid result, using raw encoder counts in the position coordinate. */
int32_t MrMotionFeedforwardUpdate(MrMotionFfState *state, int32_t position_counts,
                                  uint64_t step, int64_t request_q32, uint32_t supply_mv);
#endif
#if MR_LOW_SPEED_COMP
#define MR_TRIM_Q32_SCALE INT64_C(262144)
#define MR_LOW_SPEED_TRIM_MAX_Q14 22118 /* 1.35 V */
typedef struct {
    int32_t positions[4], attempt_position;
    unsigned samples, next, dwell, active, cooldown, attempts;
    int direction;
    int32_t ramp_q14;
} MrLowSpeedState;
/* Once per accepted result, with the measurement used by that result. */
int16_t MrLowSpeedTrim(MrLowSpeedState *state, int32_t position, int32_t angle, int64_t request);
#endif
#elif THREE_BOARD_IP570
#define MR_U_LIMIT_Q32 INT64_C(25769803776) /* 6 V for no-drive profiles. */
#else
#define MR_U_LIMIT_Q32 INT64_C(42949672960) /* 10 N public CTMS diagnostic; sensor mode returns zero. */
#endif

enum MrType { MR_HELLO=1, MR_START=2, MR_MEAS=3, MR_READ=4,
              MR_RESULT=5, MR_VIRTUAL_APPLIED=6, MR_PREPARED=7, MR_APPLIED=8, MR_ARMED=9, MR_PREVIEW=10, MR_RESEND_MEAS=11, MR_CONFIRM=12,
              MR_RESEND_READ=13, MR_REPLAY=14 };
#if IP570_B_OPENLOOP
#define MR_B_X_Q16 1310
#define MR_B_GUARD_X_Q16 2621
#define MR_B_GUARD_ANGLE_Q16 8006
#endif
enum MrState { MR_WAIT_START, MR_IDLE, MR_ADC, MR_SEND_Y,
               MR_WAIT_RESULT, MR_READ_RESULT, MR_WAIT_BOUNDARY,
               MR_SEND_ACK, MR_DONE, MR_FAULT, MR_WAIT_APPLY };
enum MrFault { MR_OK, MR_CLOCK_ERROR, MR_ADC_ERROR, MR_DEADLINE,
               MR_SPI_ERROR, MR_FRAME_ERROR, MR_SEQUENCE_ERROR,
               MR_RANGE_ERROR, MR_LOCAL_STOP, MR_OVERRUN, MR_CAPTURE_ERROR,
               MR_TRAVEL_ERROR, MR_COMMAND_TIMEOUT, MR_APPLY_TIMEOUT };
typedef struct {
    uint32_t step;
    uint16_t sample_tick, adc_done, y_sent, ready_tick, result_done, boundary_tick;
    uint16_t encoder, adc;
    int32_t y_position, y_angle;
    int32_t applied_pwm;
    int64_t requested_u_q32;
    uint32_t fault;
    uint32_t supply_mv;
} MrRecord;
typedef struct {
    uint32_t state, fault, ticks, count, ready_edges, frame_errors;
    uint64_t session;
    MrRecord records[MR_RECORD_STEPS];
#if MR_LONG_RUN
    uint32_t profile, run_steps, max_ack_us, max_boundary_us;
    uint32_t min_interval_us, max_interval_us, overwritten_rows, active_step;
#endif
} MrDiagnostics;
extern volatile MrDiagnostics g_mr;

uint32_t MrCrc(const uint8_t *data, uint32_t length);
void MrFrame(uint8_t *frame, uint8_t type, uint64_t session, uint64_t step);
int MrValid(const uint8_t *frame, uint8_t type, uint64_t session, uint64_t step);
int MrValidProfile(const uint8_t *frame, uint8_t type, uint64_t session, uint64_t step, uint32_t profile);
void MrFrameProfile(uint8_t *frame, uint8_t type, uint64_t session, uint64_t step, uint32_t profile);
void MrPut32(uint8_t *p, uint32_t v);
void MrPut64(uint8_t *p, uint64_t v);
uint32_t MrGet32(const uint8_t *p);
uint64_t MrGet64(const uint8_t *p);
int MrInit(void);
void MrPoll(void);
#endif
