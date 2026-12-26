/* Last modified: 2026-11-08 13:15:11 UTC+8. */
#ifndef GATEWAY_MOTOR_TEST_H
#define GATEWAY_MOTOR_TEST_H
#include <stdint.h>
#ifndef GW_STATE3_FULL_TRACE
#define GW_STATE3_FULL_TRACE 0
#endif
#ifndef IP570_SCHEDULE_TELEMETRY
#define IP570_SCHEDULE_TELEMETRY 0
#endif
#if IP570_SCHEDULE_TELEMETRY && !(THREE_BOARD_IP570_STATE3 && GW_STATE3_FULL_TRACE)
#error Full three-state trace is required for scheduling telemetry
#endif
#ifndef GW_E3_DISTURBANCE
#define GW_E3_DISTURBANCE 0
#endif
#define GW_STATE3_DISPLAY_TRACE (THREE_BOARD_IP570_STATE3 && GW_STATE3_FULL_TRACE && \
    !THREE_BOARD_IP570_BDF2 && !MR_LOW_SPEED_COMP && !GW_DEADZONE_TRIM)
#ifndef GW_IP570_MODEL_TRACE
#define GW_IP570_MODEL_TRACE 0
#endif
#if GW_IP570_MODEL_TRACE && (!GW_STATE3_DISPLAY_TRACE || !THREE_BOARD_IP570_DRIVE || IP570_SCHEDULE_TELEMETRY)
#error IP570 model trace requires the live four-column display trace
#endif
typedef struct {
#if THREE_BOARD_IP570_STATE3
#if GW_STATE3_DISPLAY_TRACE
    int32_t applied_deci_mv;
#if IP570_SCHEDULE_TELEMETRY
    uint16_t g_measurement, g_publish, g_ack, g_ready, stock;
    uint16_t m_sample, m_command, m_boundary, supply_mv;
    int16_t pwm;
#elif GW_IP570_MODEL_TRACE
    uint16_t apply_age_us;
#endif
#else
    int32_t applied_mv;
#endif
#if THREE_BOARD_IP570_BDF2
    uint16_t bdf2_supply_mv;
#endif
#if MR_LOW_SPEED_COMP
    int16_t low_speed_trim_q14;
#endif
#if GW_DEADZONE_TRIM
    int16_t dz_trim_mv;
#endif
#else
    int32_t velocity[2], difference[2], applied_mv;
    int16_t pwm;
    uint16_t supply_mv;
    uint8_t limit_flags;
#endif
#if GW_E3_DISTURBANCE
    uint16_t disturbance_sample, disturbance_boundary, disturbance_supply;
    int16_t disturbance_pwm;
    uint8_t disturbance_result;
#endif
} MotorTrace;
typedef struct {
    uint32_t phase,error,profile,completed,terminal_done;
    uint32_t ready,restarts,last_error;
    uint64_t session;
    uint32_t submitted_ms[24],published_ms[24],ready_ms[24];
#if !THREE_BOARD_IP570_STATE3 || GW_STATE3_FULL_TRACE
    int32_t y[24][2];
#endif
    int64_t u[24];
    uint32_t m_fault;
    uint32_t previews,initial_preview;
    int32_t preview_state[4];
    int32_t preview_angle;
    int32_t preview_position;
    uint32_t initial_sync_ms;
    MotorTrace trace[24];
    uint32_t m_state,m_adc_detail;
} MotorTestDiagnostics;
extern volatile MotorTestDiagnostics g_motor_test;
#if THREE_BOARD_IP570_DRIVE
enum MotorTimingFlags { MOTOR_TIMING_PREVIEW=1U, MOTOR_TIMING_START=2U,
                        MOTOR_TIMING_ACK=4U, MOTOR_TIMING_READY=8U };
typedef struct {
    uint32_t session_hi, session_lo, seq, ack_row, flags;
    uint32_t preview_ms, start_ms, ack_ms, ready_ms;
    uint16_t preview_tick, start_tick, ack_tick, ready_tick;
    uint32_t fault, m_fault, spi_error, flow;
    uint32_t init_stage;
    uint16_t init_ticks[5], init_attempts[4];
} MotorTiming;
extern MotorTiming g_motor_timing, g_motor_first_failure;
typedef struct {
    uint32_t commands, gaps, max_command_us, max_prepare_us, min_gap_us;
    uint32_t command_row, prepare_row, gap_row, missing;
    uint32_t rejected_row, rejected_fields, rejected_type;
    uint32_t retry_count, last_retry_row;
} MotorBudget;
extern MotorBudget g_motor_budget;
extern const char *g_motor_startup_retry;
#endif
int MotorTest_Init(uint32_t now);
int MotorTest_Start(uint32_t now);
int MotorTest_Poll(uint32_t now);
int MotorTest_KeyReady(void);
#if GW_E3_DISTURBANCE
#include "e3_disturbance.h"
unsigned MotorTest_DisturbanceState(void);
void MotorTest_DisturbanceArm(void);
#endif
#if IP570_EXPERIMENT_C
#define MOTOR_C_FRAME_BYTES 36U
typedef struct {
    uint64_t session;
    unsigned mode, ready, active, rows, end, fault, safe_to_format;
#if IP570_EXPERIMENT_RESTART
    unsigned pulse_at, approach_at;
    int approach_sign;
#endif
} MotorCStatus;
void MotorTest_CCommand(unsigned command,uint32_t now);
void MotorTest_CStatus(MotorCStatus *status,uint32_t now);
int MotorTest_CTrace(unsigned seq,uint8_t out[MOTOR_C_FRAME_BYTES]);
#endif
#endif
