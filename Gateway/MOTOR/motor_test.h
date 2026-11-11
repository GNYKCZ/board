/* Last modified: 2026-11-08 13:15:11 UTC+8. */
#ifndef GATEWAY_MOTOR_TEST_H
#define GATEWAY_MOTOR_TEST_H
#include <stdint.h>
#ifndef GW_STATE3_FULL_TRACE
#define GW_STATE3_FULL_TRACE 0
#endif
#define GW_STATE3_DISPLAY_TRACE (THREE_BOARD_IP570_STATE3 && GW_STATE3_FULL_TRACE && \
    !THREE_BOARD_IP570_BDF2 && !MR_LOW_SPEED_COMP && !GW_DEADZONE_TRIM)
typedef struct {
#if THREE_BOARD_IP570_STATE3
#if GW_STATE3_DISPLAY_TRACE
    int32_t applied_deci_mv;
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
extern const char *g_motor_startup_retry;
#endif
int MotorTest_Init(uint32_t now);
int MotorTest_Start(uint32_t now);
int MotorTest_Poll(uint32_t now);
int MotorTest_KeyReady(void);
#endif
