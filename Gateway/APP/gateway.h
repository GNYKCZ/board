/* Last modified: 2026-11-07 22:01:13 UTC+8. */
#ifndef GATEWAY_APP_H
#define GATEWAY_APP_H
#include "session.h"
#include "gateway_link.h"
#include "gateway_config.h"
enum GatewayFlow { GW_FLOW_OFF, GW_FLOW_BIND, GW_FLOW_PRELOAD, GW_FLOW_READY,
                   GW_FLOW_ROUND, GW_FLOW_APPLY, GW_FLOW_MAINTENANCE,
                   GW_FLOW_DONE, GW_FLOW_STOPPED, GW_FLOW_FAULT };
enum GatewayBusinessError { GW_BUS_OK, GW_BUS_CONFIG, GW_BUS_LINK, GW_BUS_TIMEOUT,
                           GW_BUS_SEQUENCE, GW_BUS_CREDIT, GW_BUS_MATERIAL,
                           GW_BUS_RESULT, GW_BUS_REJECTED };
enum GatewayCommandKind { GW_COMMAND_START, GW_COMMAND_SAMPLE, GW_COMMAND_TAKE_OUTPUT,
                          GW_COMMAND_APPLIED, GW_COMMAND_STOP };
enum GatewayCommandState { GW_COMMAND_EMPTY, GW_COMMAND_PENDING, GW_COMMAND_DONE };
/* Trusted main-loop inbox, not a wire format. Its producer owns config/driver
 * storage until DONE. Hardware handlers first deliver facts to their adapter.
 * One outstanding command; publish PENDING last and read result after DONE. */
typedef struct {
    enum GatewayCommandState state;
    enum GatewayCommandKind kind;
    const GatewaySessionConfig *config;
    const GatewayLinkDriver *driver;
    uint64_t step;
    int32_t y_q16[2];
    uint32_t sample_ms;
    int accepted, result;
    int64_t output_q32;
} GatewayCommand;
extern volatile GatewayCommand g_gateway_command;
#if GW_LIVE_REFILL_TRACE
typedef struct {
    uint32_t count, min_us, max_us, sum_us, invalid;
    uint32_t empty_before_next, min_stock_before_next;
} GatewayRefillTiming;
extern GatewayRefillTiming g_gateway_refill_timing;
#endif
void Gateway_Init(void);
/* Returns 1 while work can be advanced without waiting for another IRQ. */
int Gateway_Poll(void);
/* Trusted session owner supplies distinct session identity, fresh seed material,
 * an auxiliary RNG and a driver whose stop function quiesces both links. */
int Gateway_LoadSession(const GatewaySessionConfig *config, const GatewayLinkDriver *driver, uint32_t now);
void Gateway_StopSession(void);
void Gateway_RenewStartupWait(uint32_t now);
int Gateway_SubmitMeasurement(uint64_t step, const int32_t y_q16[2], uint32_t sample_ms, uint32_t now);
int Gateway_TakeOutput(uint64_t *step, int64_t *output_q32, uint32_t now);
int Gateway_ConfirmApplied(uint64_t step, int accepted, uint32_t now);
int Gateway_PrepareDriveMasks(uint64_t step, uint64_t epoch, uint32_t now);
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
#include "r3_v45_types.h"
extern R3GatewayState g_r3_gateway;
extern uint16_t g_r3_fault_step;
extern int8_t g_r3_last_error;
extern uint32_t g_r3_diag_code;
#if LIVE52_BENCH
extern uint8_t g_r3_tamper_mode;
extern uint16_t g_r3_tamper_step;
#endif
int Gateway_ConfirmAppliedQ32(uint64_t step, int64_t applied_q32, uint32_t now);
int Gateway_R3SeedInitial(const int32_t preview_state[4], uint32_t now);
int Gateway_R3ReadyToRun(void);
void Gateway_R3CommitStartup(void);
int Gateway_R3TerminalBegin(uint32_t now);
int Gateway_R3TerminalPoll(uint32_t now);
unsigned Gateway_R3BootStage(void);
void Gateway_R3InitialTiming(uint16_t ticks[5], uint16_t attempts[4], uint32_t *stage);
#endif
#if LIVE52_RECEIPT
int Gateway_ConfirmVoltage(uint64_t step, uint64_t epoch, int32_t applied_q16, uint32_t now);
#else
int Gateway_ConfirmDriveApplied(uint64_t step, uint64_t epoch, int32_t delta_q16, int32_t r_delta_q16, uint32_t now);
#endif
enum GatewayFlow Gateway_State(void);
#endif
