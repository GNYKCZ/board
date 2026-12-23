/* Last modified: 2026-11-07 22:01:13 UTC+8. */
#ifndef GATEWAY_RECORDS_H
#define GATEWAY_RECORDS_H
#include <stdint.h>
#include "../../Common/three_run_config.h"
#include "../../Common/runtime_clock.h"
enum GatewayStatus { GW_BOOT, GW_READY, GW_TESTING, GW_PASS, GW_FAIL, GW_RUNNING };
typedef struct {
    uint64_t step, published_step;
    uint32_t phase, first_error, fault_ms, received_mask;
    uint32_t generated, fragments_sent, credit_queries, applied, min_stock;
    uint32_t sample_ms, result_ms, prepared_ms;
    uint32_t fault_phase, pending_mask, event_port, event_kind, event_token;
} GatewayBusinessRecords;
extern volatile GatewayBusinessRecords g_gateway_business_records;
typedef struct {
    uint32_t status, first_error, fault_vector, assert_file, assert_line;
    uint32_t public_completed, dealer_completed, uart_completed, dealer_max_group_ms;
#if !defined(LIVE52_R3_V45) || !LIVE52_R3_V45
    int64_t public_output_q32[24];
#endif
} GatewayRecords;
extern volatile GatewayRecords g_gateway_records;
void Records_Init(void);
enum GatewayProgress { PROGRESS_CONNECT_P1=1, PROGRESS_P1_OK, PROGRESS_CONNECT_P2,
    PROGRESS_P2_OK, PROGRESS_PEER_OK, PROGRESS_PREPARED, PROGRESS_REPLAY_START,
    PROGRESS_REPLAY_COMPLETE, PROGRESS_PASS, PROGRESS_FAIL, PROGRESS_RETRY, PROGRESS_INIT, PROGRESS_M_OK,
    PROGRESS_DRIVE_ACTIVE, PROGRESS_KEY_START, PROGRESS_LINK_RETRY };
void Records_Progress(unsigned event);
unsigned Records_NextProgress(void);
void Records_Fail(uint32_t error);
#define GW_RECORD_HEADER (THREE_BOARD_LONG_RUN ? 320U : 256U)
#define GW_RECORD_ROW (THREE_BOARD_IP570_DRIVE ? 88U : 80U)
#define GW_RECORD_BYTES (GW_RECORD_HEADER + 24U * GW_RECORD_ROW)
#define GW_EXPORT_BYTES (13U + GW_RECORD_BYTES + 2U)
void Records_Metadata(const uint8_t binding[32], const uint8_t manifest[32],
                       const uint8_t controller[32], uint64_t first);
void Records_TraceBegin(uint64_t step, const int32_t y[2], uint32_t sample, uint32_t budget);
void Records_TracePeer(unsigned port, uint32_t now);
void Records_TraceOutput(int64_t output, uint32_t now);
void Records_TraceApplied(uint32_t now);
void Records_TraceDriveActuator(int32_t pwm, uint32_t supply_mv);
/* Definition is compiled only for the trim-carrying record schemas. */
void Records_TraceDriveTrim(int16_t trim_q14);
#if THREE_BOARD_IP570_DRIVE
void Records_TraceDriveTiming(uint16_t sample, uint16_t result, uint16_t boundary);
void Records_TraceDriveResultReady(uint32_t elapsed_ms);
#endif
void Records_TracePrepared(uint32_t now, unsigned stock);
void Records_LinkFault(unsigned port, unsigned error, unsigned transferred, uint32_t now);
void Records_LinkRegisters(uint32_t status, uint32_t dma_flags, uint32_t rx_left, uint32_t tx_left);
void Records_TestCounters(unsigned missed_periods, unsigned random_consumed);
enum GatewayMetric { GW_METRIC_IRQ_POLL, GW_METRIC_DEALER_CPU, GW_METRIC_REFILL_START,
    GW_METRIC_SPI2_TRANSACTION, GW_METRIC_P1_DURING_REFILL, GW_METRIC_P1_PUBLISH,
    GW_METRIC_CREDIT_ROUND_TRIP, GW_METRIC_COMPUTE_SLICE };
/* Short DWT slices or sleep-inclusive TIM2 microseconds * 72, depending on
 * metric. Do not add overlapping maxima; see the preparation handoff. */
void Records_MetricMax(unsigned metric, uint32_t cycles);
void Records_MetricIncrement(unsigned metric);
void Records_Freeze(void);
int Records_ExportStart(void);
int Records_ExportNext(uint8_t *out);
int Records_ExportBusy(void);
#endif
