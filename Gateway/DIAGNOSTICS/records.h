#ifndef GATEWAY_RECORDS_H
#define GATEWAY_RECORDS_H
#include <stdint.h>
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
    int64_t public_output_q32[24];
} GatewayRecords;
extern volatile GatewayRecords g_gateway_records;
void Records_Init(void);
enum GatewayProgress { PROGRESS_CONNECT_P1=1, PROGRESS_P1_OK, PROGRESS_CONNECT_P2,
    PROGRESS_P2_OK, PROGRESS_PEER_OK, PROGRESS_PREPARED, PROGRESS_REPLAY_START,
    PROGRESS_REPLAY_COMPLETE, PROGRESS_PASS, PROGRESS_FAIL, PROGRESS_RETRY, PROGRESS_INIT };
void Records_Progress(unsigned event);
unsigned Records_NextProgress(void);
void Records_Fail(uint32_t error);
#define GW_RECORD_HEADER 256U
#define GW_RECORD_ROW 80U
#define GW_RECORD_BYTES (GW_RECORD_HEADER + 24U * GW_RECORD_ROW)
#define GW_EXPORT_BYTES (13U + GW_RECORD_BYTES + 2U)
void Records_Metadata(const uint8_t binding[32], const uint8_t manifest[32],
                       const uint8_t controller[32], uint64_t first);
void Records_TraceBegin(uint64_t step, const int32_t y[2], uint32_t sample, uint32_t budget);
void Records_TracePeer(unsigned port, uint32_t now);
void Records_TraceOutput(int64_t output, uint32_t now);
void Records_TraceApplied(uint32_t now);
void Records_TracePrepared(uint32_t now, unsigned stock);
void Records_LinkFault(unsigned port, unsigned error, unsigned transferred, uint32_t now);
void Records_LinkRegisters(uint32_t status, uint32_t dma_flags, uint32_t rx_left, uint32_t tx_left);
void Records_TestCounters(unsigned missed_periods, unsigned random_consumed);
void Records_Freeze(void);
int Records_ExportStart(void);
int Records_ExportNext(uint8_t *out);
int Records_ExportBusy(void);
#endif
