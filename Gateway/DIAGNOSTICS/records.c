/* Last modified: 2026-11-07 22:01:13 UTC+8. */
#include "records.h"
#include "gateway_config.h"
#if GW_ENABLE_MOTOR_SPI
#include "motor_remote.h"
#endif
/* Main-loop-only milestones: bounded queue, never print inside a driver/IRQ. */
static uint8_t progress_queue[32];
static unsigned progress_read,progress_write;
void Records_Progress(unsigned event)
{
    unsigned next=(progress_write+1U)%32U;
    if (next==progress_read) { progress_read=(progress_read+1U)%32U; }
    progress_queue[progress_write]=(uint8_t)event; progress_write=next;
}
unsigned Records_NextProgress(void)
{
    unsigned event;
    if (progress_read==progress_write) { return 0U; }
    event=progress_queue[progress_read]; progress_read=(progress_read+1U)%32U;
    return event;
}
#include <string.h>
#include "wire.h"
volatile GatewayRecords g_gateway_records;
volatile GatewayBusinessRecords g_gateway_business_records;
static uint8_t image[GW_RECORD_BYTES];
static unsigned rows, overflow, frozen, export_index;
static uint16_t export_crc;
static uint32_t io_fault[4], missed_periods, random_consumed;
static uint32_t io_registers[4];
static uint32_t maximum_latency, maximum_prepared, maximum_latency_row;

static void put32(uint8_t *out, uint32_t value)
{
    unsigned i;
    for (i = 0U; i < 4U; ++i) { out[i] = (uint8_t)(value >> (24U - i * 8U)); }
}
static void put64(uint8_t *out, uint64_t value)
{
    unsigned i;
    for (i = 8U; i > 0U; --i) { out[i - 1U] = (uint8_t)value; value >>= 8; }
}
static uint32_t metric_value(unsigned metric)
{
    const uint8_t *bytes = image + 254U + metric * 4U;
    return ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
           ((uint32_t)bytes[2] << 8) | bytes[3];
}
void Records_MetricMax(unsigned metric, uint32_t cycles)
{
    if (THREE_BOARD_LONG_RUN && !frozen && metric < 8U && cycles > metric_value(metric)) {
        put32(image + 254U + metric * 4U, cycles);
        put32(image + 286U + metric * 4U, rows);
    }
}
void Records_MetricIncrement(unsigned metric)
{
    if (THREE_BOARD_LONG_RUN && !frozen && metric < 8U) {
        uint32_t value = metric_value(metric);
        if (value != UINT32_MAX) { put32(image + 254U + metric * 4U, value + 1U); }
    }
}
static uint8_t *current(void) { return rows && !overflow && !frozen ? image + GW_RECORD_HEADER + ((rows - 1U) % 24U) * GW_RECORD_ROW : NULL; }
void Records_Init(void)
{
    memset((void *)&g_gateway_records, 0, sizeof(g_gateway_records));
    memset(image, 0, sizeof(image)); memset(io_fault, 0, sizeof(io_fault));
    memset(io_registers, 0, sizeof(io_registers));
    rows = overflow = frozen = export_index = missed_periods = random_consumed = 0U;
    maximum_latency = maximum_prepared = maximum_latency_row = 0U;
}
void Records_Fail(uint32_t error)
{
    if (g_gateway_records.first_error == 0U) { g_gateway_records.first_error = error; }
    g_gateway_records.status = GW_FAIL;
}
void Records_Metadata(const uint8_t binding[32], const uint8_t manifest[32],
                       const uint8_t controller[32], uint64_t first)
{
    if (frozen) { return; }
    memcpy(image + 48U, binding, 32U); memcpy(image + 80U, manifest, 32U);
    memcpy(image + 112U, controller, 32U); put64(image + 32U, first);
}
void Records_TraceBegin(uint64_t step, const int32_t y[2], uint32_t sample, uint32_t budget)
{
    uint8_t *row;
    if (frozen) { return; }
    if (!THREE_BOARD_LONG_RUN && rows == 24U) { overflow = 1U; return; }
    ++rows;
    row = current();
    memset(row, 0, GW_RECORD_ROW);
    put64(row, step); put32(row + 8U, (uint32_t)y[0]); put32(row + 12U, (uint32_t)y[1]);
    put32(row + 24U, sample); put32(row + 64U, budget);
}
void Records_TracePeer(unsigned port, uint32_t now)
{
    uint8_t *row = current();
    if (row == NULL || port > 1U) { return; }
    put32(row + (port == 0U ? 28U : 32U), now); row[51] |= (uint8_t)(1U << port);
}
void Records_TraceOutput(int64_t output, uint32_t now)
{
    uint8_t *row = current();
    uint32_t elapsed;
    if (row == NULL) { return; }
    put64(row + 16U, (uint64_t)output); put32(row + 36U, now); row[51] |= 4U;
    elapsed = now - g_gateway_business_records.sample_ms;
    if (elapsed > maximum_latency) { maximum_latency = elapsed; maximum_latency_row = rows - 1U; }
}
void Records_TraceApplied(uint32_t now)
{
    uint8_t *row = current();
    if (row == NULL) { return; }
    put32(row + 40U, now); row[51] |= 8U;
}
void Records_TraceDriveActuator(int32_t pwm, uint32_t supply_mv)
{
    uint8_t *row = current();
    if (row == NULL) { return; }
    row[72] = (uint8_t)((uint16_t)pwm >> 8U); row[73] = (uint8_t)pwm;
    row[74] = (uint8_t)(supply_mv >> 8U); row[75] = (uint8_t)supply_mv;
#if !GW_POSITION_INTEGRAL && !MR_LOW_SPEED_COMP && !GW_DEADZONE_TRIM
    row[76] = 1U; /* Actuator data present. Older captures keep these bytes zero. */
#endif
}
#if GW_POSITION_INTEGRAL || MR_LOW_SPEED_COMP || GW_DEADZONE_TRIM
void Records_TraceDriveTrim(int16_t trim_q14)
{
    uint8_t *row = current();
    if (row == NULL) { return; }
    row[76] = (uint8_t)((uint16_t)trim_q14 >> 8U);
    row[77] = (uint8_t)trim_q14;
}
#endif
#if THREE_BOARD_IP570_DRIVE
void Records_TraceDriveTiming(uint16_t sample, uint16_t result, uint16_t boundary)
{
    uint8_t *row = current();
    if (row == NULL) { return; }
    row[78] = (uint8_t)(sample >> 8U); row[79] = (uint8_t)sample;
    row[80] = (uint8_t)(result >> 8U); row[81] = (uint8_t)result;
    row[82] = (uint8_t)(boundary >> 8U); row[83] = (uint8_t)boundary;
}
void Records_TraceDriveResultReady(uint32_t elapsed_ms)
{
    uint8_t *row = current();
    if (row == NULL) { return; }
    row[84] = (uint8_t)(elapsed_ms >> 8U); row[85] = (uint8_t)elapsed_ms;
}
#endif
void Records_TracePrepared(uint32_t now, unsigned stock)
{
    uint8_t *row = current();
    if (row == NULL) { return; }
    put32(row + 44U, now); row[51] |= 16U;
    put32(row + 52U, stock); put32(row + 56U, g_gateway_business_records.generated);
    put32(row + 60U, g_gateway_business_records.credit_queries);
    if (now - g_gateway_business_records.sample_ms > maximum_prepared) {
        maximum_prepared = now - g_gateway_business_records.sample_ms;
    }
}
void Records_LinkFault(unsigned port, unsigned error, unsigned transferred, uint32_t now)
{
    if (io_fault[1] == 0U) {
        io_fault[0] = port; io_fault[1] = error ? error : 0x100U;
        io_fault[2] = transferred; io_fault[3] = now;
    }
}
void Records_TestCounters(unsigned missed, unsigned consumed)
{
    missed_periods = missed; random_consumed = consumed;
}
void Records_LinkRegisters(uint32_t status, uint32_t dma_flags, uint32_t rx_left, uint32_t tx_left)
{
    io_registers[0] = status; io_registers[1] = dma_flags;
    io_registers[2] = rx_left; io_registers[3] = tx_left;
}
void Records_Freeze(void)
{
    unsigned i;
    uint16_t crc;
    if (frozen || (g_gateway_records.status != GW_PASS && g_gateway_records.status != GW_FAIL)) { return; }
    memcpy(image, GW_DEADZONE_TRIM ? "GREC0007" : MR_LOW_SPEED_COMP ? "GREC0006" : GW_POSITION_INTEGRAL ? "GREC0005" : THREE_BOARD_IP570_DRIVE ? "GREC0004" :
           THREE_BOARD_LONG_RUN ? "GREC0003" : "GREC0001", 8U);
    image[8] = 0U;
    image[9] = GW_DEADZONE_TRIM ? 7U : MR_LOW_SPEED_COMP ? 6U : GW_POSITION_INTEGRAL ? 5U : THREE_BOARD_IP570_DRIVE ? 4U : THREE_BOARD_LONG_RUN ? 3U : 1U;
    image[10] = 3U; image[11] = (uint8_t)g_gateway_records.status;
    image[12] = 0U; image[13] = (uint8_t)(rows < 24U ? rows : 24U); image[14] = 0U; image[15] = 24U;
    put32(image + 16U, g_gateway_records.first_error); put32(image + 20U, g_gateway_business_records.first_error);
    put32(image + 24U, g_gateway_business_records.phase); put32(image + 28U, g_gateway_business_records.applied);
    put32(image + 40U, THREE_RUN_STEPS);
#if GW_ENABLE_MOTOR_SPI
    put32(image + 44U, MR_PERIOD_US);
#else
    put32(image + 44U, 25000U);
#endif
    put32(image + 144U, g_gateway_business_records.generated);
    put32(image + 148U, g_gateway_business_records.fragments_sent);
    put32(image + 152U, g_gateway_business_records.credit_queries);
    put32(image + 156U, g_gateway_business_records.min_stock);
    put32(image + 160U, g_gateway_business_records.fault_ms);
    put32(image + 164U, g_gateway_business_records.fault_phase);
    put32(image + 168U, g_gateway_business_records.pending_mask);
    put32(image + 172U, g_gateway_business_records.event_port);
    put32(image + 176U, g_gateway_business_records.event_kind);
    put32(image + 180U, g_gateway_business_records.event_token);
    for (i = 0U; i < 4U; ++i) { put32(image + 184U + i * 4U, io_fault[i]); }
    put32(image + 200U, g_gateway_records.fault_vector); put32(image + 204U, g_gateway_records.assert_line);
    put32(image + 208U, missed_periods); put32(image + 212U, random_consumed);
    put32(image + 216U, 1U); put32(image + 220U, THREE_BOARD_LONG_RUN ? (rows > 24U ? rows - 24U : 0U) : overflow);
    for (i = 0U; i < 4U; ++i) { put32(image + 224U + i * 4U, io_registers[i]); }
#if THREE_BOARD_LONG_RUN
    put32(image + 240U, maximum_latency); put32(image + 244U, maximum_prepared);
    put32(image + 248U, maximum_latency_row);
#endif
    crc = wire_crc16_ccitt_false(image, GW_RECORD_HEADER - 2U);
    image[GW_RECORD_HEADER - 2U] = (uint8_t)(crc >> 8); image[GW_RECORD_HEADER - 1U] = (uint8_t)crc;
    for (i = 0U; i < (rows < 24U ? rows : 24U); ++i) {
        uint8_t *row = image + GW_RECORD_HEADER + i * GW_RECORD_ROW;
        put32(row + 68U, g_gateway_business_records.first_error);
        crc = wire_crc16_ccitt_false(row, GW_RECORD_ROW - 2U);
        row[GW_RECORD_ROW - 2U] = (uint8_t)(crc >> 8); row[GW_RECORD_ROW - 1U] = (uint8_t)crc;
    }
    export_crc = wire_crc16_ccitt_false(image, sizeof(image));
    frozen = 1U;
}
int Records_ExportStart(void)
{
    if (!frozen || export_index) { return -1; }
    export_index = 1U;
    return 0;
}
int Records_ExportBusy(void) { return export_index != 0U; }
int Records_ExportNext(uint8_t *out)
{
    unsigned index;
    if (!export_index || out == NULL) { return 0; }
    index = export_index - 1U;
    if (index < 8U) { *out = (uint8_t)"GDUMP001"[index]; }
    else if (index == 8U) { *out = 3U; }
    else if (index < 13U) { *out = (uint8_t)(GW_RECORD_BYTES >> ((12U - index) * 8U)); }
    else if (index < 13U + GW_RECORD_BYTES) { *out = image[index - 13U]; }
    else { *out = index == 13U + GW_RECORD_BYTES ? (uint8_t)(export_crc >> 8) : (uint8_t)export_crc; }
    ++export_index;
    if (index + 1U == GW_EXPORT_BYTES) { export_index = 0U; }
    return 1;
}
