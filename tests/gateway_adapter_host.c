/* Real gateway owner/adapter, production peer runtimes, mocked peripheral IO. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "gateway.h"
#include "hardware_links.h"
#include "three_board_test.h"
#include "records.h"
#include "wire.h"
#include "usart2_p1.h"
#include "spi2_p2.h"
#include "gateway_peer_model.h"
#include "session_wire.h"

volatile uint32_t g_gateway_ms;
volatile enum GatewayUartState g_gateway_uart_rx, g_gateway_uart_tx;
volatile enum GatewayUartError g_gateway_uart_error;
volatile uint32_t g_gateway_uart_fault[4];
volatile Spi2Diagnostics g_spi2_p2;
static uint8_t *uart_rx, *spi_rx;
static uint16_t uart_length, spi_length;
static uint8_t spi_tx[71];
static unsigned delay_ticks, corrupt_boot;

int GatewayBoard_Init(void) { return 0; }
void USART1Debug_Poll(void) { }
int GatewayUart2_Init(void)
{
    g_gateway_uart_error = GW_UART_OK;
    g_gateway_uart_rx = g_gateway_uart_tx = GW_UART_IDLE;
    uart_rx = NULL;
    return 0;
}
void GatewayUart2_Stop(void)
{
    uart_rx = NULL;
    g_gateway_uart_rx = g_gateway_uart_tx = GW_UART_IDLE;
}
int GatewayUart2_Receive(uint8_t *data, uint16_t length)
{
    assert(uart_rx == NULL);
    uart_rx = data; uart_length = length;
    g_gateway_uart_rx = GW_UART_ACTIVE;
    return 0;
}
int GatewayUart2_Send(const uint8_t *data, uint16_t length)
{
    Peers_P1Write(data, length);
    g_gateway_uart_tx = GW_UART_DONE;
    return 0;
}
int SPI2P2_Init(void) { SPI2P2_Stop(); return 0; }
void SPI2P2_Stop(void)
{
    spi_rx = NULL;
    g_spi2_p2.state = SPI2_IDLE; g_spi2_p2.error = SPI2_OK;
}
int SPI2P2_Start(const uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t now, uint32_t budget)
{
    (void)now; (void)budget;
    assert(spi_rx == NULL && length <= 71U);
    memcpy(spi_tx, tx, length);
    spi_rx = rx; spi_length = length;
    g_spi2_p2.state = SPI2_ACTIVE;
    return 0;
}
void SPI2P2_Poll(uint32_t now)
{
    (void)now;
    if (spi_rx == NULL || delay_ticks) { return; }
    if (spi_tx[0]==BOOT_REQUEST) {
        Peers_P2Write(spi_tx,spi_length); assert(Peers_P2Read(spi_rx,spi_length));
    } else if (spi_tx[0] != 0U) {
        Peers_P2Write(spi_tx, spi_length);
        memset(spi_rx, 0, spi_length);
    } else if (!Peers_P2Read(spi_rx, spi_length)) { return; }
    if (corrupt_boot && spi_tx[0] == 0U && spi_length == 35U) { spi_rx[20] ^= 1U; }
    spi_rx = NULL;
    g_spi2_p2.transferred = spi_length;
    g_spi2_p2.state = SPI2_DONE;
}

static void run(unsigned corrupt)
{
    unsigned now, i, count = 0U;
    uint8_t packet[GW_EXPORT_BYTES], other[GW_EXPORT_BYTES], byte;
    FILE *file;
    Gateway_StopSession();
    g_gateway_ms=0U; Gateway_Init();
    assert(g_gateway_records.status == GW_RUNNING);
    Peers_Init();
    corrupt_boot = corrupt;
    assert(ThreeBoardTest_Start(0U) == -1);
    assert(Records_ExportStart() == -1);
    for (now = 0U; now < 10000U; ++now) {
        g_gateway_ms = now;
        delay_ticks = now % 3U == 0U;
        if (uart_rx != NULL && !delay_ticks && Peers_P1Read(uart_rx, uart_length)) {
            uart_rx = NULL; g_gateway_uart_rx = GW_UART_DONE;
        }
        for (i = 0U; i < 8U; ++i) {
            Gateway_Poll();
            if (Gateway_State()==GW_FLOW_READY) { (void)ThreeBoardTest_Start(now); }
        }
        if (g_gateway_records.status == GW_PASS || g_gateway_records.status == GW_FAIL) { break; }
    }
    assert(now < 10000U);
    if (corrupt) {
        assert(g_gateway_records.status == GW_FAIL && Peers_PassDisplayed() == 0U);
    } else {
        assert(g_gateway_records.status == GW_PASS && g_gateway_business_records.applied == 24U);
        assert(g_gateway_business_records.fragments_sent == 96U);
        assert(Peers_Compared() == 120U && Peers_PassDisplayed() == 1U);
    }
    assert(Records_ExportStart() == 0);
    while (Records_ExportNext(&byte)) { assert(count < sizeof(packet)); packet[count++] = byte; }
    assert(count == sizeof(packet));
    assert(Records_ExportStart() == 0);
    count = 0U;
    while (Records_ExportNext(&byte)) { other[count++] = byte; }
    assert(count == sizeof(other) && memcmp(packet, other, sizeof(packet)) == 0);
    assert(memcmp(packet, "GDUMP001", 8U) == 0);
    assert(wire_crc16_ccitt_false(packet + 13U, GW_RECORD_BYTES) ==
           ((unsigned)packet[GW_EXPORT_BYTES-2U] << 8 | packet[GW_EXPORT_BYTES-1U]));
    file = fopen(corrupt ? "gateway-fail.packet" : "gateway-pass.packet", "wb");
    assert(file != NULL && fwrite(packet, 1, sizeof(packet), file) == sizeof(packet));
    assert(fclose(file) == 0);
}

int main(void)
{
    run(0U);
    run(1U);
    puts("Gateway hardware adapter/test loader: real P1/P2 kernels, 24 outputs, 120 state fields, 96 fragments, terminal ACK and repeatable PASS/FAIL exports passed");
    return 0;
}
