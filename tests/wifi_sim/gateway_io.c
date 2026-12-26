#include "gateway.h"
#include "usart2_p1.h"
#include "spi2_p2.h"
#include <assert.h>
#include <string.h>
volatile uint32_t g_gateway_ms;
uint32_t host_clock_us;
volatile enum GatewayUartState g_gateway_uart_rx,g_gateway_uart_tx;
volatile enum GatewayUartError g_gateway_uart_error;
volatile uint32_t g_gateway_uart_fault[4];
volatile Spi2Diagnostics g_spi2_p2;
static uint8_t *uart_rx,*spi_rx;
static const uint8_t *uart_tx,*spi_tx;
static unsigned uart_rx_length,uart_tx_length,spi_length;
int GatewayBoard_Init(void) { return 0; }
void USART1Debug_Poll(void) {}
int GatewayUart2_Init(void)
{
    g_gateway_uart_rx=g_gateway_uart_tx=GW_UART_IDLE; g_gateway_uart_error=GW_UART_OK;
    uart_rx=NULL; uart_tx=NULL; return 0;
}
void GatewayUart2_Stop(void) { uart_rx=NULL; uart_tx=NULL; g_gateway_uart_rx=g_gateway_uart_tx=GW_UART_IDLE; }
int GatewayUart2_Receive(uint8_t *bytes,uint16_t length)
{
    assert(g_gateway_uart_rx!=GW_UART_ACTIVE);
    uart_rx=bytes; uart_rx_length=length; g_gateway_uart_rx=GW_UART_ACTIVE; return 0;
}
int GatewayUart2_Send(const uint8_t *bytes,uint16_t length)
{
    assert(g_gateway_uart_tx!=GW_UART_ACTIVE);
    uart_tx=bytes; uart_tx_length=length; g_gateway_uart_tx=GW_UART_ACTIVE; return 0;
}
int SPI2P2_Init(void) { SPI2P2_Stop(); return 0; }
void SPI2P2_Stop(void) { spi_rx=NULL; spi_tx=NULL; g_spi2_p2.state=SPI2_IDLE; g_spi2_p2.error=SPI2_OK; }
int SPI2P2_Start(const uint8_t *tx,uint8_t *rx,uint16_t length,uint32_t now,uint32_t budget)
{
    (void)now;(void)budget;
    assert(spi_rx==NULL);
    spi_tx=tx; spi_rx=rx; spi_length=length; g_spi2_p2.state=SPI2_ACTIVE; return 0;
}
void SPI2P2_Poll(uint32_t now) { (void)now; }
int host_poll(unsigned now) { host_clock_us=now; g_gateway_ms=now/1000U; return Gateway_Poll(); }
unsigned host_uart_tx_length(void) { return g_gateway_uart_tx==GW_UART_ACTIVE?uart_tx_length:0U; }
const uint8_t *host_uart_tx_data(void) { return uart_tx; }
unsigned host_uart_rx_length(void) { return g_gateway_uart_rx==GW_UART_ACTIVE?uart_rx_length:0U; }
void host_uart_deliver(const uint8_t *bytes,unsigned length)
{
    assert(host_uart_rx_length()==length); memcpy(uart_rx,bytes,length); g_gateway_uart_rx=GW_UART_DONE;
}
void host_uart_tx_done(void) { g_gateway_uart_tx=GW_UART_DONE; }
unsigned host_spi_length(void) { return spi_rx!=NULL?spi_length:0U; }
const uint8_t *host_spi_tx_data(void) { return spi_tx; }
void host_spi_complete(const uint8_t *bytes,unsigned length)
{
    assert(spi_rx!=NULL && length==spi_length);
    if (bytes) { memcpy(spi_rx,bytes,length); } else { memset(spi_rx,0,length); }
    spi_rx=NULL; g_spi2_p2.state=SPI2_DONE; g_spi2_p2.transferred=length;
}
