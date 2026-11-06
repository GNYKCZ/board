#include "board.h"
#include "board_transport.h"
#include "peer_service.h"
#include "peer_spi2.h"
#include "usart2_p1.h"
#include "peer_export.h"
#include <assert.h>
#include <string.h>

volatile BoardDiagnostics g_board;
uint8_t g_spi_rx[1100],g_spi_tx[1100],g_client_rx[80],g_client_tx[80];
volatile TransportLane g_transport[TRANSPORT_LANES];
volatile PeerSpi2Diagnostics g_peer_spi2;
volatile enum GatewayUartState g_gateway_uart_rx,g_gateway_uart_tx;
volatile enum GatewayUartError g_gateway_uart_error;
volatile uint32_t g_gateway_uart_fault[4];
GPIO_TypeDef gpio_a,gpio_b;
DMA_TypeDef dma_one;
DMA_Channel_TypeDef dma_channels[8];
SPI_TypeDef spi_one;
USART_TypeDef usart_one;
I2C_TypeDef i2c_one;
EXTI_TypeDef exti_one;
static uint8_t *uart_rx;
static const uint8_t *uart_tx;
static unsigned uart_rx_length,uart_tx_length,spi_tx_length,microseconds;
static uint8_t spi_rx[124],spi_tx[124];
static unsigned poll_tick;
void host_set_poll_tick(unsigned enabled) { poll_tick=enabled; }

void Transport_Init(void) { memset((void*)g_transport,0,sizeof(g_transport)); }
void Transport_Stop(void)
{
    if (g_transport[0].state==TRANSPORT_ARMED || g_transport[0].state==TRANSPORT_ACTIVE) {
        g_transport[0].state=TRANSPORT_FAULT; g_transport[0].error=TRANSPORT_ERROR_ORDER;
    }
}
void Transport_Poll(void)
{
    /* Model SysTick interrupting a service poll after its entry timestamp. */
    if (poll_tick) { ++g_board.systick_ms; }
    if (g_transport[0].state==TRANSPORT_ARMED &&
        g_board.systick_ms-g_transport[0].started_ms>=g_transport[0].timeout_ms) {
        g_transport[0].state=TRANSPORT_FAULT; g_transport[0].error=TRANSPORT_ERROR_TIMEOUT;
    }
}
int Transport_Quiescent(void) { return g_transport[0].state!=TRANSPORT_ARMED; }
int Transport_SPI_Arm(uint16_t length,uint32_t timeout)
{
    assert(g_transport[0].state==TRANSPORT_IDLE);
    g_transport[0].expected=length; g_transport[0].timeout_ms=timeout;
    g_transport[0].started_ms=g_board.systick_ms; g_transport[0].state=TRANSPORT_ARMED;
    return 0;
}
int Transport_Release(unsigned lane)
{
    assert(g_transport[lane].state==TRANSPORT_DONE);
    g_transport[lane].state=TRANSPORT_IDLE; return 0;
}
uint16_t PeerBoard_Microseconds(void) { return (uint16_t)(g_board.systick_ms*1000U+microseconds++); }
int GatewayUart2_Init(void)
{
    g_gateway_uart_rx=g_gateway_uart_tx=GW_UART_IDLE;
    g_gateway_uart_error=GW_UART_OK; uart_rx=NULL; uart_tx=NULL; return 0;
}
void GatewayUart2_Stop(void)
{
    uart_rx=NULL; uart_tx=NULL; g_gateway_uart_rx=g_gateway_uart_tx=GW_UART_IDLE;
}
int GatewayUart2_Receive(uint8_t *bytes,uint16_t length)
{
    if (g_gateway_uart_rx==GW_UART_ACTIVE) { return -1; }
    uart_rx=bytes; uart_rx_length=length; g_gateway_uart_rx=GW_UART_ACTIVE; return 0;
}
int GatewayUart2_Send(const uint8_t *bytes,uint16_t length)
{
    if (g_gateway_uart_tx==GW_UART_ACTIVE) { return -1; }
    uart_tx=bytes; uart_tx_length=length; g_gateway_uart_tx=GW_UART_ACTIVE; return 0;
}
int PeerSPI2_Init(void) { memset((void*)&g_peer_spi2,0,sizeof(g_peer_spi2)); return 0; }
void PeerSPI2_Stop(void) { g_peer_spi2.state=PEER_SPI2_IDLE; }
int PeerSPI2_Receive(void)
{
    assert(g_peer_spi2.state==PEER_SPI2_IDLE);
    g_peer_spi2.transmitting=0U; g_peer_spi2.state=PEER_SPI2_ARMED; return 0;
}
int PeerSPI2_Listen(const uint8_t reply[BOOT_BYTES])
{
    int result=PeerSPI2_Receive(); memcpy(spi_tx,reply,BOOT_BYTES); spi_tx_length=BOOT_BYTES; return result;
}
int PeerSPI2_Send(const uint8_t *bytes,size_t length)
{
    assert(g_peer_spi2.state==PEER_SPI2_IDLE && length<=sizeof(spi_tx));
    memcpy(spi_tx,bytes,length); spi_tx_length=(unsigned)length;
    g_peer_spi2.transmitting=1U; g_peer_spi2.state=PEER_SPI2_ARMED; return 0;
}
const uint8_t *PeerSPI2_Data(void) { return spi_rx; }
int PeerSPI2_Release(void) { assert(g_peer_spi2.state==PEER_SPI2_DONE); g_peer_spi2.state=PEER_SPI2_IDLE; return 0; }

void host_init(void) { Transport_Init(); PeerService_Init(); }
int host_poll(unsigned now) { g_board.systick_ms=now; return PeerService_Poll(); }
unsigned host_peer_length(void) { return g_transport[0].state==TRANSPORT_ARMED?g_transport[0].expected:0U; }
const uint8_t *host_peer_data(void) { return g_spi_tx; }
void host_peer_deliver(const uint8_t *bytes,unsigned length)
{
    assert(host_peer_length()==length);
    memcpy(g_spi_rx,bytes,length); g_transport[0].transferred=(uint16_t)length; g_transport[0].state=TRANSPORT_DONE;
}
unsigned host_uart_tx_length(void) { return g_gateway_uart_tx==GW_UART_ACTIVE?uart_tx_length:0U; }
const uint8_t *host_uart_tx_data(void) { return uart_tx; }
unsigned host_uart_rx_length(void) { return g_gateway_uart_rx==GW_UART_ACTIVE?uart_rx_length:0U; }
void host_uart_deliver(const uint8_t *bytes,unsigned length)
{
    assert(host_uart_rx_length()==length); memcpy(uart_rx,bytes,length); g_gateway_uart_rx=GW_UART_DONE;
}
void host_uart_tx_done(void) { assert(g_gateway_uart_tx==GW_UART_ACTIVE); g_gateway_uart_tx=GW_UART_DONE; }
unsigned host_spi_ready(void) { return g_peer_spi2.state==PEER_SPI2_ARMED; }
unsigned host_spi_transmitting(void) { return g_peer_spi2.transmitting; }
unsigned host_spi_tx_length(void) { return spi_tx_length; }
const uint8_t *host_spi_tx_data(void) { return spi_tx; }
void host_spi_deliver(const uint8_t *bytes,unsigned length)
{
    assert(host_spi_ready() && !g_peer_spi2.transmitting && length<=sizeof(spi_rx));
    memcpy(spi_rx,bytes,length); g_peer_spi2.received=length; g_peer_spi2.state=PEER_SPI2_DONE;
}
void host_spi_tx_done(unsigned length)
{
    assert(host_spi_ready() && g_peer_spi2.transmitting && length==spi_tx_length);
    g_peer_spi2.received=length; g_peer_spi2.state=PEER_SPI2_DONE;
}
unsigned host_export_byte(unsigned command)
{
    usart_one.SR=USART_SR_TXE|(command?USART_SR_RXNE:0U);
    if (command) { usart_one.DR=command; }
    PeerExport_Poll(); return usart_one.DR;
}
