#include "board_transport.h"
#include "two_board_test.h"
#include <string.h>
volatile BoardDiagnostics g_board;
volatile TransportLane g_transport[TRANSPORT_LANES];
GPIO_TypeDef gpio_a, gpio_b;
DMA_TypeDef dma_one;
DMA_Channel_TypeDef dma_channels[8];
SPI_TypeDef spi_one;
USART_TypeDef usart_one;
I2C_TypeDef i2c_one;
EXTI_TypeDef exti_one;
uint8_t g_spi_rx[576], g_spi_tx[576], g_client_rx[72], g_client_tx[64];
int Transport_SPI_Arm(uint16_t length, uint32_t timeout)
{
    if (g_transport[TRANSPORT_SPI].state != TRANSPORT_IDLE) { return -1; }
    g_transport[TRANSPORT_SPI].expected = length;
    g_transport[TRANSPORT_SPI].timeout_ms = timeout;
    g_transport[TRANSPORT_SPI].state = TRANSPORT_ARMED;
    return 0;
}
int Transport_Release(unsigned lane)
{
    if (g_transport[lane].state != TRANSPORT_DONE) { return -1; }
    g_transport[lane].state = TRANSPORT_IDLE;
    return 0;
}
void Transport_Stop(void)
{
    unsigned i;
    for (i = 0U; i < TRANSPORT_LANES; ++i) { g_transport[i].state = TRANSPORT_IDLE; }
}
void host_poll(uint32_t ms) { g_board.systick_ms = ms; TwoBoardTest_Poll(); }
unsigned host_pending(void) { return g_transport[TRANSPORT_SPI].state == TRANSPORT_ARMED; }
unsigned host_length(void) { return g_transport[TRANSPORT_SPI].expected; }
void host_complete(const uint8_t *data, unsigned length)
{
    memcpy(g_spi_rx, data, length);
    g_transport[TRANSPORT_SPI].transferred = length;
    g_transport[TRANSPORT_SPI].state = TRANSPORT_DONE;
}
unsigned host_status(void) { return g_two_board_test.phase; }
unsigned host_failure(void) { return g_two_board_test.failure; }
unsigned host_serial_byte(unsigned command)
{
    usart_one.SR = USART_SR_TXE | (command ? USART_SR_RXNE : 0U);
    if (command) { usart_one.DR = command; }
    TwoBoardTest_Poll();
    return usart_one.DR & 255U;
}

#if BOARD_THREE_BOARD_TEST
int Transport_ClientReceive(uint16_t length, uint32_t timeout)
{
    if (g_transport[TRANSPORT_CLIENT_RX].state != TRANSPORT_IDLE) { return -1; }
    g_transport[TRANSPORT_CLIENT_RX].expected = length;
    g_transport[TRANSPORT_CLIENT_RX].timeout_ms = timeout;
    g_transport[TRANSPORT_CLIENT_RX].state = TRANSPORT_ARMED;
    return 0;
}

int Transport_ClientSend(uint16_t length, uint32_t timeout)
{
    if (g_transport[TRANSPORT_CLIENT_TX].state != TRANSPORT_IDLE) { return -1; }
    g_transport[TRANSPORT_CLIENT_TX].expected = length;
    g_transport[TRANSPORT_CLIENT_TX].timeout_ms = timeout;
    g_transport[TRANSPORT_CLIENT_TX].state = TRANSPORT_ARMED;
    return 0;
}

unsigned host_client_armed(unsigned tx)
{
    unsigned lane = tx ? TRANSPORT_CLIENT_TX : TRANSPORT_CLIENT_RX;
    return g_transport[lane].state == TRANSPORT_ARMED ? g_transport[lane].expected : 0U;
}

void host_client_complete(unsigned tx, const uint8_t *data, unsigned length)
{
    unsigned lane = tx ? TRANSPORT_CLIENT_TX : TRANSPORT_CLIENT_RX;
    if (!tx) { memcpy(g_client_rx, data, length); }
    g_transport[lane].transferred = length;
    g_transport[lane].state = TRANSPORT_DONE;
}
#endif
