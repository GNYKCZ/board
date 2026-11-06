#include "stm32f10x.h"
#include "client_link.h"
#include "client_uart_frame.h"
#include <assert.h>
#include <string.h>

USART_TypeDef usart3;
I2C_TypeDef i2c1;
DMA_TypeDef dma1;
DMA_Channel_TypeDef channels[8];
static uint8_t tx[71], rx[71];

void USART3_IRQHandler(void);
void DMA1_Channel2_IRQHandler(void);
void DMA1_Channel3_IRQHandler(void);
void DMA1_Channel6_IRQHandler(void);
void DMA1_Channel7_IRQHandler(void);
void I2C1_EV_IRQHandler(void);
void I2C1_ER_IRQHandler(void);

static void reset(void)
{
    memset(&usart3, 0, sizeof(usart3));
    memset(&i2c1, 0, sizeof(i2c1));
    memset(&dma1, 0, sizeof(dma1));
    memset(channels, 0, sizeof(channels));
    client_link_enable();
}

static void dma_event(unsigned index, uint32_t flags, void (*irq)(void))
{
    unsigned shift = 4U * (index - 1U);
    dma1.ISR = (flags | 1U) << shift;
    irq();
    assert(dma1.IFCR == flags << shift);
    dma1.ISR = 0U;
}

static void address(int read)
{
    i2c1.CR1 &= ~I2C_CR1_START;
    i2c1.SR1 = I2C_SR1_SB;
    i2c1.SR2 = I2C_SR2_MSL | I2C_SR2_BUSY;
    I2C1_EV_IRQHandler();
    assert(i2c1.DR == (0x64U | (unsigned)read));
}

static void ack_address(void)
{
    i2c1.SR1 = I2C_SR1_ADDR;
    I2C1_EV_IRQHandler();
    i2c1.SR1 = 0U;
}

static void finish_stop(void)
{
    assert(i2c1.CR1 & I2C_CR1_STOP);
    i2c1.CR1 &= ~I2C_CR1_STOP;
    i2c1.SR1 = 0U;
    i2c1.SR2 = 0U;
}

static void fault(enum ClientLinkError expected)
{
    assert(client_link_error() == expected);
    assert(client_link_state(LINK_UART_TX) == LINK_FAULT);
    assert(client_link_state(LINK_UART_RX) == LINK_FAULT);
    assert(client_link_state(LINK_I2C) == LINK_FAULT);
    assert(!((channels[2].CCR | channels[3].CCR | channels[6].CCR | channels[7].CCR) & DMA_CCR1_EN));
    assert(client_link_release(LINK_I2C) == -1);
    assert(client_link_uart_tx(tx, 43U, 8U, 10U) == -1);
}

int main(void)
{
    reset();
    assert(client_link_uart_rx(rx, 27U, 0U, 10U) == 0);
    assert(client_link_uart_tx(tx, 43U, 0U, 10U) == 0);
    assert(client_link_i2c_write(tx, 19U, 0U, 10U) == 0);
    assert(client_link_i2c_read(rx, 31U, 0U, 10U) == -1);
    address(0);
    ack_address();
    channels[2].CNDTR = 0U;
    dma_event(2U, 2U, DMA1_Channel2_IRQHandler);
    client_link_poll(2U);
    assert(client_link_state(LINK_UART_TX) == LINK_ACTIVE);
    usart3.SR = USART_SR_TC;
    USART3_IRQHandler();
    channels[6].CNDTR = 0U;
    dma_event(6U, 2U, DMA1_Channel6_IRQHandler);
    assert(!(i2c1.CR1 & I2C_CR1_STOP) && (i2c1.CR2 & I2C_CR2_ITEVTEN));
    client_link_poll(3U);
    assert(client_link_state(LINK_UART_TX) == LINK_DONE);
    assert(client_link_state(LINK_I2C) == LINK_ACTIVE);
    i2c1.SR1 = I2C_SR1_BTF;
    I2C1_EV_IRQHandler();
    client_link_poll(4U);
    assert(client_link_state(LINK_I2C) == LINK_ACTIVE);
    finish_stop();
    client_link_poll(5U);
    assert(client_link_state(LINK_I2C) == LINK_DONE);
    assert(client_link_release(LINK_I2C) == 0);
    channels[3].CNDTR = 0U;
    dma_event(3U, 2U, DMA1_Channel3_IRQHandler);
    client_link_poll(6U);
    assert(client_link_state(LINK_UART_RX) == LINK_DONE);
    assert(client_link_release(LINK_UART_RX) == 0);
    assert(client_link_i2c_read(rx, 35U, 6U, 10U) == 0);
    assert(i2c1.CR2 & I2C_CR2_LAST);
    address(1);
    ack_address();
    channels[7].CNDTR = 0U;
    dma_event(7U, 2U, DMA1_Channel7_IRQHandler);
    assert(!(i2c1.CR2 & I2C_CR2_LAST));
    finish_stop();
    client_link_poll(7U);
    assert(client_link_state(LINK_I2C) == LINK_DONE);

    reset();
    assert(client_link_i2c_read(rx, 31U, 0U, 10U) == 0);
    address(1);
    i2c1.SR1 = I2C_SR1_AF;
    I2C1_ER_IRQHandler();
    i2c1.SR1 = 0U;
    client_link_poll(1U);
    assert(client_link_state(LINK_I2C) == LINK_ACTIVE && !(channels[7].CCR & DMA_CCR1_EN));
    finish_stop();
    client_link_poll(2U);
    assert(client_link_state(LINK_I2C) == LINK_ADDRESS_NACK);
    assert(client_link_release(LINK_I2C) == 0);
    assert(client_link_i2c_write(tx, 19U, 2U, 10U) == 0);
    address(0);
    ack_address();
    i2c1.SR1 = I2C_SR1_AF;
    I2C1_ER_IRQHandler();
    fault(LINK_BUS_ERROR);

    reset();
    assert(client_link_uart_rx(rx, 27U, UINT32_MAX - 4U, 10U) == 0);
    channels[3].CNDTR = 1U;
    client_link_poll(4U);
    assert(client_link_state(LINK_UART_RX) == LINK_ACTIVE);
    client_link_poll(5U);
    fault(LINK_TIMEOUT);

    reset();
    assert(client_link_uart_rx(rx, 27U, 0U, 10U) == 0);
    channels[3].CNDTR = 0U;
    dma_event(3U, 2U, DMA1_Channel3_IRQHandler);
    usart3.SR = USART_SR_RXNE;
    client_link_poll(1U);
    fault(LINK_UNEXPECTED_RX);

    reset();
    assert(client_link_uart_tx(tx, 43U, 0U, 10U) == 0);
    dma_event(2U, 10U, DMA1_Channel2_IRQHandler);
    fault(LINK_DMA_ERROR);

    reset();
    assert(client_link_i2c_read(rx, 31U, 0U, 10U) == 0);
    channels[7].CNDTR = 0U;
    dma_event(7U, 2U, DMA1_Channel7_IRQHandler);
    fault(LINK_DMA_ERROR);

    reset();
    assert(client_link_i2c_write(tx, 0U, 0U, 10U) == -1);
    assert(client_link_i2c_write(tx, 72U, 0U, 10U) == -1);
    assert(client_link_i2c_read(rx, 1U, 0U, 10U) == -1);
    i2c1.SR2 = I2C_SR2_BUSY;
    assert(client_link_i2c_write(tx, 19U, 0U, 10U) == -1);
    fault(LINK_BUS_ERROR);

    reset();
    assert(client_link_i2c_read(rx, 31U, 0U, 10U) == 0);
    address(1);
    ack_address();
    channels[7].CNDTR = 0U;
    dma_event(7U, 2U, DMA1_Channel7_IRQHandler);
    client_link_poll(10U);
    fault(LINK_TIMEOUT);
    return 0;
}
