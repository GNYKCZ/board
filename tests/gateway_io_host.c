#include <assert.h>
#include <stdio.h>
#include "stm32f10x.h"
#include "spi2_p2.h"
#include "usart2_p1.h"
#include "p1_link.h"
#include "session_wire.h"
GPIO_TypeDef gpio_a, gpio_b;
SPI_TypeDef spi2;
USART_TypeDef uart2;
DMA_TypeDef dma1;
DMA_Channel_TypeDef channels[8];
EXTI_TypeDef exti;
AFIO_TypeDef afio;
static uint16_t microseconds;
static uint8_t tx[WIRE_P2_COMPACT_MAX_BYTES], rx[WIRE_P2_COMPACT_MAX_BYTES];
uint16_t Timebase_Microseconds(void) { return microseconds; }

static void start_low(uint32_t now, unsigned length)
{
    gpio_a.IDR = 0U;
    assert(SPI2P2_Init() == 0);
    assert((exti.IMR & GW_P2_READY_EXTI) && (exti.FTSR & GW_P2_READY_EXTI) &&
           (exti.RTSR & GW_P2_READY_EXTI));
    assert(SPI2P2_Start(tx, rx, (uint16_t)length, now, 10U) == 0);
    assert(SPI2P2_Start(tx, rx, (uint16_t)length, now, 10U) == -1);
}
static void clock_transfer(uint32_t now, unsigned length)
{
    gpio_a.IDR = GW_P2_READY_PIN;
    microseconds = 65535U;
    SPI2P2_Poll(now);
    assert(g_spi2_p2.state == SPI2_SELECTED && gpio_b.BRR == GPIO_Pin_12);
    assert(!(spi2.CR1 & SPI_CR1_SPE));
    SPI2P2_Poll(now);
    assert(g_spi2_p2.state == SPI2_SELECTED);
    microseconds = 1U; /* Two-microsecond setup guard across TIM2 wrap. */
    gpio_a.IDR = 0U;
    SPI2P2_Poll(now);
    assert(g_spi2_p2.state == SPI2_ACTIVE && (spi2.CR1 & SPI_CR1_SPE));
    channels[4].CNDTR = channels[5].CNDTR = 0U;
    dma1.ISR = DMA_ISR_TCIF4 | DMA_ISR_TCIF5;
    SPI2P2_RxIRQ();
    assert(dma1.IFCR == DMA_IFCR_CTCIF4);
    SPI2P2_TxIRQ();
    assert(dma1.IFCR == DMA_IFCR_CTCIF5);
    spi2.SR = SPI_SR_TXE | SPI_SR_BSY;
    SPI2P2_Poll(now);
    assert(g_spi2_p2.state == SPI2_ACTIVE);
    spi2.SR = SPI_SR_TXE;
    SPI2P2_Poll(now);
    assert(g_spi2_p2.state == SPI2_DONE && g_spi2_p2.transferred == length);
    assert(gpio_b.BSRR == GPIO_Pin_12 && !(spi2.CR1 & SPI_CR1_SPE));
    assert(!(channels[4].CCR & DMA_CCR1_EN) && !(channels[5].CCR & DMA_CCR1_EN));
}
int main(void)
{
    static const unsigned lengths[] = {WIRE_P2_COMPACT_OVERHEAD, WIRE_P2_COMPACT_STATUS_BYTES,
        WIRE_P2_COMPACT_RESULT_BYTES, BOOT_BYTES, WIRE_P2_COMPACT_MAX_BYTES};
    unsigned i;
    gpio_a.IDR=GW_P2_READY_PIN;
    SPI2P2_Init();
    assert(SPI2P2_Start(tx,rx,19U,0U,10U)==0);
    /* Only the selected READY line may latch a low transition. */
    gpio_a.IDR=GW_P2_READY_PIN;
    exti.PR=GW_P2_READY_PIN_NUMBER==8U?EXTI_Line0:EXTI_Line8;
    SPI2P2_ReadyIRQ();
    assert(!g_spi2_p2.synchronized);
    gpio_a.IDR=0U; exti.PR=GW_P2_READY_EXTI;
    SPI2P2_ReadyIRQ(); assert(g_spi2_p2.synchronized);
    assert(exti.PR==GW_P2_READY_EXTI);
    SPI2P2_Stop();
    for (i = 0U; i < sizeof(lengths)/sizeof(lengths[0]); ++i) {
        start_low(0U, lengths[i]); clock_transfer(1U, lengths[i]);
    }
    gpio_a.IDR = GW_P2_READY_PIN;
    assert(SPI2P2_Init() == 0);
    assert(SPI2P2_Start(tx, rx, 19U, 0xfffffff8U, 10U) == 0);
    SPI2P2_Poll(0xfffffff9U);
    assert(g_spi2_p2.state == SPI2_WAIT_READY); /* Reject pre-existing READY high. */
    SPI2P2_Poll(2U);
    assert(g_spi2_p2.state == SPI2_FAULT && g_spi2_p2.error == SPI2_TIMEOUT);
    SPI2P2_Stop();
    assert(g_spi2_p2.state == SPI2_IDLE && !(channels[4].CCR & DMA_CCR1_EN));
    start_low(0U, 19U);
    dma1.ISR = DMA_ISR_TEIF4;
    SPI2P2_RxIRQ();
    assert(g_spi2_p2.state == SPI2_FAULT && g_spi2_p2.error == SPI2_DMA_ERROR);
    assert(dma1.IFCR == (DMA_IFCR_CGIF4 | DMA_IFCR_CGIF5));
    start_low(0U, 19U);
    spi2.SR = SPI_SR_OVR;
    SPI2P2_ErrorIRQ();
    assert(g_spi2_p2.error == SPI2_BUS_ERROR);
    SPI2P2_Stop();
    dma1.ISR = DMA_ISR_TEIF4;
    SPI2P2_RxIRQ();
    assert(g_spi2_p2.state == SPI2_IDLE); /* Late DMA cannot revive a stopped bus. */
    start_low(0U, 19U);
    gpio_a.IDR = GW_P2_READY_PIN; microseconds = 10U; SPI2P2_Poll(0U);
    microseconds = 12U; SPI2P2_Poll(0U);
    channels[4].CNDTR = channels[5].CNDTR = 0U;
    spi2.SR = SPI_SR_TXE; SPI2P2_Poll(1U);
    assert(g_spi2_p2.error == SPI2_READY_ERROR); /* READY was never withdrawn. */

    assert(GatewayUart2_Init() == 0);
    assert(GatewayUart2_Receive(rx, CLIENT_UART_RESULT_BYTES) == 0 &&
           GatewayUart2_Send(tx, CLIENT_UART_INPUT_BYTES) == 0);
    channels[6].CNDTR = channels[7].CNDTR = 0U;
    dma1.ISR = DMA_ISR_TCIF6 | DMA_ISR_TCIF7;
    GatewayUart2_RxIRQ();
    assert(dma1.IFCR == DMA_IFCR_CTCIF6 && g_gateway_uart_rx == GW_UART_ACTIVE);
    GatewayUart2_TxIRQ();
    assert(dma1.IFCR == DMA_IFCR_CTCIF7 && g_gateway_uart_tx == GW_UART_ACTIVE);
    uart2.SR = USART_SR_IDLE | USART_SR_TC;
    GatewayUart2_USARTIRQ();
    assert(g_gateway_uart_rx == GW_UART_DONE && g_gateway_uart_tx == GW_UART_DONE);
    uart2.SR = USART_SR_RXNE; GatewayUart2_USARTIRQ();
    assert(g_gateway_uart_error == GW_UART_EXTRA);
    assert(GatewayUart2_Init() == 0 && GatewayUart2_Receive(rx, CLIENT_UART_RESULT_BYTES) == 0);
    channels[6].CNDTR = 1U; uart2.SR = USART_SR_IDLE;
    GatewayUart2_USARTIRQ();
    assert(g_gateway_uart_error == GW_UART_SHORT);
    puts("Gateway actual SPI2/USART2 drivers: frame sizes, CS/BSY, READY, timer wrap, DMA ownership, late IRQ and UART TC/IDLE passed");
    return 0;
}
