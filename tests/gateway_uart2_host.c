#include <assert.h>
#include <stdio.h>
#include "gateway_uart2.h"
#include "stm32f10x.h"

GPIO_TypeDef gpio_a;
DMA_TypeDef dma_one;
DMA_Channel_TypeDef dma_channels[8];
USART_TypeDef usart_one;
AFIO_TypeDef afio;
static uint8_t rx[43], tx[27];

void DMA1_Channel6_IRQHandler(void);
void DMA1_Channel7_IRQHandler(void);
void USART2_IRQHandler(void);

static void arm_rx(void)
{
    DMA1->ISR = 0U;
    assert(GatewayUart2_Init() == 0);
    assert(GatewayUart2_Receive(rx, sizeof(rx)) == 0);
}

int main(void)
{
    arm_rx();
    assert(GatewayUart2_Send(tx, sizeof(tx)) == 0);
    assert(GatewayUart2_Receive(rx, sizeof(rx)) != 0);
    assert(GatewayUart2_Send(tx, sizeof(tx)) != 0);
    USART2->SR = USART_SR_IDLE;
    USART2_IRQHandler();
    assert(g_gateway_uart_rx == GW_UART_ACTIVE);
    DMA1_Channel6->CNDTR = 0U;
    DMA1->ISR = DMA_ISR_TCIF6 | DMA_ISR_TCIF7;
    DMA1_Channel6_IRQHandler();
    assert(DMA1->IFCR == DMA_IFCR_CTCIF6 && g_gateway_uart_rx == GW_UART_ACTIVE);
    DMA1_Channel7_IRQHandler();
    assert(DMA1->IFCR == DMA_IFCR_CTCIF7 && g_gateway_uart_tx == GW_UART_ACTIVE);
    USART2->SR = USART_SR_IDLE | USART_SR_TC;
    USART2_IRQHandler();
    assert(g_gateway_uart_rx == GW_UART_DONE && g_gateway_uart_tx == GW_UART_DONE);
    USART2->SR = USART_SR_RXNE;
    USART2_IRQHandler();
    assert(g_gateway_uart_error == GW_UART_EXTRA);
    assert(GatewayUart2_Receive(rx, sizeof(rx)) != 0);

    arm_rx();
    DMA1_Channel6->CNDTR = 0U;
    USART2->SR = USART_SR_IDLE;
    USART2_IRQHandler();
    assert(g_gateway_uart_rx == GW_UART_DONE);
    DMA1->ISR = DMA_ISR_TCIF6;
    DMA1_Channel6_IRQHandler();
    assert(g_gateway_uart_rx == GW_UART_DONE);

    arm_rx();
    DMA1_Channel6->CNDTR = 1U;
    USART2->SR = USART_SR_IDLE;
    USART2_IRQHandler();
    assert(g_gateway_uart_error == GW_UART_SHORT);

    arm_rx();
    DMA1_Channel6->CNDTR = 0U;
    USART2->SR = USART_SR_IDLE | USART_SR_RXNE;
    USART2_IRQHandler();
    assert(g_gateway_uart_error == GW_UART_EXTRA);

    arm_rx();
    USART2->SR = USART_SR_ORE;
    USART2_IRQHandler();
    assert(g_gateway_uart_error == GW_UART_LINE);
    DMA1->ISR = DMA_ISR_TEIF6;
    DMA1_Channel6_IRQHandler();
    assert(g_gateway_uart_error == GW_UART_LINE); /* Preserve the first error. */

    arm_rx();
    DMA1_Channel6->CNDTR = 0U;
    DMA1->ISR = DMA_ISR_TEIF6;
    USART2->SR = USART_SR_IDLE;
    USART2_IRQHandler();
    assert(g_gateway_uart_error == GW_UART_DMA && g_gateway_uart_rx != GW_UART_DONE);
    puts("Gateway USART2: channel ownership, IDLE/TC ordering, short/extra frames and first fault passed");
    return 0;
}
