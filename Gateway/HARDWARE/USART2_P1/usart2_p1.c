#include "usart2_p1.h"
#include "stm32f10x.h"
#include "gateway_config.h"

volatile enum GatewayUartState g_gateway_uart_rx, g_gateway_uart_tx;
volatile enum GatewayUartError g_gateway_uart_error;
volatile uint32_t g_gateway_uart_fault[4];
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
volatile uint16_t g_gateway_uart_rx_received;
#endif
static uint16_t rx_length;

static void stop_dma(DMA_Channel_TypeDef *channel)
{
    channel->CCR &= ~(uint32_t)DMA_CCR1_EN;
}

void GatewayUart2_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    USART2->CR1 = 0U;
    USART2->CR3 = 0U;
    stop_dma(DMA1_Channel6);
    stop_dma(DMA1_Channel7);
    DMA1->IFCR = DMA_IFCR_CGIF6 | DMA_IFCR_CGIF7;
    __set_PRIMASK(mask);
}

static void fault(enum GatewayUartError error)
{
    if (g_gateway_uart_error == GW_UART_OK) {
        g_gateway_uart_error = error;
        g_gateway_uart_fault[0] = USART2->SR;
        g_gateway_uart_fault[1] = DMA1->ISR;
        g_gateway_uart_fault[2] = DMA1_Channel6->CNDTR;
        g_gateway_uart_fault[3] = DMA1_Channel7->CNDTR;
    }
    GatewayUart2_Stop();
}

int GatewayUart2_Init(void)
{
    GPIO_InitTypeDef pin;
    USART_InitTypeDef uart;
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);
    if (clocks.PCLK1_Frequency != 36000000U) { return -1; }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    if ((AFIO->MAPR & AFIO_MAPR_USART2_REMAP) != 0U) { return -1; }
    GatewayUart2_Stop();
    GPIO_StructInit(&pin);
    pin.GPIO_Speed = GPIO_Speed_10MHz;
    pin.GPIO_Pin = GPIO_Pin_2;
    pin.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &pin);
    pin.GPIO_Pin = GPIO_Pin_3;
    pin.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &pin);
    USART_DeInit(USART2);
    USART_StructInit(&uart);
    uart.USART_BaudRate = GW_USART2_BAUD;
    USART_Init(USART2, &uart);
    if (USART2->BRR != clocks.PCLK1_Frequency / GW_USART2_BAUD) { return -1; }

    g_gateway_uart_rx = g_gateway_uart_tx = GW_UART_IDLE;
    g_gateway_uart_error = GW_UART_OK;
    g_gateway_uart_fault[0] = g_gateway_uart_fault[1] = 0U;
    g_gateway_uart_fault[2] = g_gateway_uart_fault[3] = 0U;
    NVIC_ClearPendingIRQ(DMA1_Channel6_IRQn);
    NVIC_ClearPendingIRQ(DMA1_Channel7_IRQn);
    NVIC_ClearPendingIRQ(USART2_IRQn);
    NVIC_SetPriority(DMA1_Channel6_IRQn, 2U);
    NVIC_SetPriority(DMA1_Channel7_IRQn, 2U);
    NVIC_SetPriority(USART2_IRQn, 2U);
    NVIC_EnableIRQ(DMA1_Channel6_IRQn);
    NVIC_EnableIRQ(DMA1_Channel7_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);
    USART2->CR3 = USART_CR3_EIE;
    USART2->CR1 |= USART_CR1_UE | USART_CR1_RXNEIE;
    return 0;
}

int GatewayUart2_Receive(uint8_t *data, uint16_t length)
{
    uint32_t mask = __get_PRIMASK();
    int result = -1;
    __disable_irq();
    if (data != 0 && length != 0U && g_gateway_uart_error == GW_UART_OK &&
        g_gateway_uart_rx != GW_UART_ACTIVE) {
        uint32_t sr = USART2->SR;
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) { fault(GW_UART_LINE); }
        else if (sr & USART_SR_RXNE) { fault(GW_UART_EXTRA); }
        else {
            if (sr & USART_SR_IDLE) { (void)USART2->DR; }
            stop_dma(DMA1_Channel6);
            DMA1->IFCR = DMA_IFCR_CGIF6;
            DMA1_Channel6->CPAR = (uint32_t)(uintptr_t)&USART2->DR;
            DMA1_Channel6->CMAR = (uint32_t)(uintptr_t)data;
            DMA1_Channel6->CNDTR = length;
            rx_length = length;
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
            g_gateway_uart_rx_received = 0U;
#endif
            g_gateway_uart_rx = GW_UART_ACTIVE;
            USART2->CR1 &= ~(uint32_t)USART_CR1_RXNEIE;
            DMA1_Channel6->CCR = DMA_CCR1_MINC | DMA_CCR1_PL_1 | DMA_CCR1_TEIE |
                                 DMA_CCR1_TCIE | DMA_CCR1_EN;
            USART2->CR3 |= USART_CR3_DMAR;
            USART2->CR1 |= USART_CR1_IDLEIE;
            result = 0;
        }
    }
    __set_PRIMASK(mask);
    return result;
}

int GatewayUart2_Send(const uint8_t *data, uint16_t length)
{
    uint32_t mask = __get_PRIMASK();
    int result = -1;
    __disable_irq();
    if (data != 0 && length != 0U && g_gateway_uart_error == GW_UART_OK &&
        g_gateway_uart_tx != GW_UART_ACTIVE) {
        DMA1->IFCR = DMA_IFCR_CGIF7;
        DMA1_Channel7->CPAR = (uint32_t)(uintptr_t)&USART2->DR;
        DMA1_Channel7->CMAR = (uint32_t)(uintptr_t)data;
        DMA1_Channel7->CNDTR = length;
        USART_ClearFlag(USART2, USART_FLAG_TC);
        g_gateway_uart_tx = GW_UART_ACTIVE;
        DMA1_Channel7->CCR = DMA_CCR1_DIR | DMA_CCR1_MINC | DMA_CCR1_PL_1 |
                             DMA_CCR1_TEIE | DMA_CCR1_TCIE | DMA_CCR1_EN;
        USART2->CR3 |= USART_CR3_DMAT;
        result = 0;
    }
    __set_PRIMASK(mask);
    return result;
}

void GatewayUart2_RxIRQ(void)
{
    uint32_t flags = DMA1->ISR;
    if (flags & DMA_ISR_TEIF6) { fault(GW_UART_DMA); return; }
    DMA1->IFCR = flags & (DMA_IFCR_CTCIF6 | DMA_IFCR_CHTIF6 | DMA_IFCR_CTEIF6);
    if ((flags & DMA_ISR_TCIF6) && g_gateway_uart_rx == GW_UART_ACTIVE) {
        stop_dma(DMA1_Channel6);
        USART2->CR3 &= ~(uint32_t)USART_CR3_DMAR;
        USART2->CR1 |= USART_CR1_RXNEIE;
    }
}

void GatewayUart2_TxIRQ(void)
{
    uint32_t flags = DMA1->ISR;
    if (flags & DMA_ISR_TEIF7) { fault(GW_UART_DMA); return; }
    DMA1->IFCR = flags & (DMA_IFCR_CTCIF7 | DMA_IFCR_CHTIF7 | DMA_IFCR_CTEIF7);
    if ((flags & DMA_ISR_TCIF7) && g_gateway_uart_tx == GW_UART_ACTIVE) {
        stop_dma(DMA1_Channel7);
        USART2->CR3 &= ~(uint32_t)USART_CR3_DMAT;
        USART2->CR1 |= USART_CR1_TCIE;
    }
}

void GatewayUart2_USARTIRQ(void)
{
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        fault(GW_UART_LINE);
        (void)USART2->DR;
        return;
    }
    if ((sr & USART_SR_RXNE) && ((USART2->CR1 & USART_CR1_RXNEIE) ||
                                 DMA1_Channel6->CNDTR == 0U)) {
        fault(GW_UART_EXTRA);
        (void)USART2->DR;
        return;
    }
    if ((sr & USART_SR_IDLE) && (USART2->CR1 & USART_CR1_IDLEIE)) {
        uint16_t remaining = (uint16_t)DMA1_Channel6->CNDTR;
        /* A new DMA byte can arrive as IDLE is serviced. If the USART now has
         * unread data, leave DR to DMA and re-enter on the pending IDLE. */
        if (sr & USART_SR_RXNE) { return; }
        (void)USART2->DR;
        if (DMA1->ISR & DMA_ISR_TEIF6) { fault(GW_UART_DMA); return; }
        if (remaining == 0U) {
            stop_dma(DMA1_Channel6);
            USART2->CR3 &= ~(uint32_t)USART_CR3_DMAR;
            USART2->CR1 = (USART2->CR1 & ~(uint32_t)USART_CR1_IDLEIE) | USART_CR1_RXNEIE;
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
            g_gateway_uart_rx_received = rx_length;
#endif
            g_gateway_uart_rx = GW_UART_DONE;
        } else if (remaining < rx_length) {
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
            uint16_t got = (uint16_t)(rx_length - remaining);
            if (got == 10U) {
                stop_dma(DMA1_Channel6);
                USART2->CR3 &= ~(uint32_t)USART_CR3_DMAR;
                USART2->CR1 = (USART2->CR1 & ~(uint32_t)USART_CR1_IDLEIE) | USART_CR1_RXNEIE;
                g_gateway_uart_rx_received = got;
                g_gateway_uart_rx = GW_UART_DONE;
            } else { fault(GW_UART_SHORT); return; }
#else
            fault(GW_UART_SHORT); return;
#endif
        }
    }
    if ((sr & USART_SR_TC) && (USART2->CR1 & USART_CR1_TCIE)) {
        USART2->CR1 &= ~(uint32_t)USART_CR1_TCIE;
        g_gateway_uart_tx = GW_UART_DONE;
    }
}
