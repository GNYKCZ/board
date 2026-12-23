#include "spi2_p2.h"
#include "wire.h"
#include "stm32f10x.h"
#include "gateway_config.h"
#include "timebase.h"
#include <stddef.h>

volatile Spi2Diagnostics g_spi2_p2;

static void stop_bus(void)
{
    GPIOB->BSRR = GPIO_Pin_12;
    SPI2->CR2 = 0U;
    DMA1_Channel4->CCR &= ~(uint32_t)DMA_CCR1_EN;
    DMA1_Channel5->CCR &= ~(uint32_t)DMA_CCR1_EN;
    SPI2->CR1 &= ~(uint32_t)SPI_CR1_SPE;
    DMA1->IFCR = DMA_IFCR_CGIF4 | DMA_IFCR_CGIF5;
}

void SPI2P2_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    stop_bus();
    g_spi2_p2.state = SPI2_IDLE;
    g_spi2_p2.error = SPI2_OK;
    g_spi2_p2.synchronized = 0U;
    g_spi2_p2.ready_fell = 0U;
    g_spi2_p2.needs_poll = 0U;
    g_spi2_p2.fault_sr = g_spi2_p2.fault_dma_flags = 0U;
    g_spi2_p2.fault_rx_remaining = g_spi2_p2.fault_tx_remaining = 0U;
    EXTI->PR = GW_P2_READY_EXTI;
    __set_PRIMASK(mask);
}

static void fault(enum Spi2Error error)
{
    if (g_spi2_p2.error == SPI2_OK) {
        g_spi2_p2.error = error;
        g_spi2_p2.fault_sr = SPI2->SR;
        g_spi2_p2.fault_dma_flags = DMA1->ISR;
        g_spi2_p2.fault_rx_remaining = DMA1_Channel4->CNDTR;
        g_spi2_p2.fault_tx_remaining = DMA1_Channel5->CNDTR;
    }
    g_spi2_p2.transferred = (uint16_t)(g_spi2_p2.length - DMA1_Channel4->CNDTR);
    g_spi2_p2.needs_poll = 0U;
    stop_bus();
    g_spi2_p2.state = SPI2_FAULT;
}

int SPI2P2_Init(void)
{
    GPIO_InitTypeDef pins;
    SPI_InitTypeDef spi;
    RCC_ClocksTypeDef clocks;
    const IRQn_Type irqs[] = {DMA1_Channel4_IRQn, DMA1_Channel5_IRQn, SPI2_IRQn, GW_P2_READY_IRQ};
    unsigned i;
    RCC_GetClocksFreq(&clocks);
    if (clocks.PCLK1_Frequency != 36000000U || GW_SPI2_HZ != (clocks.PCLK1_Frequency >> (LIVE52_P2_BR + 1U))) { return -1; }
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    GPIO_StructInit(&pins);
    pins.GPIO_Speed = GPIO_Speed_10MHz;
    GPIOB->BSRR = GPIO_Pin_12;
    pins.GPIO_Pin = GPIO_Pin_12; pins.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &pins);
    pins.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_15; pins.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &pins);
    pins.GPIO_Pin = GPIO_Pin_14; pins.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &pins);
    pins.GPIO_Pin = GW_P2_READY_PIN; pins.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(GPIOA, &pins);
    SPI_I2S_DeInit(SPI2);
    SPI_StructInit(&spi);
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = GW_SPI2_PRESCALER;
    SPI_Init(SPI2, &spi);
    SPI_NSSInternalSoftwareConfig(SPI2, SPI_NSSInternalSoft_Set);
    if (SPI2->CR1 != (SPI_Mode_Master | SPI_NSS_Soft | GW_SPI2_PRESCALER | SPI_CR1_SSI)) { return -1; }
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GW_P2_READY_SOURCE);
    EXTI->IMR |= GW_P2_READY_EXTI;
    EXTI->FTSR |= GW_P2_READY_EXTI;
    EXTI->RTSR |= GW_P2_READY_EXTI; /* Wake main promptly when the peer becomes ready. */
    SPI2P2_Stop();
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
    /* Prime SPI2 master clock/shift logic with NSS HIGH so first transfer has no 1-bit glitch. */
    SPI2->CR1 |= SPI_CR1_SPE;
    SPI2->DR = 0U;
    while (!(SPI2->SR & SPI_SR_TXE) || (SPI2->SR & SPI_SR_BSY)) { }
    (void)SPI2->DR;
    (void)SPI2->SR;
    SPI2->CR1 &= ~(uint32_t)SPI_CR1_SPE;
#endif
    for (i = 0U; i < sizeof(irqs) / sizeof(irqs[0]); ++i) {
        NVIC_ClearPendingIRQ(irqs[i]); NVIC_SetPriority(irqs[i], 2U); NVIC_EnableIRQ(irqs[i]);
    }
    return 0;
}

int SPI2P2_Start(const uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t now, uint32_t budget)
{
    uint32_t mask = __get_PRIMASK();
    int result = -1;
    __disable_irq();
    if ((g_spi2_p2.state == SPI2_IDLE || g_spi2_p2.state == SPI2_DONE) &&
        g_spi2_p2.error == SPI2_OK && tx != NULL && rx != NULL &&
        length != 0U && length <= WIRE_P2_TRANSFER_MAX_BYTES && budget != 0U && budget < 0x80000000UL) {
        stop_bus();
        (void)SPI2->DR; (void)SPI2->SR;
        DMA1_Channel4->CPAR = (uint32_t)(uintptr_t)&SPI2->DR;
        DMA1_Channel4->CMAR = (uint32_t)(uintptr_t)rx;
        DMA1_Channel4->CNDTR = length;
        DMA1_Channel4->CCR = DMA_CCR1_MINC | DMA_CCR1_PL_1 | DMA_CCR1_PL_0 |
                            DMA_CCR1_TCIE | DMA_CCR1_TEIE;
        DMA1_Channel5->CPAR = (uint32_t)(uintptr_t)&SPI2->DR;
        DMA1_Channel5->CMAR = (uint32_t)(uintptr_t)tx;
        DMA1_Channel5->CNDTR = length;
        DMA1_Channel5->CCR = DMA_CCR1_DIR | DMA_CCR1_MINC | DMA_CCR1_PL_1 |
                            DMA_CCR1_TCIE | DMA_CCR1_TEIE;
        g_spi2_p2.length = length;
        g_spi2_p2.transferred = 0U;
        g_spi2_p2.needs_poll = 0U;
        g_spi2_p2.started = now;
        g_spi2_p2.budget = budget;
        g_spi2_p2.ready_fell = 0U;
        EXTI->PR = GW_P2_READY_EXTI;
        if (!(GPIOA->IDR & GW_P2_READY_PIN)) { g_spi2_p2.synchronized = 1U; }
        g_spi2_p2.state = SPI2_WAIT_READY;
        result = 0;
    }
    __set_PRIMASK(mask);
    return result;
}

static void poll_locked(uint32_t now)
{
    enum Spi2State state = g_spi2_p2.state;
    if (state == SPI2_IDLE || state == SPI2_DONE || state == SPI2_FAULT) { return; }
    if (now - g_spi2_p2.started >= g_spi2_p2.budget) { fault(SPI2_TIMEOUT); return; }
    if (state == SPI2_WAIT_READY) {
        if (!(GPIOA->IDR & GW_P2_READY_PIN)) { g_spi2_p2.synchronized = 1U; }
        else if (g_spi2_p2.synchronized) {
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
            /* Drive SCK cleanly LOW (CPOL=0) via SPE=1 BEFORE asserting NSS LOW,
             * then wait 5 us setup before enabling DMA/CR2 so no spurious clock edge can occur. */
            SPI2->CR1 |= SPI_CR1_SPE;
            g_spi2_p2.state = SPI2_SELECTED;
            g_spi2_p2.needs_poll = 1U;
            GPIOB->BRR = GPIO_Pin_12;
            g_spi2_p2.selected_us = Timebase_Microseconds();
#else
            DMA1_Channel4->CCR |= DMA_CCR1_EN;
            DMA1_Channel5->CCR |= DMA_CCR1_EN;
            SPI2->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_ERRIE;
            g_spi2_p2.state = SPI2_SELECTED;
            g_spi2_p2.needs_poll = 1U;
            GPIOB->BRR = GPIO_Pin_12;
            g_spi2_p2.selected_us = Timebase_Microseconds();
#endif
        }
    } else if (state == SPI2_SELECTED) {
        if (!(GPIOA->IDR & GW_P2_READY_PIN)) { g_spi2_p2.ready_fell = 1U; }
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
        if ((uint16_t)(Timebase_Microseconds() - g_spi2_p2.selected_us) >= 5U) {
            g_spi2_p2.state = SPI2_ACTIVE;
            g_spi2_p2.needs_poll = 0U;
            DMA1_Channel4->CCR |= DMA_CCR1_EN;
            DMA1_Channel5->CCR |= DMA_CCR1_EN;
            SPI2->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_ERRIE;
        }
#else
        if ((uint16_t)(Timebase_Microseconds() - g_spi2_p2.selected_us) >= GW_SPI2_CS_SETUP_US) {
            g_spi2_p2.state = SPI2_ACTIVE;
            g_spi2_p2.needs_poll = 0U;
            SPI2->CR1 |= SPI_CR1_SPE;
        }
#endif
    } else {
        if (!(GPIOA->IDR & GW_P2_READY_PIN)) { g_spi2_p2.ready_fell = 1U; }
        if (SPI2->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_CRCERR)) { fault(SPI2_BUS_ERROR); return; }
        g_spi2_p2.needs_poll = DMA1_Channel4->CNDTR == 0U && DMA1_Channel5->CNDTR == 0U;
        if (g_spi2_p2.needs_poll &&
            (SPI2->SR & SPI_SR_TXE) && !(SPI2->SR & SPI_SR_BSY)) {
            if (!g_spi2_p2.ready_fell) { fault(SPI2_READY_ERROR); return; }
            stop_bus();
            g_spi2_p2.transferred = g_spi2_p2.length;
            g_spi2_p2.state = SPI2_DONE;
            g_spi2_p2.needs_poll = 0U;
        }
    }
}

void SPI2P2_Poll(uint32_t now)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    poll_locked(now);
    __set_PRIMASK(mask);
}

static void dma_irq(unsigned rx)
{
    uint32_t error = rx ? DMA_ISR_TEIF4 : DMA_ISR_TEIF5;
    uint32_t flags = DMA1->ISR;
    if ((flags & error) && g_spi2_p2.state >= SPI2_WAIT_READY && g_spi2_p2.state <= SPI2_ACTIVE) {
        fault(SPI2_DMA_ERROR);
    } else {
        uint32_t specific = rx ? (DMA_IFCR_CTCIF4 | DMA_IFCR_CHTIF4 | DMA_IFCR_CTEIF4) :
                                 (DMA_IFCR_CTCIF5 | DMA_IFCR_CHTIF5 | DMA_IFCR_CTEIF5);
        DMA1->IFCR = flags & specific;
        if (g_spi2_p2.state == SPI2_ACTIVE && (flags & (rx ? DMA_ISR_TCIF4 : DMA_ISR_TCIF5))) {
            g_spi2_p2.needs_poll = 1U;
        }
    }
}
void SPI2P2_RxIRQ(void) { dma_irq(1U); }
void SPI2P2_TxIRQ(void) { dma_irq(0U); }
void SPI2P2_ErrorIRQ(void)
{
    if (g_spi2_p2.state >= SPI2_WAIT_READY && g_spi2_p2.state <= SPI2_ACTIVE &&
        (SPI2->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_CRCERR))) { fault(SPI2_BUS_ERROR); }
}
void SPI2P2_ReadyIRQ(void)
{
    if (EXTI->PR & GW_P2_READY_EXTI) {
        EXTI->PR = GW_P2_READY_EXTI;
        if (!(GPIOA->IDR & GW_P2_READY_PIN)) {
            if (g_spi2_p2.state == SPI2_SELECTED || g_spi2_p2.state == SPI2_ACTIVE) { g_spi2_p2.ready_fell = 1U; }
            else { g_spi2_p2.synchronized = 1U; }
        }
    }
}
