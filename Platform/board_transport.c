#include "board_transport.h"
#include "../Common/wire.h"
#include "stm32f10x_exti.h"
#include <string.h>

volatile TransportLane g_transport[TRANSPORT_LANES];
static volatile uint8_t spi_selected, spi_ended;
#if BOARD_ROLE_P1
static volatile uint8_t ready_fell;
#endif
#if !BOARD_ROLE_P1 && !BOARD_GATEWAY_LINK
static volatile uint16_t i2c_sent;
static volatile uint8_t i2c_nack;
#endif

static void dma_stop(DMA_Channel_TypeDef *dma) { dma->CCR &= ~(uint32_t)DMA_CCR1_EN; }

static void dma_arm(DMA_Channel_TypeDef *dma, unsigned channel, uint8_t *buffer, uint16_t length)
{
    dma_stop(dma);
    DMA1->IFCR = 14UL << (4U * (channel - 1U));
    dma->CMAR = (uint32_t)buffer;
    dma->CNDTR = length;
    dma->CCR |= DMA_CCR1_TEIE | DMA_CCR1_TCIE;
    dma->CCR |= DMA_CCR1_EN;
}

void Transport_Stop(void)
{
    unsigned i;
    dma_stop(DMA1_Channel2); dma_stop(DMA1_Channel3);
    SPI1->CR2 = 0U;
    SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE;
#if BOARD_ROLE_P1
    GPIOA->BSRR = GPIO_Pin_15;
#if !BOARD_GATEWAY_LINK
    dma_stop(DMA1_Channel4); dma_stop(DMA1_Channel5);
    USART1->CR3 = 0U;
    USART1->CR1 &= ~(uint32_t)(USART_CR1_UE | USART_CR1_IDLEIE | USART_CR1_TCIE | USART_CR1_RXNEIE);
#endif
#else
    GPIOB->BRR = GPIO_Pin_0;
#if !BOARD_GATEWAY_LINK
    dma_stop(DMA1_Channel6); dma_stop(DMA1_Channel7);
    I2C1->CR2 &= ~(uint32_t)(I2C_CR2_DMAEN | I2C_CR2_ITEVTEN | I2C_CR2_ITERREN | I2C_CR2_ITBUFEN);
    I2C1->CR1 &= ~(uint32_t)I2C_CR1_ACK;
#endif
#endif
    for (i = 0U; i < TRANSPORT_LANES; ++i) {
        if (g_transport[i].state == TRANSPORT_ARMED || g_transport[i].state == TRANSPORT_ACTIVE) {
            g_transport[i].error = TRANSPORT_ERROR_ORDER;
            g_transport[i].state = TRANSPORT_FAULT;
        }
    }
}

int Transport_Quiescent(void)
{
    unsigned i;
    for (i = 0U; i < TRANSPORT_LANES; ++i) {
        if (g_transport[i].state == TRANSPORT_ARMED || g_transport[i].state == TRANSPORT_ACTIVE) { return 0; }
    }
    return 1;
}

static void fault(unsigned lane, unsigned error)
{
    Transport_Stop();
    g_transport[lane].error = error;
    g_transport[lane].state = TRANSPORT_FAULT;
}

static int arm(unsigned lane, uint16_t length, size_t capacity, uint32_t timeout_ms)
{
    unsigned i;
    for (i = 0U; i < TRANSPORT_LANES; ++i) {
        if (g_transport[i].state == TRANSPORT_FAULT) { return -1; }
    }
    if (g_transport[lane].state != TRANSPORT_IDLE || length == 0U || length > capacity ||
        timeout_ms == 0U || timeout_ms >= 0x80000000UL) { return -1; }
    g_transport[lane].expected = length;
    g_transport[lane].timeout_ms = timeout_ms;
    g_transport[lane].started_ms = g_board.systick_ms;
    g_transport[lane].transferred = 0U;
    g_transport[lane].error = 0U;
    g_transport[lane].state = TRANSPORT_ARMED;
    return 0;
}

static void irq_enable(IRQn_Type irq, uint32_t priority)
{
    NVIC_ClearPendingIRQ(irq);
    NVIC_SetPriority(irq, priority);
    NVIC_EnableIRQ(irq);
}

void Transport_Init(void)
{
    Transport_Stop();
#if BOARD_ROLE_P1 && defined(LIVE52_R3_V45) && LIVE52_R3_V45
    /* Prime SPI1 master clock/shift logic with PA15 CS HIGH so first frame has no 1-bit shift. */
    GPIOA->BSRR = GPIO_Pin_15;
    SPI1->CR1 |= SPI_CR1_SPE;
    SPI1->DR = 0U;
    while (!(SPI1->SR & SPI_SR_TXE) || (SPI1->SR & SPI_SR_BSY)) { }
    (void)SPI1->DR;
    (void)SPI1->SR;
    SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE;
#endif
    memset((void *)g_transport, 0, sizeof(g_transport));
    spi_selected = spi_ended = 0U;
    irq_enable(DMA1_Channel2_IRQn, 3U);
    irq_enable(DMA1_Channel3_IRQn, 3U);
    irq_enable(SPI1_IRQn, 3U);
#if BOARD_ROLE_P1
    ready_fell = 0U;
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource0);
    EXTI->IMR |= EXTI_Line0;
    EXTI->FTSR |= EXTI_Line0;
    EXTI->PR = EXTI_Line0;
    irq_enable(EXTI0_IRQn, 2U);
#if BOARD_GATEWAY_LINK
    EXTI->RTSR |= EXTI_Line0;
#else
    irq_enable(DMA1_Channel4_IRQn, 3U);
    irq_enable(DMA1_Channel5_IRQn, 3U);
    irq_enable(USART1_IRQn, 3U);
    USART1->CR1 |= USART_CR1_UE;
#endif
#else
#if !BOARD_GATEWAY_LINK
    irq_enable(DMA1_Channel6_IRQn, 2U);
    irq_enable(DMA1_Channel7_IRQn, 2U);
    irq_enable(I2C1_EV_IRQn, 1U);
    irq_enable(I2C1_ER_IRQn, 1U);
#endif
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource15);
    EXTI->IMR |= EXTI_Line15;
    EXTI->RTSR |= EXTI_Line15;
    EXTI->FTSR |= EXTI_Line15;
    EXTI->PR = EXTI_Line15;
    irq_enable(EXTI15_10_IRQn, 2U);
#if !BOARD_GATEWAY_LINK
    i2c_sent = 0U; i2c_nack = 0U;
#endif
#endif
}

int Transport_SPI_Arm(uint16_t length, uint32_t timeout_ms)
{
    if (arm(TRANSPORT_SPI, length, sizeof(g_spi_rx), timeout_ms) != 0) { return -1; }
    if ((GPIOA->IDR & GPIO_Pin_15) == 0U) { fault(TRANSPORT_SPI, TRANSPORT_ERROR_ORDER); return -1; }
    spi_selected = spi_ended = 0U;
#if BOARD_ROLE_P1
    ready_fell = 0U;
    EXTI->PR = EXTI_Line0;
#endif
    SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE;
    (void)SPI1->DR; (void)SPI1->SR;
    dma_arm(DMA1_Channel2, 2U, g_spi_rx, length);
    dma_arm(DMA1_Channel3, 3U, g_spi_tx, length);
#if BOARD_ROLE_P1 && defined(LIVE52_R3_V45) && LIVE52_R3_V45
    /* Drive SCK cleanly LOW (CPOL=0) via SPE=1 while PA15 CS is HIGH; enable CR2 only after CS falls. */
    SPI1->CR2 = 0U;
    SPI1->CR1 |= SPI_CR1_SPE;
#else
    SPI1->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_ERRIE;
#if !BOARD_ROLE_P1
    SPI1->CR1 |= SPI_CR1_SPE;
    GPIOB->BSRR = GPIO_Pin_0;
#endif
#endif
    return 0;
}

int Transport_ClientReceive(uint16_t length, uint32_t timeout_ms)
{
#if BOARD_GATEWAY_LINK
    (void)length; (void)timeout_ms;
    return -1; /* New business ports have distinct owners; never touch their DMA here. */
#else
#if !BOARD_ROLE_P1
    if (g_transport[TRANSPORT_CLIENT_TX].state != TRANSPORT_IDLE || length != sizeof(g_client_rx)) { return -1; }
#endif
    if (arm(TRANSPORT_CLIENT_RX, length, sizeof(g_client_rx), timeout_ms) != 0) { return -1; }
#if BOARD_ROLE_P1
    USART1->CR1 &= ~(uint32_t)USART_CR1_RXNEIE;
    if (USART1->SR & USART_SR_RXNE) { fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_LENGTH); return -1; }
    (void)USART1->SR; (void)USART1->DR;
    dma_arm(DMA1_Channel5, 5U, g_client_rx, length);
    USART1->CR3 |= USART_CR3_DMAR | USART_CR3_EIE;
    USART1->CR1 |= USART_CR1_UE | USART_CR1_IDLEIE;
#else
    if (I2C1->SR2 & I2C_SR2_BUSY) { fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_BUS); return -1; }
    dma_arm(DMA1_Channel7, 7U, g_client_rx, length);
    I2C1->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
    I2C1->CR1 |= I2C_CR1_ACK;
#endif
    return 0;
#endif
}

int Transport_ClientSend(uint16_t length, uint32_t timeout_ms)
{
#if BOARD_GATEWAY_LINK
    (void)length; (void)timeout_ms;
    return -1;
#else
#if !BOARD_ROLE_P1
    if (g_transport[TRANSPORT_CLIENT_RX].state != TRANSPORT_IDLE) { return -1; }
#endif
    if (arm(TRANSPORT_CLIENT_TX, length, sizeof(g_client_tx), timeout_ms) != 0) { return -1; }
#if BOARD_ROLE_P1
    USART1->SR &= ~(uint32_t)USART_SR_TC;
    dma_arm(DMA1_Channel4, 4U, g_client_tx, length);
    USART1->CR3 |= USART_CR3_DMAT;
    USART1->CR1 |= USART_CR1_TCIE;
    g_transport[TRANSPORT_CLIENT_TX].state = TRANSPORT_ACTIVE;
#else
    if (I2C1->SR2 & I2C_SR2_BUSY) { fault(TRANSPORT_CLIENT_TX, TRANSPORT_ERROR_BUS); return -1; }
    i2c_sent = 0U; i2c_nack = 0U;
    I2C1->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
    I2C1->CR1 |= I2C_CR1_ACK;
#endif
    return 0;
#endif
}

int Transport_Release(unsigned lane)
{
    if (lane >= TRANSPORT_LANES || g_transport[lane].state != TRANSPORT_DONE) { return -1; }
    g_transport[lane].state = TRANSPORT_IDLE;
    return 0;
}

void Transport_DMA_IRQHandler(unsigned channel)
{
    uint32_t flags;
    unsigned lane = TRANSPORT_SPI;
#if BOARD_GATEWAY_LINK
    if (channel!=2U && channel!=3U) { return; }
#endif
    flags = (DMA1->ISR >> (4U * (channel - 1U))) & 15U;
    if (channel >= 4U) {
#if BOARD_ROLE_P1
        lane = channel == 4U ? TRANSPORT_CLIENT_TX : TRANSPORT_CLIENT_RX;
#else
        lane = channel == 6U ? TRANSPORT_CLIENT_TX : TRANSPORT_CLIENT_RX;
#endif
    }
    DMA1->IFCR = (flags & 14UL) << (4U * (channel - 1U));
    if (flags & 8U) { fault(lane, TRANSPORT_ERROR_DMA); return; }
#if !BOARD_GATEWAY_LINK
#if BOARD_ROLE_P1
    if (channel == 5U && (flags & 2U) && g_transport[lane].state == TRANSPORT_ARMED) {
        dma_stop(DMA1_Channel5);
        USART1->CR3 &= ~(uint32_t)USART_CR3_DMAR;
        USART1->CR1 &= ~(uint32_t)USART_CR1_IDLEIE;
        USART1->CR1 |= USART_CR1_RXNEIE; /* Any byte beyond the exact frame is an error. */
        g_transport[lane].transferred = g_transport[lane].expected;
        g_transport[lane].state = TRANSPORT_DONE;
    }
#else
    if (channel == 6U && (flags & 2U)) {
        dma_stop(DMA1_Channel6);
        I2C1->CR2 &= ~(uint32_t)I2C_CR2_DMAEN;
        if (g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_ACTIVE && !i2c_nack) {
            I2C1->CR2 |= I2C_CR2_ITEVTEN;
        }
    }
    if (channel == 7U && (flags & 2U)) { fault(lane, TRANSPORT_ERROR_LENGTH); }
#endif
#endif
}

void Transport_SPI_IRQHandler(void)
{
    if (SPI1->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_CRCERR)) { fault(TRANSPORT_SPI, TRANSPORT_ERROR_BUS); }
}

void Transport_CS_IRQHandler(void)
{
#if !BOARD_ROLE_P1
    if ((EXTI->PR & EXTI_Line15) == 0U) { return; }
    EXTI->PR = EXTI_Line15;
    if ((GPIOA->IDR & GPIO_Pin_15) == 0U) {
        if (g_transport[TRANSPORT_SPI].state != TRANSPORT_ARMED) { fault(TRANSPORT_SPI, TRANSPORT_ERROR_ORDER); return; }
        spi_selected = 1U;
        g_transport[TRANSPORT_SPI].state = TRANSPORT_ACTIVE;
    } else if (spi_selected && g_transport[TRANSPORT_SPI].state == TRANSPORT_ACTIVE) {
        GPIOB->BRR = GPIO_Pin_0;
        spi_ended = 1U;
    } else { fault(TRANSPORT_SPI, TRANSPORT_ERROR_ORDER); }
#endif
}

void Transport_Ready_IRQHandler(void)
{
#if BOARD_ROLE_P1
    if (EXTI->PR & EXTI_Line0) {
        EXTI->PR = EXTI_Line0;
        if (g_transport[TRANSPORT_SPI].state == TRANSPORT_ACTIVE
#if BOARD_GATEWAY_LINK
            && !(GPIOB->IDR & GPIO_Pin_0)
#endif
        ) { ready_fell = 1U; }
    }
#endif
}

void Transport_USART_IRQHandler(void)
{
#if BOARD_ROLE_P1 && !BOARD_GATEWAY_LINK
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        (void)USART1->DR;
        fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_BUS); return;
    }
    if ((sr & USART_SR_RXNE) && g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_DONE) {
        (void)USART1->DR;
        fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_LENGTH); return;
    }
    if (sr & USART_SR_IDLE) {
        uint32_t remaining;
        /* Freeze DMA before the SR/DR clear sequence so one byte has one owner. */
        dma_stop(DMA1_Channel5);
        remaining = DMA1_Channel5->CNDTR;
        if (USART1->SR & USART_SR_RXNE) {
            (void)USART1->DR;
            fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_LENGTH); return;
        }
        (void)USART1->SR; (void)USART1->DR;
        if (g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_ARMED && remaining != 0U &&
            remaining != g_transport[TRANSPORT_CLIENT_RX].expected) {
            fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_LENGTH); return;
        }
        if (g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_ARMED && remaining != 0U) {
            DMA1_Channel5->CCR |= DMA_CCR1_EN;
        }
    }
    if ((sr & USART_SR_TC) && g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_ACTIVE &&
        DMA1_Channel4->CNDTR == 0U) {
        dma_stop(DMA1_Channel4);
        USART1->CR1 &= ~(uint32_t)USART_CR1_TCIE;
        USART1->CR3 &= ~(uint32_t)USART_CR3_DMAT;
        g_transport[TRANSPORT_CLIENT_TX].transferred = g_transport[TRANSPORT_CLIENT_TX].expected;
        g_transport[TRANSPORT_CLIENT_TX].state = TRANSPORT_DONE;
    }
#endif
}

#if !BOARD_ROLE_P1 && !BOARD_GATEWAY_LINK
static void i2c_send_chunk(void)
{
    uint16_t count = 1U;
    /* Leave the final two bytes out of the pipelined DMA block. Once that
     * block drains at BTF, each tail byte is sent only after its predecessor
     * was ACKed. An early NACK cannot masquerade as a full result read. */
    if (i2c_sent == 0U && g_transport[TRANSPORT_CLIENT_TX].expected > 2U) {
        count = (uint16_t)(g_transport[TRANSPORT_CLIENT_TX].expected - 2U);
    }
    I2C1->CR2 &= ~(uint32_t)I2C_CR2_ITEVTEN;
    dma_arm(DMA1_Channel6, 6U, g_client_tx + i2c_sent, count);
    i2c_sent = (uint16_t)(i2c_sent + count);
    I2C1->CR2 |= I2C_CR2_DMAEN;
}
#endif

void Transport_I2C_Event_IRQHandler(void)
{
#if !BOARD_ROLE_P1 && !BOARD_GATEWAY_LINK
    uint32_t sr = I2C1->SR1;
    if (sr & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR)) {
        Transport_I2C_Error_IRQHandler();
        return;
    }
    if (sr & I2C_SR1_ADDR) {
        uint32_t direction = I2C1->SR2 & I2C_SR2_TRA; /* clears ADDR after SR1 */
        unsigned lane = direction ? TRANSPORT_CLIENT_TX : TRANSPORT_CLIENT_RX;
        if (g_transport[lane].state != TRANSPORT_ARMED) { fault(lane, TRANSPORT_ERROR_ORDER); return; }
        g_transport[lane].state = TRANSPORT_ACTIVE;
        if (direction) { i2c_send_chunk(); }
        else { I2C1->CR2 |= I2C_CR2_DMAEN; }
    }
    if ((sr & I2C_SR1_BTF) && !(I2C1->CR2 & I2C_CR2_DMAEN) &&
        g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_ACTIVE && !i2c_nack) {
        if (i2c_sent >= g_transport[TRANSPORT_CLIENT_TX].expected) {
            fault(TRANSPORT_CLIENT_TX, TRANSPORT_ERROR_LENGTH); return;
        }
        i2c_send_chunk();
    }
    if (sr & I2C_SR1_STOPF) {
        I2C1->CR1 = I2C1->CR1 & ~(uint32_t)I2C_CR1_ACK; /* SR1 read then CR1 write */
        if (g_transport[TRANSPORT_CLIENT_RX].state == TRANSPORT_ACTIVE) {
            uint32_t received;
            I2C1->CR2 &= ~(uint32_t)I2C_CR2_DMAEN;
            dma_stop(DMA1_Channel7);
            received = g_transport[TRANSPORT_CLIENT_RX].expected - DMA1_Channel7->CNDTR;
            if (I2C1->SR1 & I2C_SR1_RXNE) {
                if (received >= sizeof(g_client_rx)) { fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_LENGTH); return; }
                g_client_rx[received++] = (uint8_t)I2C1->DR;
            }
            if (received < WIRE_P2_COMPACT_OVERHEAD || received > WIRE_P2_COMPACT_MAX_BYTES) { fault(TRANSPORT_CLIENT_RX, TRANSPORT_ERROR_LENGTH); return; }
            g_transport[TRANSPORT_CLIENT_RX].transferred = received;
            g_transport[TRANSPORT_CLIENT_RX].state = TRANSPORT_DONE;
        }
    }
#endif
}

void Transport_I2C_Error_IRQHandler(void)
{
#if !BOARD_ROLE_P1 && !BOARD_GATEWAY_LINK
    uint32_t sr = I2C1->SR1;
    unsigned lane = g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_ACTIVE ? TRANSPORT_CLIENT_TX : TRANSPORT_CLIENT_RX;
    I2C1->SR1 = (uint16_t)~(sr & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR));
    if (sr & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)) { fault(lane, TRANSPORT_ERROR_BUS); return; }
    if (sr & I2C_SR1_AF) {
        I2C1->CR1 &= ~(uint32_t)I2C_CR1_ACK;
        I2C1->CR2 &= ~(uint32_t)I2C_CR2_DMAEN;
        dma_stop(DMA1_Channel6);
        if (lane != TRANSPORT_CLIENT_TX || i2c_sent != g_transport[lane].expected || DMA1_Channel6->CNDTR != 0U) {
            fault(lane, TRANSPORT_ERROR_LENGTH); return;
        }
        i2c_nack = 1U; /* Poll additionally waits for BUSY to clear. */
    }
#endif
}

static void poll_transport(void)
{
    unsigned i;
    if (g_transport[TRANSPORT_SPI].state == TRANSPORT_ARMED) {
#if BOARD_ROLE_P1
        if (GPIOB->IDR & GPIO_Pin_0) {
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
            volatile unsigned setup_n;
            GPIOA->BRR = GPIO_Pin_15;
            for (setup_n = 0U; setup_n < 16U; ++setup_n) { __NOP(); }
            SPI1->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_ERRIE;
            g_transport[TRANSPORT_SPI].state = TRANSPORT_ACTIVE;
#else
            GPIOA->BRR = GPIO_Pin_15;
            SPI1->CR1 |= SPI_CR1_SPE;
            g_transport[TRANSPORT_SPI].state = TRANSPORT_ACTIVE;
#endif
        }
#endif
    }
    if (g_transport[TRANSPORT_SPI].state == TRANSPORT_ACTIVE) {
        int complete = DMA1_Channel2->CNDTR == 0U && DMA1_Channel3->CNDTR == 0U;
#if BOARD_ROLE_P1
        int ended;
        if (!spi_ended && complete && (SPI1->SR & SPI_SR_TXE) && !(SPI1->SR & SPI_SR_BSY)) {
            GPIOA->BSRR = GPIO_Pin_15;
            SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE;
            spi_ended = 1U;
        }
        ended = spi_ended && (ready_fell || !(GPIOB->IDR & GPIO_Pin_0));
#else
        int ended = spi_ended != 0U;
#endif
        if (ended) {
            if (!complete || (SPI1->SR & SPI_SR_OVR)) { fault(TRANSPORT_SPI, TRANSPORT_ERROR_LENGTH); return; }
            dma_stop(DMA1_Channel2); dma_stop(DMA1_Channel3);
            SPI1->CR2 = 0U;
            SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE;
#if BOARD_ROLE_P1
            GPIOA->BSRR = GPIO_Pin_15;
#endif
            g_transport[TRANSPORT_SPI].transferred = g_transport[TRANSPORT_SPI].expected;
            g_transport[TRANSPORT_SPI].state = TRANSPORT_DONE;
        }
    }
#if !BOARD_ROLE_P1 && !BOARD_GATEWAY_LINK
    if (g_transport[TRANSPORT_CLIENT_TX].state == TRANSPORT_ACTIVE && i2c_nack && !(I2C1->SR2 & I2C_SR2_BUSY)) {
        g_transport[TRANSPORT_CLIENT_TX].transferred = i2c_sent;
        g_transport[TRANSPORT_CLIENT_TX].state = TRANSPORT_DONE;
    }
#endif
    for (i = 0U; i < TRANSPORT_LANES; ++i) {
        if ((g_transport[i].state == TRANSPORT_ARMED || g_transport[i].state == TRANSPORT_ACTIVE) &&
            (uint32_t)(g_board.systick_ms - g_transport[i].started_ms) >= g_transport[i].timeout_ms) {
            fault(i, TRANSPORT_ERROR_TIMEOUT); return;
        }
    }
}

void Transport_Poll(void)
{
#if BOARD_GATEWAY_LINK
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    poll_transport();
    __set_PRIMASK(mask);
#else
    poll_transport();
#endif
}
