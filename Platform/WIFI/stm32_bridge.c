#include "stm32_bridge.h"
#include "stm32f10x.h"
#ifdef BRIDGE_REGISTER_MODEL
#include "bridge_register_model.h"
#endif

/* STM32F103 GPIO configuration nibbles, from MODE/CNF in RM0008. */
enum { GPIO_FLOATING = 4, GPIO_PULL = 8, GPIO_OUT_10MHZ = 1, GPIO_AF_10MHZ = 9 };
enum { DMA_ENABLE = 1U, DMA_MEMORY_INC = 1U << 7, DMA_TO_DEVICE = 1U << 4,
       DMA_PRIORITY_HIGH = 2U << 12 };
enum BridgePhase { BRIDGE_CLOCKING, BRIDGE_WAIT_CS_SETUP };

typedef struct {
    SPI_TypeDef *spi;
    DMA_Channel_TypeDef *rx_dma, *tx_dma;
    GPIO_TypeDef *cs_port, *ready_port;
    unsigned cs_pin, ready_pin, rx_channel;
    enum BridgePhase phase;
    unsigned need_ready_fall;
    uint16_t started, selected, timeout;
    enum BridgeState state;
} BridgeSPI;

#if WIFI_IRQ
static volatile BridgeSPI link;
/* The foreground publishes exactly one CRC-complete cell. Only READY can
 * consume it. A slow/offline slave does not start the transfer timeout. */
static struct {
    const uint8_t *tx;
    uint8_t *rx;
    size_t length;
    uint16_t timeout;
    volatile unsigned pending;
} grant;

static void clock_if_due(void)
{
    if (link.state==BRIDGE_BUSY && link.phase==BRIDGE_WAIT_CS_SETUP &&
        (uint16_t)(TIM2->CNT-link.selected)>=3U) {
        TIM2->DIER &= ~TIM_DIER_CC1IE;
        link.phase=BRIDGE_CLOCKING;
        link.spi->CR2=SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN;
    }
}

void TIM2_IRQHandler(void)
{
    if (TIM2->SR & TIM_SR_CC1IF) {
        TIM2->SR=(uint16_t)~TIM_SR_CC1IF;
        clock_if_due();
    }
}
#else
static BridgeSPI link;
#endif
#if WIFI_PIPELINE
static volatile unsigned ready_event, dma_event;
static void enable_irq(IRQn_Type irq)
{
    NVIC_ClearPendingIRQ(irq);
    NVIC_SetPriority(irq,6U);
    NVIC_EnableIRQ(irq);
}
#endif

static void configure_pin(GPIO_TypeDef *port, unsigned pin, unsigned mode)
{
    volatile uint32_t *config = pin < 8U ? &port->CRL : &port->CRH;
    unsigned shift = (pin & 7U) * 4U;
    *config = (*config & ~(15U << shift)) | (mode << shift);
}

static unsigned dma_shift(void) { return 4U * (link.rx_channel - 1U); }
static uint32_t ready_mask(void) { return 1U << link.ready_pin; }

static void clear_ready_fall(void)
{
#ifdef BRIDGE_REGISTER_MODEL
    EXTI->PR &= ~ready_mask(); /* Emulate write-one-to-clear in RAM. */
#else
    EXTI->PR = ready_mask();
#endif
}

#if WIFI_PIPELINE
void BridgeSPI_ReadyIRQ(void)
{
    /* Latch the end of the previous grant, even for a very short low
       interval. The main loop also checks the new high before CS. */
    if (EXTI->PR & ready_mask()) {
        clear_ready_fall();
        ready_event=1U;
    }
#if WIFI_IRQ
    if (grant.pending) {
        int result=BridgeSPI_Start(grant.tx,grant.rx,grant.length,(uint16_t)TIM2->CNT,grant.timeout);
        if (result<0) link.state=BRIDGE_FAULT;
        if (result) grant.pending=0;
    }
#endif
}

#if WIFI_IRQ
int BridgeSPI_Arm(const uint8_t *tx,uint8_t *rx,size_t length,uint16_t timeout)
{
    if (!link.spi || grant.pending || link.state==BRIDGE_BUSY || link.state==BRIDGE_FAULT) return -1;
    IRQn_Type irq=link.ready_pin?EXTI9_5_IRQn:EXTI0_IRQn;
    NVIC_DisableIRQ(irq);
    grant.tx=tx; grant.rx=rx; grant.length=length; grant.timeout=timeout;
    grant.pending=1;
    BridgeSPI_ReadyIRQ(); /* Cover an already high grant and any pending edge. */
    NVIC_EnableIRQ(irq);
    return link.state==BRIDGE_FAULT?-1:1;
}
#endif

void BridgeSPI_DmaIRQ(void)
{
    unsigned flags=(DMA1->ISR>>dma_shift())&0xffU;
    if (!(flags&0x8aU)) return;
    /* Retain TC/TE in ISR until the main loop consumes the transaction.
       Mask this transaction's interrupt sources to avoid tail chaining. */
    link.rx_dma->CCR &= ~10U;
    link.tx_dma->CCR &= ~8U;
    if ((flags&0xaaU)==0x22U && !link.rx_dma->CNDTR && !link.tx_dma->CNDTR &&
        !(link.spi->SR&(SPI_SR_BSY|SPI_SR_OVR|SPI_SR_MODF))) {
        link.cs_port->BSRR=1U<<link.cs_pin;
    }
    dma_event=flags;
}
#endif

static void configure_ready_edge(void)
{
    const unsigned shift = (link.ready_pin & 3U) * 4U;
    const unsigned index = link.ready_pin / 4U;
    const unsigned port = link.ready_port == GPIOB ? 1U : 0U;
    const uint32_t mask = ready_mask();
    EXTI->IMR &= ~mask;
    EXTI->EMR &= ~mask;
    AFIO->EXTICR[index] = (AFIO->EXTICR[index] & ~(15U << shift)) | (port << shift);
#if WIFI_IRQ
    EXTI->RTSR |= mask;
    enable_irq(TIM2_IRQn);
#else
    EXTI->RTSR &= ~mask;
#endif
    EXTI->FTSR |= mask;
    clear_ready_fall();
#if WIFI_PIPELINE
    ready_event=dma_event=0U;
    enable_irq(link.ready_pin?EXTI9_5_IRQn:EXTI0_IRQn);
    enable_irq(link.rx_channel==2U?DMA1_Channel2_IRQn:DMA1_Channel4_IRQn);
    enable_irq(link.rx_channel==2U?DMA1_Channel3_IRQn:DMA1_Channel5_IRQn);
#else
    /* Use the EXTI pending latch without dispatching the old wired ISR.
     * Both bridge targets own these vectors. G-M uses a separate EXTI4 vector. */
    NVIC_DisableIRQ(link.ready_pin ? EXTI9_5_IRQn : EXTI0_IRQn);
#endif
    EXTI->IMR |= mask;
    link.need_ready_fall = 0U;
}

static void deselect(void)
{
    link.cs_port->BSRR = 1U << link.cs_pin;
}

static void quiesce(void)
{
#if WIFI_IRQ
    TIM2->DIER &= ~TIM_DIER_CC1IE;
#endif
    link.spi->CR2 = 0;
    link.rx_dma->CCR = 0;
    link.tx_dma->CCR = 0;
    link.spi->CR1 &= (uint16_t)~SPI_CR1_SPE;
    deselect();
    const uint32_t mask=0xffU << dma_shift();
    DMA1->IFCR = mask;
#ifdef BRIDGE_REGISTER_MODEL
    DMA1->ISR &= ~mask; /* IFCR write-one-to-clear side effect in the RAM model. */
#endif
    /* Read DR then SR to clear any receive overrun from a cancelled frame. */
    (void)link.spi->DR;
    (void)link.spi->SR;
}

int BridgeSPI_Init(enum BridgeBoard board)
{
    if (board != BRIDGE_G && board != BRIDGE_P1 && board != BRIDGE_P2) { return -1; }
    if (link.spi) { BridgeSPI_Stop(); }

    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    RCC->APB1ENR &= ~RCC_APB1ENR_USART2EN;
    /* Both peers use the C03C H4 header. Only G needs SPI1 for the M link. */
    if (board != BRIDGE_G) {
#if !IP570_PEER_WIRED
        RCC->APB1ENR &= ~RCC_APB1ENR_SPI2EN;
#endif
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
        RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST;
        RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
        /* The SWJ_CFG bits do not have a reliable readback value. */
        AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) |
                     AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_SPI1_REMAP;
        link.spi = SPI1;
        link.rx_dma = DMA1_Channel2; link.tx_dma = DMA1_Channel3; link.rx_channel = 2U;
        link.cs_port = GPIOA; link.cs_pin = 15U;
        link.ready_port = GPIOB; link.ready_pin = 0U;
        deselect();
        configure_pin(GPIOB, 3U, GPIO_AF_10MHZ);
        configure_pin(GPIOB, 4U, GPIO_FLOATING);
        configure_pin(GPIOB, 5U, GPIO_AF_10MHZ);
#if BRIDGE_FAST
        link.spi->CR1 = SPI_CR1_BR_1; /* 72 MHz / 8 */
#else
        link.spi->CR1 = SPI_CR1_BR_1 | SPI_CR1_BR_0;  /* 72 MHz / 16 */
#endif
    } else {
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
        RCC->APB1RSTR |= RCC_APB1RSTR_SPI2RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI2RST;
        link.spi = SPI2;
        link.rx_dma = DMA1_Channel4; link.tx_dma = DMA1_Channel5; link.rx_channel = 4U;
        link.cs_port = GPIOB; link.cs_pin = 12U;
        link.ready_port = GPIOA; link.ready_pin = 8U;
        deselect();
        configure_pin(GPIOB, 13U, GPIO_AF_10MHZ);
        configure_pin(GPIOB, 14U, GPIO_FLOATING);
        configure_pin(GPIOB, 15U, GPIO_AF_10MHZ);
#if BRIDGE_FAST
        link.spi->CR1 = SPI_CR1_BR_0; /* 36 MHz / 4 */
#else
        link.spi->CR1 = SPI_CR1_BR_1;  /* 36 MHz / 8 */
#endif
    }
    configure_pin(link.cs_port, link.cs_pin, GPIO_OUT_10MHZ);
    link.ready_port->BRR = 1U << link.ready_pin;
    configure_pin(link.ready_port, link.ready_pin, GPIO_PULL);
    configure_ready_edge();
    link.spi->CR1 |= SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;  /* Mode 0, 8 bits, MSB first. */
    BridgeSPI_Stop();
    /* Dedicated channels retain CPAR across disable, completion and fault recovery. */
    link.rx_dma->CPAR = (uint32_t)(uintptr_t)&link.spi->DR;
    link.tx_dma->CPAR = (uint32_t)(uintptr_t)&link.spi->DR;
    return 0;
}

int BridgeSPI_Start(const uint8_t *tx, uint8_t *rx, size_t length, uint16_t now, uint16_t timeout_us)
{
    if (!link.spi || link.state == BRIDGE_BUSY || link.state == BRIDGE_FAULT || !tx || !rx || tx == rx || !length ||
        (length & 3U) || length > UINT16_MAX || !timeout_us || timeout_us >= 32768U) { return -1; }
    const uint32_t mask = ready_mask();
    if (!(link.ready_port->IDR & mask)) {
        link.need_ready_fall = 0U;
        return 0;
    }
    /* READY can stay high until the ESP task observes the previous CS release.
     * A short intervening low pulse is captured in EXTI even between polls. */
#if WIFI_PIPELINE
    if (link.need_ready_fall && !ready_event) return 0;
#if WIFI_IRQ
    /* Retire the rising edge too, so a sustained high cannot be reused. */
    clear_ready_fall();
#endif
    ready_event=0U;
    dma_event=0U;
#else
    if (link.need_ready_fall && !(EXTI->PR & mask)) { return 0; }
    clear_ready_fall();
#endif
    if (!(link.ready_port->IDR & mask)) {
        link.need_ready_fall = 0U;
        return 0;
    }

    link.rx_dma->CMAR = (uint32_t)(uintptr_t)rx;
    link.tx_dma->CMAR = (uint32_t)(uintptr_t)tx;
    link.rx_dma->CNDTR = link.tx_dma->CNDTR = (uint16_t)length;
    link.started = now;
    link.timeout = timeout_us;
    link.state = BRIDGE_BUSY;
    link.need_ready_fall = 1U;
    link.phase = BRIDGE_WAIT_CS_SETUP;
    link.spi->CR1 |= SPI_CR1_SPE;
    link.cs_port->BRR = 1U << link.cs_pin;
    link.selected = (uint16_t)TIM2->CNT;
#if WIFI_PIPELINE
    link.rx_dma->CCR = DMA_ENABLE | DMA_MEMORY_INC | DMA_PRIORITY_HIGH | 10U;
    link.tx_dma->CCR = DMA_ENABLE | DMA_MEMORY_INC | DMA_PRIORITY_HIGH | DMA_TO_DEVICE | 8U;
#if WIFI_IRQ
    TIM2->CCR1=(uint16_t)(link.selected+3U);
    TIM2->SR=(uint16_t)~TIM_SR_CC1IF;
    TIM2->DIER |= TIM_DIER_CC1IE;
    clock_if_due(); /* A higher priority G-M interrupt may have spanned the match. */
#endif
#else
    link.rx_dma->CCR = DMA_ENABLE | DMA_MEMORY_INC | DMA_PRIORITY_HIGH;
    link.tx_dma->CCR = DMA_ENABLE | DMA_MEMORY_INC | DMA_PRIORITY_HIGH | DMA_TO_DEVICE;
#endif
    return 1;
}

enum BridgeState BridgeSPI_Poll(uint16_t now)
{
#if WIFI_IRQ
    if (grant.pending) return BRIDGE_BUSY;
    now=(uint16_t)TIM2->CNT;
#endif
    if (link.state != BRIDGE_BUSY) { return link.state; }
#if WIFI_PIPELINE
    if (link.phase==BRIDGE_CLOCKING && !dma_event &&
        (uint16_t)(now-link.started)<link.timeout &&
        !(link.spi->SR & (SPI_SR_OVR|SPI_SR_MODF))) return BRIDGE_BUSY;
#endif
    const uint32_t flags = DMA1->ISR >> dma_shift();
    const uint16_t status = link.spi->SR;
    const uint16_t age = (uint16_t)(now - link.started);
    if (age >= link.timeout || (flags & 0x88U) ||
        (status & (SPI_SR_OVR | SPI_SR_MODF))) {
        link.state = BRIDGE_FAULT;
        quiesce();
    } else if (link.phase == BRIDGE_WAIT_CS_SETUP) {
#if !WIFI_IRQ
        /* Three ticks on the 1 MHz timer guarantee at least two full us. */
        if ((uint16_t)(now - link.selected) >= 3U) {
            link.phase = BRIDGE_CLOCKING;
            link.spi->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
        }
#endif
    } else if ((flags & 0x22U) == 0x22U && !link.rx_dma->CNDTR && !link.tx_dma->CNDTR &&
               !(status & SPI_SR_BSY)) {
        link.state = BRIDGE_DONE;
        quiesce();
    }
    return link.state;
}

void BridgeSPI_Stop(void)
{
#if WIFI_IRQ
    grant.pending=0;
#endif
    if (link.spi) { quiesce(); }
    link.phase = BRIDGE_CLOCKING;
    link.state = BRIDGE_IDLE;
}
