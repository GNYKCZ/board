#include "stm32_bridge.h"
#include "stm32f10x.h"
#ifdef BRIDGE_REGISTER_MODEL
#include "bridge_register_model.h"
#endif

/* STM32F103 GPIO configuration nibbles, from MODE/CNF in RM0008. */
enum { GPIO_FLOATING = 4, GPIO_PULL = 8, GPIO_OUT_10MHZ = 1, GPIO_AF_10MHZ = 9 };
enum { DMA_ENABLE = 1U, DMA_MEMORY_INC = 1U << 7, DMA_TO_DEVICE = 1U << 4,
       DMA_PRIORITY_HIGH = 2U << 12 };
enum BridgePhase { BRIDGE_CLOCKING, BRIDGE_CAPTURE_CS_TIME, BRIDGE_WAIT_CS_SETUP };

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

static BridgeSPI link;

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

static void configure_ready_edge(void)
{
    const unsigned shift = (link.ready_pin & 3U) * 4U;
    const unsigned index = link.ready_pin / 4U;
    const unsigned port = link.ready_port == GPIOB ? 1U : 0U;
    const uint32_t mask = ready_mask();
    EXTI->IMR &= ~mask;
    EXTI->EMR &= ~mask;
    AFIO->EXTICR[index] = (AFIO->EXTICR[index] & ~(15U << shift)) | (port << shift);
    EXTI->RTSR &= ~mask;
    EXTI->FTSR |= mask;
    clear_ready_fall();
    /* Use the EXTI pending latch without dispatching the old wired ISR.
     * Both bridge targets own these vectors. G-M uses a separate EXTI4 vector. */
    NVIC_DisableIRQ(link.ready_pin ? EXTI9_5_IRQn : EXTI0_IRQn);
    EXTI->IMR |= mask;
    link.need_ready_fall = 0U;
}

static void deselect(void)
{
    link.cs_port->BSRR = 1U << link.cs_pin;
}

static void quiesce(void)
{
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
    if (board == BRIDGE_P1) {
        RCC->APB1ENR &= ~RCC_APB1ENR_SPI2EN;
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
        if (board == BRIDGE_P2) { RCC->APB2ENR &= ~RCC_APB2ENR_SPI1EN; }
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
    if (link.need_ready_fall && !(EXTI->PR & mask)) { return 0; }
    clear_ready_fall();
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
    link.phase = BRIDGE_CAPTURE_CS_TIME;
    link.spi->CR1 |= SPI_CR1_SPE;
    link.cs_port->BRR = 1U << link.cs_pin;
    link.rx_dma->CCR = DMA_ENABLE | DMA_MEMORY_INC | DMA_PRIORITY_HIGH;
    link.tx_dma->CCR = DMA_ENABLE | DMA_MEMORY_INC | DMA_PRIORITY_HIGH | DMA_TO_DEVICE;
    return 1;
}

enum BridgeState BridgeSPI_Poll(uint16_t now)
{
    if (link.state != BRIDGE_BUSY) { return link.state; }
    const uint32_t flags = DMA1->ISR >> dma_shift();
    const uint16_t status = link.spi->SR;
    const uint16_t age = (uint16_t)(now - link.started);
    if (age >= link.timeout || (flags & 0x88U) ||
        (status & (SPI_SR_OVR | SPI_SR_MODF))) {
        link.state = BRIDGE_FAULT;
        quiesce();
    } else if (link.phase == BRIDGE_CAPTURE_CS_TIME) {
        /* The first poll timestamp is taken after Start asserted CS. */
        link.selected = now;
        link.phase = BRIDGE_WAIT_CS_SETUP;
    } else if (link.phase == BRIDGE_WAIT_CS_SETUP) {
        if ((uint16_t)(now - link.selected) >= 2U) {
            link.phase = BRIDGE_CLOCKING;
            link.spi->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
        }
    } else if ((flags & 0x22U) == 0x22U && !link.rx_dma->CNDTR && !link.tx_dma->CNDTR &&
               !(status & SPI_SR_BSY)) {
        link.state = BRIDGE_DONE;
        quiesce();
    }
    return link.state;
}

void BridgeSPI_Stop(void)
{
    if (link.spi) { quiesce(); }
    link.phase = BRIDGE_CLOCKING;
    link.state = BRIDGE_IDLE;
}
