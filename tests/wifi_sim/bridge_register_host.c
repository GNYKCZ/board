#include <stm32f10x.h>
#include "bridge_register_model.h"
#include "stm32_bridge.h"
#include "bridge_echo_probe.h"
#include "../../ESP32/SpiEcho.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

GPIO_TypeDef bridge_gpio_a, bridge_gpio_b;
RCC_TypeDef bridge_rcc;
AFIO_TypeDef bridge_afio;
EXTI_TypeDef bridge_exti;
SPI_TypeDef bridge_spi_1, bridge_spi_2;
DMA_TypeDef bridge_dma;
DMA_Channel_TypeDef bridge_dma_2, bridge_dma_3, bridge_dma_4, bridge_dma_5;
unsigned bridge_disabled_irq;

static unsigned pin_mode(GPIO_TypeDef *gpio, unsigned pin)
{
    return ((pin < 8U ? gpio->CRL : gpio->CRH) >> (4U*(pin & 7U))) & 15U;
}

static void check_board(enum BridgeBoard board)
{
    GPIOA->CRL = GPIOA->CRH = GPIOB->CRL = GPIOB->CRH = 0x44444444U;
    RCC->APB1ENR = RCC_APB1ENR_USART2EN;
    RCC->APB2ENR = 0;
    AFIO->MAPR = 0;
    AFIO->EXTICR[0] = AFIO->EXTICR[2] = 0xffffU;
    EXTI->IMR = 1U << 4;
    EXTI->FTSR = EXTI->RTSR = 1U << 4;
    if (board == BRIDGE_G) {
        /* Sentinel values stand in for a separately initialized M link. */
        RCC->APB2ENR = RCC_APB2ENR_SPI1EN;
        GPIOA->CRL = 0x49484444U;
        GPIOB->CRH = 0x44444441U;
        SPI1->CR1 = 0x345U;
        DMA1_Channel2->CCR = 0x10U;
    }
    assert(BridgeSPI_Init(board) == 0);
    assert(!(RCC->APB1ENR & RCC_APB1ENR_USART2EN));
    assert(pin_mode(GPIOA, 2) == 4 && pin_mode(GPIOA, 3) == 4);
    assert(pin_mode(GPIOA, 13) == 4 && pin_mode(GPIOA, 14) == 4);
    assert(RCC->APB1RSTR == 0 && RCC->APB2RSTR == 0);
    const unsigned edge = 1U << (board == BRIDGE_P1 ? 0U : 8U);
    assert(EXTI->IMR == ((1U << 4)|edge));
    assert(bridge_disabled_irq==(unsigned)(board==BRIDGE_P1?EXTI0_IRQn:EXTI9_5_IRQn));
    assert(EXTI->RTSR == (1U << 4));
    assert((EXTI->FTSR & ((1U << 4) | edge)) == ((1U << 4) | edge));
    if (board == BRIDGE_P1) {
        assert(!(RCC->APB1ENR & RCC_APB1ENR_SPI2EN));
        assert(RCC->APB2ENR & RCC_APB2ENR_SPI1EN);
        assert((AFIO->MAPR & AFIO_MAPR_SWJ_CFG) == AFIO_MAPR_SWJ_CFG_JTAGDISABLE);
        assert(AFIO->MAPR & AFIO_MAPR_SPI1_REMAP);
        assert((AFIO->EXTICR[0] & 15U) == 1U);
        assert(pin_mode(GPIOB, 0) == 8 && pin_mode(GPIOA, 15) == 1);
        assert(pin_mode(GPIOB, 3) == 9 && pin_mode(GPIOB, 4) == 4 && pin_mode(GPIOB, 5) == 9);
        assert((SPI1->CR1 & SPI_CR1_BR) == (BRIDGE_FAST?SPI_CR1_BR_1:(SPI_CR1_BR_0 | SPI_CR1_BR_1)));
    } else {
        assert(RCC->APB1ENR & RCC_APB1ENR_SPI2EN);
        assert((AFIO->EXTICR[2] & 15U) == 0U);
        assert(pin_mode(GPIOA, 8) == 8 && pin_mode(GPIOB, 12) == 1);
        assert(pin_mode(GPIOB, 13) == 9 && pin_mode(GPIOB, 14) == 4 && pin_mode(GPIOB, 15) == 9);
        assert((SPI2->CR1 & SPI_CR1_BR) == (BRIDGE_FAST?SPI_CR1_BR_0:SPI_CR1_BR_1));
        if (board == BRIDGE_G) {
            assert(SPI1->CR1 == 0x345U && DMA1_Channel2->CCR == 0x10U);
            assert(RCC->APB2ENR & RCC_APB2ENR_SPI1EN);
            assert((GPIOA->CRL & 0xffff0000U) == 0x49480000U && pin_mode(GPIOB, 8) == 1);
        } else {
            assert(!(RCC->APB2ENR & RCC_APB2ENR_SPI1EN));
            assert(pin_mode(GPIOB, 0) == 4 && pin_mode(GPIOA, 15) == 4);
        }
    }
}

static enum BridgeBoard active_board;
static uint8_t buffers[2][SPI_ECHO_BYTES];
static uint8_t *espTx = buffers[0], *espRx = buffers[1];
static unsigned transactions, corrupt_at;

static int exchange(const uint8_t *sending, uint8_t *rx)
{
    const enum BridgeBoard board = active_board;
    const int spi1 = board == BRIDGE_P1;
    SPI_TypeDef *spi = spi1 ? SPI1 : SPI2;
    DMA_Channel_TypeDef *in = spi1 ? DMA1_Channel2 : DMA1_Channel4;
    DMA_Channel_TypeDef *out = spi1 ? DMA1_Channel3 : DMA1_Channel5;
    GPIO_TypeDef *cs = spi1 ? GPIOA : GPIOB;
    GPIO_TypeDef *ready = spi1 ? GPIOB : GPIOA;
    unsigned cs_bit = 1U << (spi1 ? 15U : 12U);
    unsigned ready_bit = 1U << (spi1 ? 0U : 8U);
    const unsigned dma_shift = spi1 ? 4U : 12U;
    const unsigned i = transactions++;
    const uint16_t now = (uint16_t)(i * 251U);
    assert(PROBE_BYTES == (unsigned)SPI_ECHO_BYTES);
    if (i < PROBE_ROUNDS) {
        assert(sending[0] == SPI_ECHO_REQUEST && sending[1] == (uint8_t)i && sending[2] == (uint8_t)(i >> 8));
    } else {
        for (unsigned j = 0; j < PROBE_BYTES; ++j) assert(!sending[j]);
    }
    ready->IDR = ready_bit;
    assert(!(DMA1->ISR & (0xffU << dma_shift)));
    spi->SR = SPI_SR_BSY;
    assert(BridgeSPI_Start(sending, rx, PROBE_BYTES, now, 400U) == 1);
    assert(!(EXTI->PR & ready_bit));
    assert(BridgeSPI_Start(sending, rx, PROBE_BYTES, now, 400U) == -1);
    assert(cs->BRR == cs_bit && spi->CR2 == 0);
    assert((in->CCR & 17U) == 1U && (out->CCR & 17U) == 17U);
    assert(in->CNDTR == PROBE_BYTES && out->CNDTR == PROBE_BYTES);
    assert(in->CPAR == (uint32_t)(uintptr_t)&spi->DR && out->CPAR == in->CPAR);
    assert(in->CMAR == (uint32_t)(uintptr_t)rx && out->CMAR == (uint32_t)(uintptr_t)sending);
    assert(BridgeSPI_Poll((uint16_t)(now+1U)) == BRIDGE_BUSY && spi->CR2 == 0);
    assert(BridgeSPI_Poll((uint16_t)(now+2U)) == BRIDGE_BUSY && spi->CR2 == 0);
    assert(BridgeSPI_Poll((uint16_t)(now+3U)) == BRIDGE_BUSY);
    assert(spi->CR2 == (SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN));
    /* Simulate DMA using the actual Arduino echo handler. */
    memcpy(rx, espTx, PROBE_BYTES);
    memcpy(espRx, sending, PROBE_BYTES);
    SpiEchoRotate(&espTx, &espRx, PROBE_BYTES * 8U);
    in->CNDTR = out->CNDTR = 0;
    DMA1->ISR = 0x22U << dma_shift;
    assert(BridgeSPI_Poll((uint16_t)(now+128U)) == BRIDGE_BUSY);
    spi->SR = 0;
    assert(BridgeSPI_Poll((uint16_t)(now+129U)) == BRIDGE_DONE);
    assert(cs->BSRR == cs_bit && !(spi->CR1 & SPI_CR1_SPE) && !spi->CR2);
    assert(!in->CCR && !out->CCR && DMA1->IFCR == (0xffU << dma_shift));
    /* Delayed ESP completion: the old high READY is not permission. */
    assert(BridgeSPI_Start(sending, rx, PROBE_BYTES, (uint16_t)(now+130U), 400U) == 0);
    assert(!spi->CR2 && !in->CCR && !out->CCR);
    /* ESP rearmed between polls: the falling edge was shorter than the poll interval. */
    assert((EXTI->IMR & EXTI->FTSR & ready_bit)!=0);
    EXTI->PR |= ready_bit;
    if (i == corrupt_at) rx[PROBE_BYTES - 1U] ^= 1U;
    return 0;
}

static void check_transactions(enum BridgeBoard board)
{
    const int spi1 = board == BRIDGE_P1;
    SPI_TypeDef *spi = spi1 ? SPI1 : SPI2;
    DMA_Channel_TypeDef *in = spi1 ? DMA1_Channel2 : DMA1_Channel4;
    DMA_Channel_TypeDef *out = spi1 ? DMA1_Channel3 : DMA1_Channel5;
    GPIO_TypeDef *ready = spi1 ? GPIOB : GPIOA;
    unsigned ready_bit = 1U << (spi1 ? 0U : 8U);
    const unsigned dma_shift = spi1 ? 4U : 12U;
    GPIO_TypeDef *cs = spi1 ? GPIOA : GPIOB;
    unsigned cs_bit = 1U << (spi1 ? 15U : 12U);
    uint8_t tx[PROBE_BYTES] = {0}, rx[PROBE_BYTES];
    unsigned completed;
    active_board = board;
    assert(in->CPAR == (uint32_t)(uintptr_t)&spi->DR && out->CPAR == in->CPAR);
    ready->IDR = 0;
    assert(BridgeSPI_Start(tx, rx, sizeof(tx), 5U, 100U) == 0);
    assert(BridgeSPI_Start(tx, rx, 63U, 5U, 100U) == -1);
    assert(BridgeSPI_Poll(7U) == BRIDGE_IDLE);

    transactions = 0;
    corrupt_at = 0; /* First MISO is undefined, even on a warm restart. */
    assert(BridgeEchoRun(exchange, &completed) == 2);
    assert(completed == PROBE_ROUNDS && transactions == PROBE_ROUNDS + 1U);
    assert(!memcmp(espTx, tx, sizeof(tx))); /* Final padding clears the reply. */
    transactions = 0;
    corrupt_at = PROBE_ROUNDS;
    assert(BridgeEchoRun(exchange, &completed) == -4 && completed == PROBE_ROUNDS - 1U);
    transactions = 0;
    corrupt_at = 1;
    assert(BridgeEchoRun(exchange, &completed) == -4 && !completed);
    memset(espRx, SPI_ECHO_REQUEST, PROBE_BYTES);
    SpiEchoRotate(&espTx, &espRx, (PROBE_BYTES - 1U) * 8U);
    assert(!memcmp(espTx, tx, sizeof(tx)));

    assert(BridgeSPI_Start(tx, rx, sizeof(tx), 65520U, 32U) == 1);
    DMA1->ISR = 0;
    assert(BridgeSPI_Poll(15U) == BRIDGE_BUSY);
    assert(BridgeSPI_Poll(16U) == BRIDGE_FAULT);
    assert(BridgeSPI_Start(tx, rx, sizeof(tx), 16U, 32U) == -1);
    BridgeSPI_Stop();
    assert(BridgeSPI_Start(tx, rx, sizeof(tx), 24U, 100U) == 0);
    ready->IDR = 0;
    assert(BridgeSPI_Start(tx, rx, sizeof(tx), 24U, 100U) == 0);
    ready->IDR = ready_bit;
    assert(BridgeSPI_Start(tx, rx, sizeof(tx), 25U, 100U) == 1);
    DMA1->ISR = 8U << dma_shift;
    assert(BridgeSPI_Poll(26U) == BRIDGE_FAULT && cs->BSRR == cs_bit);
    BridgeSPI_Stop();
    EXTI->PR |= ready_bit;
    assert(BridgeSPI_Start(tx, rx, sizeof(tx), 30U, 100U) == 1);
    spi->SR = SPI_SR_OVR;
    DMA1->ISR = 0;
    assert(BridgeSPI_Poll(31U) == BRIDGE_FAULT);
    BridgeSPI_Stop();
}

int main(void)
{
    enum BridgeBoard board;
    assert(BridgeSPI_Init((enum BridgeBoard)99) == -1);
    for (board = BRIDGE_G; board <= BRIDGE_P2; ++board) {
        check_board(board);
        check_transactions(board);
        printf("board %u: 4096 verified replies in 4097 SPI transactions, first/last corruption, pin/clock ownership, READY, DMA and faults passed\n", board);
    }
    return 0;
}
