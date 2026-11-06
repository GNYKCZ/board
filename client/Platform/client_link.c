#include "client_link.h"
#include "stm32f10x.h"
#include "wire.h"

enum I2cPhase { I2C_START, I2C_ADDRESS, I2C_DATA, I2C_DRAIN, I2C_STOP, I2C_NACK_STOP };
typedef struct {
    volatile enum ClientLinkState state;
    uint32_t start, timeout;
} Lane;

#define P2_ADDRESS 0x32U
#define UART_ERRORS (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)
#define I2C_ERRORS (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR | I2C_SR1_TIMEOUT | \
                    I2C_SR1_PECERR | I2C_SR1_SMBALERT)
#define I2C_IRQ_DMA (I2C_CR2_ITEVTEN | I2C_CR2_ITERREN | I2C_CR2_DMAEN | I2C_CR2_LAST)

static Lane lanes[LINK_LANES];
static volatile enum ClientLinkError error;
static volatile enum I2cPhase i2c_phase;
static volatile uint8_t i2c_read, uart_tx_ended, uart_rx_ended;

static uint32_t lock(void)
{
    uint32_t state = __get_PRIMASK();
    __disable_irq();
    return state;
}

static void unlock(uint32_t state) { __set_PRIMASK(state); }

static void dma_off(DMA_Channel_TypeDef *channel)
{
    channel->CCR &= ~(uint32_t)DMA_CCR1_EN;
}

static void dma_arm(DMA_Channel_TypeDef *channel, unsigned index, const void *data,
                    const volatile void *port, uint16_t length, uint32_t mode)
{
    dma_off(channel);
    /* Clear TC/HT/TE individually, never the global GIF bit (ES096). */
    DMA1->IFCR = 14UL << (4U * (index - 1U));
    channel->CPAR = (uint32_t)(uintptr_t)port;
    channel->CMAR = (uint32_t)(uintptr_t)data;
    channel->CNDTR = length;
    channel->CCR = mode | DMA_CCR1_MINC | DMA_CCR1_PL_1 | DMA_CCR1_TEIE |
                   DMA_CCR1_TCIE | DMA_CCR1_EN;
}

static void abort_link(enum ClientLinkError reason)
{
    unsigned i;
    if (error != LINK_NO_ERROR) { return; }
    error = reason;
    USART3->CR1 &= ~(uint32_t)(USART_CR1_RXNEIE | USART_CR1_TCIE | USART_CR1_UE);
    USART3->CR3 = 0U;
    I2C1->CR2 &= ~(uint32_t)I2C_IRQ_DMA;
    /* Terminal fault: release locally driven pins. A fresh session needs bus checks. */
    I2C1->CR1 = 0U;
    dma_off(DMA1_Channel2);
    dma_off(DMA1_Channel3);
    dma_off(DMA1_Channel6);
    dma_off(DMA1_Channel7);
    for (i = 0U; i < LINK_LANES; ++i) { lanes[i].state = LINK_FAULT; }
}

void client_link_abort(void)
{
    uint32_t mask = lock();
    abort_link(LINK_CANCELLED);
    unlock(mask);
}

void client_link_enable(void)
{
    unsigned i;
    for (i = 0U; i < LINK_LANES; ++i) { lanes[i].state = LINK_IDLE; }
    error = LINK_NO_ERROR;
    uart_tx_ended = uart_rx_ended = 0U;
    USART3->CR1 |= USART_CR1_UE | USART_CR1_RXNEIE;
    USART3->CR3 |= USART_CR3_EIE;
}

static int arm(enum ClientLinkLane lane, const void *data, uint16_t length,
               uint32_t now, uint32_t timeout)
{
    if (error != LINK_NO_ERROR || lanes[lane].state != LINK_IDLE ||
        data == 0 || length == 0U || timeout == 0U || timeout >= 0x80000000UL) { return -1; }
    lanes[lane].start = now;
    lanes[lane].timeout = timeout;
    lanes[lane].state = LINK_ACTIVE;
    return 0;
}

int client_link_uart_tx(const uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{
    uint32_t mask = lock();
    int result = arm(LINK_UART_TX, data, length, now, timeout);
    if (result == 0) {
        uart_tx_ended = 0U;
        USART3->SR = (uint16_t)~USART_SR_TC;
        dma_arm(DMA1_Channel2, 2U, data, &USART3->DR, length, DMA_CCR1_DIR);
        USART3->CR3 |= USART_CR3_DMAT;
    }
    unlock(mask);
    return result;
}

int client_link_uart_rx(uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{
    uint32_t mask = lock();
    int result = arm(LINK_UART_RX, data, length, now, timeout);
    if (result == 0 && (USART3->SR & (USART_SR_RXNE | UART_ERRORS))) {
        (void)USART3->DR;
        abort_link(LINK_UNEXPECTED_RX);
        result = -1;
    }
    if (result == 0) {
        uart_rx_ended = 0U;
        USART3->CR1 &= ~(uint32_t)USART_CR1_RXNEIE;
        dma_arm(DMA1_Channel3, 3U, data, &USART3->DR, length, 0U);
        USART3->CR3 |= USART_CR3_DMAR;
    }
    unlock(mask);
    return result;
}

static int i2c_start(const void *data, uint16_t length, uint32_t now, uint32_t timeout, int read)
{
    uint32_t mask = lock();
    int result = arm(LINK_I2C, data, length, now, timeout);
    if (result == 0 && (I2C1->SR2 & I2C_SR2_BUSY)) {
        abort_link(LINK_BUS_ERROR);
        result = -1;
    }
    if (result == 0) {
        i2c_read = (uint8_t)read;
        i2c_phase = I2C_START;
        dma_arm(read ? DMA1_Channel7 : DMA1_Channel6, read ? 7U : 6U, data, &I2C1->DR,
                length, read ? 0U : DMA_CCR1_DIR);
        I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
        I2C1->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN | I2C_CR2_DMAEN |
                     (read ? I2C_CR2_LAST : 0U);
        I2C1->CR1 |= I2C_CR1_START;
    }
    unlock(mask);
    return result;
}

int client_link_i2c_write(const uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{
    return length <= WIRE_P2_COMPACT_MAX_BYTES ? i2c_start(data, length, now, timeout, 0) : -1;
}

int client_link_i2c_read(uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout)
{
    /* STM32F1 DMA master reads require at least two bytes (AN2824). */
    return length >= 2U && length <= WIRE_P2_COMPACT_MAX_BYTES ? i2c_start(data, length, now, timeout, 1) : -1;
}

static void stop_i2c(enum I2cPhase phase)
{
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->CR2 &= ~(uint32_t)(I2C_CR2_ITEVTEN | I2C_CR2_DMAEN | I2C_CR2_LAST);
    i2c_phase = phase;
}

void I2C1_ER_IRQHandler(void)
{
    uint32_t flags = I2C1->SR1 & I2C_ERRORS;
    if (!flags) { return; }
    I2C1->SR1 = (uint16_t)~flags;
    if (lanes[LINK_I2C].state == LINK_ACTIVE && i2c_phase == I2C_ADDRESS &&
        flags == I2C_SR1_AF && (I2C1->SR2 & I2C_SR2_MSL)) {
        dma_off(i2c_read ? DMA1_Channel7 : DMA1_Channel6);
        stop_i2c(I2C_NACK_STOP);
    } else {
        abort_link(LINK_BUS_ERROR);
    }
}

void I2C1_EV_IRQHandler(void)
{
    uint32_t sr = I2C1->SR1;
    if (sr & I2C_ERRORS) { I2C1_ER_IRQHandler(); return; }
    if (lanes[LINK_I2C].state != LINK_ACTIVE) { return; }
    if (i2c_phase == I2C_START && (sr & I2C_SR1_SB)) {
        I2C1->DR = (P2_ADDRESS << 1) | i2c_read;
        i2c_phase = I2C_ADDRESS;
    } else if (i2c_phase == I2C_ADDRESS && (sr & I2C_SR1_ADDR)) {
        I2C1->CR2 &= ~(uint32_t)I2C_CR2_ITEVTEN;
        i2c_phase = I2C_DATA;
        (void)I2C1->SR2; /* SR1 then SR2 clears ADDR; DMA is already ready. */
    } else if (i2c_phase == I2C_DRAIN && (sr & I2C_SR1_BTF)) {
        stop_i2c(I2C_STOP);
    }
}

void USART3_IRQHandler(void)
{
    uint32_t sr = USART3->SR;
    if (sr & (UART_ERRORS | ((USART3->CR1 & USART_CR1_RXNEIE) ? USART_SR_RXNE : 0U))) {
        (void)USART3->DR;
        abort_link((sr & UART_ERRORS) ? LINK_BUS_ERROR : LINK_UNEXPECTED_RX);
    } else if ((sr & USART_SR_TC) && (USART3->CR1 & USART_CR1_TCIE)) {
        USART3->CR1 &= ~(uint32_t)USART_CR1_TCIE;
        uart_tx_ended = 1U;
    }
}

static int dma_complete(unsigned index, DMA_Channel_TypeDef *channel)
{
    unsigned shift = 4U * (index - 1U);
    uint32_t flags = (DMA1->ISR >> shift) & 14U;
    if (flags == 0U) { return 0; }
    DMA1->IFCR = flags << shift;
    if ((flags & 8U) || ((flags & 2U) && channel->CNDTR != 0U)) {
        abort_link(LINK_DMA_ERROR);
        return 0;
    }
    if (!(flags & 2U) || error != LINK_NO_ERROR) { return 0; }
    dma_off(channel);
    return 1;
}

void DMA1_Channel2_IRQHandler(void)
{
    if (dma_complete(2U, DMA1_Channel2) && lanes[LINK_UART_TX].state == LINK_ACTIVE) {
        USART3->CR3 &= ~(uint32_t)USART_CR3_DMAT;
        USART3->CR1 |= USART_CR1_TCIE;
    }
}

void DMA1_Channel3_IRQHandler(void)
{
    if (dma_complete(3U, DMA1_Channel3) && lanes[LINK_UART_RX].state == LINK_ACTIVE) {
        USART3->CR3 &= ~(uint32_t)USART_CR3_DMAR;
        USART3->CR1 |= USART_CR1_RXNEIE;
        uart_rx_ended = 1U;
    }
}

void DMA1_Channel6_IRQHandler(void)
{
    if (dma_complete(6U, DMA1_Channel6)) {
        if (lanes[LINK_I2C].state != LINK_ACTIVE || i2c_phase != I2C_DATA || i2c_read) {
            abort_link(LINK_DMA_ERROR);
            return;
        }
        I2C1->CR2 &= ~(uint32_t)I2C_CR2_DMAEN;
        i2c_phase = I2C_DRAIN;
        I2C1->CR2 |= I2C_CR2_ITEVTEN;
    }
}

void DMA1_Channel7_IRQHandler(void)
{
    if (dma_complete(7U, DMA1_Channel7)) {
        if (lanes[LINK_I2C].state == LINK_ACTIVE && i2c_phase == I2C_DATA && i2c_read) {
            stop_i2c(I2C_STOP);
        } else {
            abort_link(LINK_DMA_ERROR);
        }
    }
}

void client_link_poll(uint32_t now)
{
    unsigned i;
    uint32_t mask = lock();
    for (i = 0U; i < LINK_LANES; ++i) {
        if (lanes[i].state == LINK_ACTIVE && now - lanes[i].start >= lanes[i].timeout) {
            abort_link(LINK_TIMEOUT);
            unlock(mask);
            return;
        }
    }
    if (lanes[LINK_UART_TX].state == LINK_ACTIVE && uart_tx_ended) { lanes[LINK_UART_TX].state = LINK_DONE; }
    if (lanes[LINK_UART_RX].state == LINK_ACTIVE && uart_rx_ended) {
        if (USART3->SR & (UART_ERRORS | USART_SR_RXNE)) { USART3_IRQHandler(); }
        else { lanes[LINK_UART_RX].state = LINK_DONE; }
    }
    if (lanes[LINK_I2C].state == LINK_ACTIVE && (i2c_phase == I2C_STOP || i2c_phase == I2C_NACK_STOP) &&
        !(I2C1->CR1 & I2C_CR1_STOP) && !(I2C1->SR2 & I2C_SR2_BUSY)) {
        if (I2C1->SR1 & I2C_ERRORS) { I2C1_ER_IRQHandler(); }
        else {
            I2C1->CR2 &= ~(uint32_t)I2C_CR2_ITERREN;
            lanes[LINK_I2C].state = i2c_phase == I2C_STOP ? LINK_DONE : LINK_ADDRESS_NACK;
        }
    }
    unlock(mask);
}

enum ClientLinkState client_link_state(enum ClientLinkLane lane)
{
    return (unsigned)lane < LINK_LANES ? lanes[lane].state : LINK_FAULT;
}

enum ClientLinkError client_link_error(void) { return error; }

int client_link_release(enum ClientLinkLane lane)
{
    uint32_t mask;
    if ((unsigned)lane >= LINK_LANES) { return -1; }
    mask = lock();
    if (lanes[lane].state != LINK_DONE && lanes[lane].state != LINK_ADDRESS_NACK) {
        unlock(mask);
        return -1;
    }
    lanes[lane].state = LINK_IDLE;
    unlock(mask);
    return 0;
}
