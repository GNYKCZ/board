#include "board.h"
#include "peer_spi2.h"
#include "stm32f10x_exti.h"
#include <string.h>

volatile PeerSpi2Diagnostics g_peer_spi2;
#if !BOARD_ROLE_P1
static uint8_t rx[WIRE_P2_TRANSFER_MAX_BYTES+1U], tx[WIRE_P2_TRANSFER_MAX_BYTES+1U];
static unsigned capacity;
static const uint8_t *listen_reply;
static void stop_bus(void)
{
    GPIOA->BRR = GPIO_Pin_8;
    SPI2->CR2 = 0U;
    DMA1_Channel4->CCR &= ~(uint32_t)DMA_CCR1_EN;
    DMA1_Channel5->CCR &= ~(uint32_t)DMA_CCR1_EN;
    SPI2->CR1 &= ~(uint32_t)SPI_CR1_SPE;
    DMA1->IFCR = DMA_IFCR_CGIF4 | DMA_IFCR_CGIF5;
}
void PeerSPI2_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq(); stop_bus(); g_peer_spi2.state = PEER_SPI2_IDLE; __set_PRIMASK(mask);
}
static void fault(unsigned error)
{
    if (g_peer_spi2.error == 0U) {
        g_peer_spi2.error = error;
        g_peer_spi2.status = SPI2->SR;
        g_peer_spi2.dma_flags = DMA1->ISR;
    }
    stop_bus();
    g_peer_spi2.state = PEER_SPI2_FAULT;
}
int PeerSPI2_Init(void)
{
    const IRQn_Type irqs[] = { DMA1_Channel4_IRQn, DMA1_Channel5_IRQn, SPI2_IRQn, EXTI15_10_IRQn };
    unsigned i;
    PeerSPI2_Stop(); memset((void *)&g_peer_spi2,0,sizeof(g_peer_spi2));
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB,GPIO_PinSource12);
    EXTI->IMR |= EXTI_Line12;
    EXTI->RTSR |= EXTI_Line12; EXTI->FTSR |= EXTI_Line12; EXTI->PR = EXTI_Line12;
    for (i=0U;i<sizeof(irqs)/sizeof(irqs[0]);++i) {
        NVIC_ClearPendingIRQ(irqs[i]); NVIC_SetPriority(irqs[i],2U); NVIC_EnableIRQ(irqs[i]);
    }
    return 0;
}
static int arm(const uint8_t *bytes, size_t length)
{
    uint32_t mask = __get_PRIMASK();
    int result = -1;
    __disable_irq();
    if (g_peer_spi2.state == PEER_SPI2_IDLE && !g_peer_spi2.error &&
        (GPIOB->IDR & GPIO_Pin_12) && length <= WIRE_P2_TRANSFER_MAX_BYTES && (bytes == NULL || length >= (LIVE52_R3_V45 ? 10U : WIRE_P2_COMPACT_OVERHEAD))) {
        stop_bus(); (void)SPI2->DR; (void)SPI2->SR;
        memset(tx,0,sizeof(tx));
        if (bytes == NULL && listen_reply != NULL) { memcpy(tx,listen_reply,BOOT_BYTES); }
        if (bytes != NULL) { memcpy(tx,bytes,length); }
        capacity = bytes == NULL ? sizeof(rx) : (unsigned)length + 1U;
        DMA1_Channel4->CPAR=(uint32_t)&SPI2->DR; DMA1_Channel4->CMAR=(uint32_t)rx;
        DMA1_Channel4->CNDTR=capacity;
        DMA1_Channel4->CCR=DMA_CCR1_MINC|DMA_CCR1_PL_1|DMA_CCR1_PL_0|DMA_CCR1_TCIE|DMA_CCR1_TEIE|DMA_CCR1_EN;
        DMA1_Channel5->CPAR=(uint32_t)&SPI2->DR; DMA1_Channel5->CMAR=(uint32_t)tx;
        DMA1_Channel5->CNDTR=bytes == NULL ? sizeof(tx) : length;
        DMA1_Channel5->CCR=DMA_CCR1_DIR|DMA_CCR1_MINC|DMA_CCR1_PL_1|DMA_CCR1_TCIE|DMA_CCR1_TEIE|DMA_CCR1_EN;
        g_peer_spi2.transmitting=bytes != NULL;
        g_peer_spi2.expected=(unsigned)length; g_peer_spi2.received=0U;
        g_peer_spi2.state=PEER_SPI2_ARMED;
        SPI2->CR2=SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN|SPI_CR2_ERRIE;
        SPI2->CR1|=SPI_CR1_SPE;
        GPIOA->BSRR=GPIO_Pin_8; /* Publication is last, after both DMA directions. */
        result=0;
    }
    __set_PRIMASK(mask);
    return result;
}
int PeerSPI2_Receive(void) { return arm(NULL,0U); }
int PeerSPI2_Listen(const uint8_t reply[BOOT_BYTES])
{
    int result;
    listen_reply=reply; result=arm(NULL,0U); listen_reply=NULL;
    return result;
}
int PeerSPI2_Send(const uint8_t *bytes,size_t length)
{
    return bytes == NULL ? -1 : arm(bytes,length);
}
const uint8_t *PeerSPI2_Data(void) { return rx; }
int PeerSPI2_Release(void)
{
    uint32_t mask=__get_PRIMASK();
    int result=-1;
    __disable_irq();
    if (g_peer_spi2.state == PEER_SPI2_DONE && !g_peer_spi2.error) {
        g_peer_spi2.state=PEER_SPI2_IDLE; result=0;
    }
    __set_PRIMASK(mask);
    return result;
}
void PeerSPI2_CSIRQ(void)
{
    uint32_t status, flags;
    unsigned received;
    if (!(EXTI->PR & EXTI_Line12)) { return; }
    EXTI->PR=EXTI_Line12;
    if (!(GPIOB->IDR & GPIO_Pin_12)) {
        if (g_peer_spi2.state != PEER_SPI2_ARMED) { fault(PEER_SPI2_ORDER); return; }
        GPIOA->BRR=GPIO_Pin_8;
        g_peer_spi2.state=PEER_SPI2_ACTIVE;
        return;
    }
    if (g_peer_spi2.state != PEER_SPI2_ACTIVE) {
        if (g_peer_spi2.state != PEER_SPI2_IDLE) { fault(PEER_SPI2_ORDER); }
        return;
    }
    /* NSS rising owns the last-byte snapshot. No main-loop code reads DR. */
    DMA1_Channel4->CCR &= ~(uint32_t)DMA_CCR1_EN;
    __DSB();
    received=capacity-DMA1_Channel4->CNDTR;
    status=SPI2->SR; flags=DMA1->ISR;
    if (flags & (DMA_ISR_TEIF4|DMA_ISR_TEIF5)) { fault(PEER_SPI2_DMA); return; }
    if (status & (SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR)) { fault(PEER_SPI2_BUS); return; }
    if (status & SPI_SR_RXNE) {
        if (received >= capacity) { fault(PEER_SPI2_LENGTH); return; }
        rx[received++]=(uint8_t)SPI2->DR;
    }
    g_peer_spi2.received=received;
    if ((g_peer_spi2.transmitting && received != g_peer_spi2.expected) ||
        (!g_peer_spi2.transmitting && (received<(LIVE52_R3_V45 ? 10U : WIRE_P2_COMPACT_OVERHEAD) || received>WIRE_P2_TRANSFER_MAX_BYTES))) { fault(PEER_SPI2_LENGTH); return; }
    stop_bus();
    g_peer_spi2.state=PEER_SPI2_DONE;
}
void PeerSPI2_RxIRQ(void)
{
    uint32_t flags=DMA1->ISR;
    if ((flags & DMA_ISR_TEIF4) && g_peer_spi2.state != PEER_SPI2_IDLE) { fault(PEER_SPI2_DMA); return; }
    DMA1->IFCR=flags & (DMA_IFCR_CTCIF4 | DMA_IFCR_CHTIF4 | DMA_IFCR_CTEIF4);
    if ((flags & DMA_ISR_TCIF4) && g_peer_spi2.state==PEER_SPI2_ACTIVE) { fault(PEER_SPI2_LENGTH); }
}
void PeerSPI2_TxIRQ(void)
{
    uint32_t flags=DMA1->ISR;
    if ((flags & DMA_ISR_TEIF5) && g_peer_spi2.state != PEER_SPI2_IDLE) { fault(PEER_SPI2_DMA); return; }
    DMA1->IFCR=flags & (DMA_IFCR_CTCIF5 | DMA_IFCR_CHTIF5 | DMA_IFCR_CTEIF5);
}
void PeerSPI2_ErrorIRQ(void)
{
    if ((g_peer_spi2.state==PEER_SPI2_ARMED || g_peer_spi2.state==PEER_SPI2_ACTIVE) &&
        (SPI2->SR & (SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR))) { fault(PEER_SPI2_BUS); }
}
#endif
