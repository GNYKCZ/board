#include "spi1_m.h"
#include "stm32f10x.h"
#include "timebase.h"
#include <string.h>

volatile GmDiagnostics g_gm;
static uint8_t rx[4][65], tx[65], advertised[64];
static volatile unsigned produced, consumed, active, armed;

void GmStop(void)
{
    GPIOB->BRR=GPIO_Pin_8;
    SPI1->CR2=0;
    DMA1_Channel2->CCR=0;
    DMA1_Channel3->CCR=0;
    SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE;
    DMA1->IFCR=DMA_IFCR_CGIF2|DMA_IFCR_CGIF3;
    armed=active=0;
}
static void fault(unsigned code)
{
    if (!g_gm.error) {
        g_gm.error=code; g_gm.dma_flags=DMA1->ISR; g_gm.spi_status=SPI1->SR;
    }
    GmStop();
}
static void arm(void)
{
    SPI1->CR2=0;
    DMA1_Channel2->CCR=0; DMA1_Channel3->CCR=0;
    SPI1->CR1 &= ~(uint32_t)SPI_CR1_SPE;
    (void)SPI1->DR; (void)SPI1->SR;
    DMA1->IFCR=DMA_IFCR_CGIF2|DMA_IFCR_CGIF3;
    memcpy(tx,advertised,64); tx[64]=0;
    DMA1_Channel2->CPAR=(uint32_t)&SPI1->DR;
    DMA1_Channel2->CMAR=(uint32_t)rx[produced%4U];
    DMA1_Channel2->CNDTR=65;
    DMA1_Channel2->CCR=DMA_CCR1_MINC|DMA_CCR1_PL_1|DMA_CCR1_TEIE|DMA_CCR1_EN;
    DMA1_Channel3->CPAR=(uint32_t)&SPI1->DR;
    DMA1_Channel3->CMAR=(uint32_t)tx;
    DMA1_Channel3->CNDTR=65;
    DMA1_Channel3->CCR=DMA_CCR1_MINC|DMA_CCR1_PL_1|DMA_CCR1_DIR|DMA_CCR1_TEIE|DMA_CCR1_EN;
    armed=1;
    SPI1->CR2=SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN|SPI_CR2_ERRIE;
    SPI1->CR1 |= SPI_CR1_SPE;
}
int GmInit(void)
{
    const IRQn_Type irqs[]={EXTI4_IRQn,DMA1_Channel2_IRQn,DMA1_Channel3_IRQn,SPI1_IRQn};
    unsigned i;
    GPIO_InitTypeDef pin;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOB|
                          RCC_APB2Periph_AFIO|RCC_APB2Periph_SPI1,ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1,ENABLE);
    GPIOB->BRR=GPIO_Pin_8;
    pin.GPIO_Pin=GPIO_Pin_8; pin.GPIO_Speed=GPIO_Speed_50MHz; pin.GPIO_Mode=GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB,&pin);
    GmStop();
    memset((void *)&g_gm,0,sizeof(g_gm));
    memset(advertised,0,sizeof(advertised));
    produced=consumed=0;
    pin.GPIO_Pin=GPIO_Pin_4; pin.GPIO_Mode=GPIO_Mode_IPU; GPIO_Init(GPIOA,&pin);
    pin.GPIO_Pin=GPIO_Pin_5|GPIO_Pin_7; pin.GPIO_Mode=GPIO_Mode_IN_FLOATING; GPIO_Init(GPIOA,&pin);
    pin.GPIO_Pin=GPIO_Pin_6; pin.GPIO_Mode=GPIO_Mode_AF_PP; GPIO_Init(GPIOA,&pin);
    SPI1->CR1=0; /* Slave, hardware NSS, mode 0, 8 bit, MSB first. */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA,GPIO_PinSource4);
    EXTI->PR=EXTI_Line4; EXTI->RTSR|=EXTI_Line4;
    EXTI->FTSR|=EXTI_Line4; EXTI->IMR|=EXTI_Line4;
    for (i=0;i<sizeof(irqs)/sizeof(irqs[0]);++i) {
        NVIC_ClearPendingIRQ(irqs[i]); NVIC_SetPriority(irqs[i],1U); NVIC_EnableIRQ(irqs[i]);
    }
    if (!(GPIOA->IDR&GPIO_Pin_4)) { fault(1); return -1; }
    arm();
    return 0;
}
int GmReply(const uint8_t frame[64],int result_ready)
{
    uint32_t mask=__get_PRIMASK();
    int result=0;
    __disable_irq();
    if (!g_gm.error) {
        memcpy(advertised,frame,64);
        /* Only the result phase may rearm an idle peripheral. The master is
         * silent here until READY. START changes take effect after the next CS. */
        if (result_ready) {
            if (active || !(GPIOA->IDR&GPIO_Pin_4)) { result=-1; }
            else { arm(); GPIOB->BSRR=GPIO_Pin_8; }
        }
    } else { result=-1; }
    __set_PRIMASK(mask);
    return result;
}
int GmTake(uint8_t frame[64])
{
    if (g_gm.error) { return -1; }
    if (produced==consumed) { return 0; }
    memcpy(frame,rx[consumed%4U],64);
    ++consumed;
    return 1;
}
void GmCSIRQ(void)
{
    uint32_t status, flags;
    unsigned count;
#if !THREE_BOARD_IP570_DRIVE
    uint16_t started, duration;
#endif
    if (!(EXTI->PR&EXTI_Line4)) { return; }
    EXTI->PR=EXTI_Line4;
    if (g_gm.error) { return; }
    if (!(GPIOA->IDR&GPIO_Pin_4)) {
        GPIOB->BRR=GPIO_Pin_8;
        if (!armed || active) {
            g_gm.cs_fault_kind=armed?2U:1U;
            g_gm.cs_rx_left=DMA1_Channel2->CNDTR;
            fault(2); return;
        }
        active=1; return;
    }
    if (!active) {
        /* Both edges of a short idle pulse may coalesce into one EXTI.
         * Only a completely idle interface may stay armed. Never consume,
         * rearm, clear READY or change any deadline on this path. */
        status=SPI1->SR; flags=DMA1->ISR;
        if (armed && (SPI1->CR1&SPI_CR1_SPE) &&
            (DMA1_Channel2->CCR&DMA_CCR1_EN) && (DMA1_Channel3->CCR&DMA_CCR1_EN) &&
            !(flags&(DMA_ISR_TEIF2|DMA_ISR_TEIF3)) &&
            !(status&(SPI_SR_BSY|SPI_SR_RXNE|SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR)) &&
            DMA1_Channel2->CNDTR==65U && DMA1_Channel3->CNDTR>=63U &&
            (GPIOA->IDR&GPIO_Pin_4)) {
            ++g_gm.idle_cs_edges;
            return;
        }
        g_gm.cs_fault_kind=3U;
        g_gm.cs_rx_left=DMA1_Channel2->CNDTR;
        fault(2); return;
    }
#if !THREE_BOARD_IP570_DRIVE
    started=Timebase_Microseconds();
#endif
    DMA1_Channel2->CCR &= ~(uint32_t)DMA_CCR1_EN;
    __DSB();
    count=65U-DMA1_Channel2->CNDTR;
    status=SPI1->SR; flags=DMA1->ISR;
    if (flags&(DMA_ISR_TEIF2|DMA_ISR_TEIF3)) { fault(3); return; }
    if (status&(SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR)) { fault(4); return; }
    if (status&SPI_SR_RXNE) {
        if (count>=65U) { fault(5); return; }
        rx[produced%4U][count++]=(uint8_t)SPI1->DR;
    }
    g_gm.received=count;
    if (count!=64U) { fault(5); return; }
    ++produced; ++g_gm.transactions;
    active=0;
    if (produced-consumed>=4U) { fault(6); return; }
    arm(); /* Re-arm in IRQ, independently of dealer/main-loop work. */
#if !THREE_BOARD_IP570_DRIVE
    duration=(uint16_t)(Timebase_Microseconds()-started);
    if (duration>g_gm.max_rearm_us) { g_gm.max_rearm_us=duration; }
#endif
}
void GmDmaIRQ(void)
{
    uint32_t flags=DMA1->ISR;
    DMA1->IFCR=DMA_IFCR_CGIF2|DMA_IFCR_CGIF3;
    if (flags&(DMA_ISR_TEIF2|DMA_ISR_TEIF3)) { fault(3); }
}
void GmErrorIRQ(void)
{
    if (SPI1->SR&(SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR)) { fault(4); }
}
