#include "spi1_m.h"
#if LIVE52_COMPACT
#include "motor_remote.h"
#endif
#include "stm32f10x.h"
#include "timebase.h"
#include <string.h>

volatile GmDiagnostics g_gm;
static uint8_t rx[4][65], tx[65], advertised[64];
static volatile unsigned produced, consumed, active, armed;

#if LIVE52_GUARD
static volatile unsigned stopped, confirm_slot;
static uint8_t last_tx[64];
static volatile uint32_t last_sr, last_flags, last_rx_left, last_tx_left;
/* First failure only. Keep the image across subsequent HELLOs until reset. */
volatile struct {
    uint32_t reason, phase, row, status, flags, rx_left, tx_left, bytes;
    uint8_t rx[64], tx[64];
} g_gm_failure;

void GmFreeze(unsigned reason, unsigned phase, unsigned row)
{
    uint32_t key=__get_PRIMASK();
    unsigned n;
    __disable_irq();
    if (!g_gm_failure.reason) {
        g_gm_failure.phase=phase;
        g_gm_failure.row=row;
        g_gm_failure.status=active?SPI1->SR:last_sr;
        g_gm_failure.flags=active?DMA1->ISR:last_flags;
        g_gm_failure.rx_left=active?DMA1_Channel2->CNDTR:last_rx_left;
        g_gm_failure.tx_left=active?DMA1_Channel3->CNDTR:last_tx_left;
        n=active?65U-g_gm_failure.rx_left:g_gm.received;
        g_gm_failure.bytes=n;
        if (n>64U) { n=64U; }
        if (n) {
            memcpy((void *)g_gm_failure.rx,rx[(produced-(active?0U:1U))%4U],n);
            memcpy((void *)g_gm_failure.tx,active?tx:last_tx,n);
        }
        g_gm_failure.reason=reason;
    }
    __set_PRIMASK(key);
}
#endif

void GmStop(void)
{
#if LIVE52_GUARD
    stopped=1;
    EXTI->IMR &= ~(uint32_t)EXTI_Line4;
#endif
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
#if LIVE52_GUARD
        GmFreeze(code,0,0);
#endif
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
    pin.GPIO_Pin=GPIO_Pin_8;
    /* PB8 READY and PA6 MISO share this output speed. PA4/5/7 are inputs. */
#if LIVE52_MG_GPIO10
    pin.GPIO_Speed=GPIO_Speed_10MHz;
#else
    pin.GPIO_Speed=GPIO_Speed_50MHz;
#endif
    pin.GPIO_Mode=GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB,&pin);
    GmStop();
    memset((void *)&g_gm,0,sizeof(g_gm));
    memset(advertised,0,sizeof(advertised));
    produced=consumed=0;
#if LIVE52_GUARD
    stopped=confirm_slot=0;
    last_sr=last_flags=last_rx_left=last_tx_left=0;
#endif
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
#if LIVE52_GUARD
            if (stopped || active || confirm_slot || produced!=consumed ||
                !(GPIOA->IDR&GPIO_Pin_4) || (EXTI->PR&EXTI_Line4) ||
                (SPI1->SR&(SPI_SR_BSY|SPI_SR_RXNE|SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR)) ||
                (DMA1->ISR&(DMA_ISR_TEIF2|DMA_ISR_TEIF3))) { result=-1; }
            else {
#if LIVE52_SHARED_RETRY
                confirm_slot=(MrFrameType(frame)==MR_CONFIRM || MrFrameType(frame)==MR_RESEND_READ);
#else
                confirm_slot=(frame[3]==MR_CONFIRM);
#endif
                arm();
                GPIOB->BSRR=GPIO_Pin_8;
            }
#else
            if (active || !(GPIOA->IDR&GPIO_Pin_4)) { result=-1; }
            else { arm(); GPIOB->BSRR=GPIO_Pin_8; }
#endif
        }
    } else { result=-1; }
    __set_PRIMASK(mask);
    return result;
}
int GmTake(uint8_t frame[64])
{
    if (g_gm.error) { return -1; }
    if (produced==consumed) { return 0; }
#if LIVE52_COMPACT
    {
        const uint8_t *slot=rx[consumed%4U];
        unsigned n=MrFrameBytes(MrFrameType(slot));
        memcpy(frame,slot,n);
        memset(frame+n,0,64U-n);
    }
#else
    memcpy(frame,rx[consumed%4U],64);
#endif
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
#if LIVE52_GUARD
    if (stopped) { return; }
#endif
    if (g_gm.error) { return; }
    if (!(GPIOA->IDR&GPIO_Pin_4)) {
        GPIOB->BRR=GPIO_Pin_8;
        /* A second low sample cannot prove uninterrupted NSS. Even with
         * RX CNDTR still at 65 the first byte may already be shifting. */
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
#if LIVE52_GUARD
    /* Slave TX DMA is preloaded for 65 bytes. Only RX counts wire bytes. */
    {
        unsigned spins=16U;
        while ((SPI1->SR&SPI_SR_BSY) && --spins) { }
        if (!spins) { fault(7); return; }
    }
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
#if LIVE52_GUARD
    if (confirm_slot) {
        /* A one-way grant. MOSI only supplies dummy clocks, never a command.
         * Select this slot by local state, never by untrusted incoming type. */
        if (count!=MrFrameBytes(MR_CONFIRM)) { fault(5); return; }
        confirm_slot=0;
        memset(advertised,0,sizeof(advertised));
    } else {
        if (count<4U || count!=MrFrameBytes(MrFrameType(rx[produced%4U]))) { fault(5); return; }
        last_sr=status; last_flags=flags;
        last_rx_left=DMA1_Channel2->CNDTR; last_tx_left=DMA1_Channel3->CNDTR;
        memcpy(last_tx,tx,count);
        g_gm.received=count;
        ++produced;
    }
    ++g_gm.transactions;
#else
    g_gm.received=count;
#if LIVE52_COMPACT
    if (count<4U || count!=MrFrameBytes(MrFrameType(rx[produced%4U]))) { fault(5); return; }
#else
    if (count!=64U) { fault(5); return; }
#endif
    ++produced; ++g_gm.transactions;
#endif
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
#if LIVE52_GUARD
    /* fault() records the flags, then GmStop clears both channels. */
    if (flags&(DMA_ISR_TEIF2|DMA_ISR_TEIF3)) { fault(3); return; }
    DMA1->IFCR=DMA_IFCR_CGIF2|DMA_IFCR_CGIF3;
#else
    DMA1->IFCR=DMA_IFCR_CGIF2|DMA_IFCR_CGIF3;
    if (flags&(DMA_ISR_TEIF2|DMA_ISR_TEIF3)) { fault(3); }
#endif
}
void GmErrorIRQ(void)
{
    if (SPI1->SR&(SPI_SR_OVR|SPI_SR_MODF|SPI_SR_CRCERR)) { fault(4); }
}
