#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "stm32f10x.h"
GPIO_TypeDef gpio_a,gpio_b;
SPI_TypeDef spi1,spi2;
USART_TypeDef uart2;
DMA_TypeDef dma1;
DMA_Channel_TypeDef channels[8];
EXTI_TypeDef exti;
AFIO_TypeDef afio;
static uint16_t tick;
uint16_t Timebase_Microseconds(void) { return tick++; }
#include "../../HARDWARE/SPI1_M/spi1_m.c"

static void init(void)
{
    memset(&spi1,0,sizeof(spi1)); memset(channels,0,sizeof(channels));
    memset(&dma1,0,sizeof(dma1)); GPIOA->IDR=GPIO_Pin_4;
    assert(GmInit()==0);
}
static void cs_low(void)
{
    GPIOA->IDR=0; EXTI->PR=EXTI_Line4; GmCSIRQ();
}
static void cs_high(unsigned bytes)
{
    DMA1_Channel2->CNDTR=65-bytes;
    GPIOA->IDR=GPIO_Pin_4; EXTI->PR=EXTI_Line4; GmCSIRQ();
}
int main(void)
{
    unsigned i;
    uint8_t f[64],r[64];
    memset(f,0xab,64);
    init(); assert(armed && DMA1_Channel2->CNDTR==65);
    assert(GmReply(f,0)==0 && tx[0]==0);
    cs_low(); memcpy(rx[0],f,64); cs_high(64);
    assert(g_gm.error==0 && armed && tx[0]==0xab);
    assert(GmTake(r)==1 && memcmp(f,r,64)==0);
    memset(f,0xcd,64);
    assert(GmReply(f,1)==0 && tx[0]==0xcd && GPIOB->BSRR==GPIO_Pin_8);
    cs_low(); cs_high(64); assert(g_gm.error==0);
    init(); cs_low(); cs_high(63); assert(g_gm.error==5 && !armed);
    init(); cs_low(); cs_high(65); assert(g_gm.error==5);
    init(); cs_low(); DMA1->ISR=DMA_ISR_TEIF2; cs_high(64);
    assert(g_gm.error==3);
    init(); cs_low(); SPI1->SR=SPI_SR_OVR; cs_high(64);
    assert(g_gm.error==4);
    init(); cs_low(); assert(GmReply(f,1)==-1);
    init(); for(i=0;i<4;i++) { cs_low(); cs_high(64); }
    assert(g_gm.error==6);
    puts("PASS: SPI slave preload, mailbox, READY, short/long transfers, DMA/bus errors, active publication and queue overflow");
    return 0;
}
