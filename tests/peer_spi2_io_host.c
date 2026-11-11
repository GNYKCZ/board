#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "peer_spi2.h"

GPIO_TypeDef gpio_a, gpio_b;
SPI_TypeDef spi2;
USART_TypeDef uart2;
DMA_TypeDef dma1;
DMA_Channel_TypeDef channels[8];
EXTI_TypeDef exti;
AFIO_TypeDef afio;
static uint8_t bytes[WIRE_P2_COMPACT_MAX_BYTES];

static void reset(void)
{
    memset(&spi2,0,sizeof(spi2)); memset(&dma1,0,sizeof(dma1));
    memset(channels,0,sizeof(channels)); memset(&exti,0,sizeof(exti));
    gpio_b.IDR=GPIO_Pin_12;
    assert(PeerSPI2_Init()==0);
}
static void select_bus(void)
{
    assert(g_peer_spi2.state==PEER_SPI2_ARMED);
    assert(gpio_a.BSRR==GPIO_Pin_8 && (spi2.CR1 & SPI_CR1_SPE));
    assert((channels[4].CCR & DMA_CCR1_EN) && (channels[5].CCR & DMA_CCR1_EN));
    gpio_b.IDR=0U; exti.PR=EXTI_Line12;
    PeerSPI2_CSIRQ();
    assert(g_peer_spi2.state==PEER_SPI2_ACTIVE && gpio_a.BRR==GPIO_Pin_8);
}
static void end_bus(unsigned clocked,unsigned pending_tail)
{
    channels[4].CNDTR-=clocked-pending_tail;
    spi2.SR=pending_tail?SPI_SR_RXNE:0U; spi2.DR=0xA5U;
    gpio_b.IDR=GPIO_Pin_12; exti.PR=EXTI_Line12;
    PeerSPI2_CSIRQ();
}
static void stopped(void)
{
    assert(!(channels[4].CCR & DMA_CCR1_EN) && !(channels[5].CCR & DMA_CCR1_EN));
    assert(!(spi2.CR1 & SPI_CR1_SPE) && spi2.CR2==0U && gpio_a.BRR==GPIO_Pin_8);
}
int main(void)
{
    const unsigned commands[]={WIRE_P2_COMPACT_OVERHEAD, BOOT_BYTES, WIRE_P2_COMPACT_MAX_BYTES};
    const unsigned replies[]={WIRE_P2_COMPACT_STATUS_BYTES, WIRE_P2_COMPACT_RESULT_BYTES, GW_P2_BOOT_BYTES};
    unsigned i,tail;
    for (tail=0U;tail<2U;++tail) {
#if THREE_BOARD_IP570_STATE3
        reset(); assert(PeerSPI2_Receive()==0); select_bus(); end_bus(WIRE_P2_DRIVE_SHARE_BYTES,tail);
        assert(g_peer_spi2.state==PEER_SPI2_DONE && g_peer_spi2.received==WIRE_P2_DRIVE_SHARE_BYTES);
        if (tail) { assert(PeerSPI2_Data()[WIRE_P2_DRIVE_SHARE_BYTES-1U]==0xA5U); }
        stopped(); assert(PeerSPI2_Release()==0);
#endif
        for (i=0U;i<3U;++i) {
            reset(); assert(PeerSPI2_Receive()==0); select_bus(); end_bus(commands[i],tail);
            assert(g_peer_spi2.state==PEER_SPI2_DONE && g_peer_spi2.received==commands[i]);
            if (tail) { assert(PeerSPI2_Data()[commands[i]-1U]==0xA5U); }
            stopped(); assert(PeerSPI2_Release()==0);
            reset(); assert(PeerSPI2_Send(bytes,replies[i])==0); select_bus();
            dma1.ISR=DMA_ISR_TCIF5; PeerSPI2_TxIRQ(); /* TX DMA alone cannot commit. */
            assert(g_peer_spi2.state==PEER_SPI2_ACTIVE);
            dma1.ISR=0U; end_bus(replies[i],tail);
            assert(g_peer_spi2.state==PEER_SPI2_DONE && g_peer_spi2.received==replies[i]);
            stopped(); assert(PeerSPI2_Release()==0);
        }
    }
    for (i=0U;i<3U;++i) {
        reset(); assert(PeerSPI2_Send(bytes,replies[i])==0); select_bus(); end_bus(replies[i]-1U,0U);
        assert(g_peer_spi2.state==PEER_SPI2_FAULT && g_peer_spi2.error==PEER_SPI2_LENGTH);
        stopped(); assert(PeerSPI2_Release()==-1);
        reset(); assert(PeerSPI2_Send(bytes,replies[i])==0); select_bus(); end_bus(replies[i]+1U,0U);
        assert(g_peer_spi2.error==PEER_SPI2_LENGTH); stopped();
    }
    reset(); assert(PeerSPI2_Listen(bytes)==0); select_bus(); end_bus(BOOT_BYTES,1U);
    assert(g_peer_spi2.state==PEER_SPI2_DONE && g_peer_spi2.received==BOOT_BYTES && !g_peer_spi2.transmitting);
    reset(); assert(PeerSPI2_Receive()==0); select_bus(); end_bus(18U,0U);
    assert(g_peer_spi2.error==PEER_SPI2_LENGTH); stopped();
    reset(); assert(PeerSPI2_Receive()==0); select_bus();
    channels[4].CNDTR=0U; dma1.ISR=DMA_ISR_TCIF4; PeerSPI2_RxIRQ();
    assert(g_peer_spi2.error==PEER_SPI2_LENGTH); stopped();
    reset(); assert(PeerSPI2_Receive()==0); select_bus(); dma1.ISR=DMA_ISR_TEIF5;
    PeerSPI2_TxIRQ(); assert(g_peer_spi2.error==PEER_SPI2_DMA); stopped();
    spi2.SR=SPI_SR_OVR; PeerSPI2_ErrorIRQ(); assert(g_peer_spi2.error==PEER_SPI2_DMA);
    reset(); assert(PeerSPI2_Receive()==0); select_bus();
    spi2.SR=SPI_SR_OVR; PeerSPI2_ErrorIRQ(); assert(g_peer_spi2.error==PEER_SPI2_BUS); stopped();
    reset(); gpio_b.IDR=0U; assert(PeerSPI2_Receive()==-1); /* Never arm under CS. */
    reset(); assert(PeerSPI2_Receive()==0); select_bus(); PeerSPI2_Stop();
    gpio_b.IDR=GPIO_Pin_12; exti.PR=EXTI_Line12; PeerSPI2_CSIRQ();
    dma1.ISR=DMA_ISR_TCIF4|DMA_ISR_TCIF5; PeerSPI2_RxIRQ(); PeerSPI2_TxIRQ();
    assert(g_peer_spi2.state==PEER_SPI2_IDLE); stopped();
    puts("P2 actual SPI2: command/reply lengths, final RXNE tail, short/extra reads, DMA/SPI faults, CS and late IRQ passed");
    return 0;
}
