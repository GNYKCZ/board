#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "stm32f10x.h"
#include "usart1_debug.h"
#include "records.h"
#include "gateway.h"
#include "wire.h"
GPIO_TypeDef gpio_a,gpio_b;
SPI_TypeDef spi2;
USART_TypeDef uart2;
DMA_TypeDef dma1;
DMA_Channel_TypeDef channels[8];
EXTI_TypeDef exti;
AFIO_TypeDef afio;
volatile uint32_t g_gateway_ms;
static unsigned starts,used;
static unsigned char output[12000];
int ThreeBoardTest_Start(uint32_t now)
{
    (void)now; ++starts; g_gateway_records.status=GW_RUNNING;
    g_gateway_business_records.phase=GW_FLOW_BIND;
    return 0;
}
static void tick(unsigned command)
{
    uart2.SR=USART_SR_TXE|(command?USART_SR_RXNE:0U);
    uart2.DR=256U+command;
    USART1Debug_Poll();
    if (uart2.DR<256U) { assert(used<sizeof(output)-1U); output[used++]=(uint8_t)uart2.DR; output[used]=0; }
    ++g_gateway_ms;
}
static void pump(unsigned count) { while (count--) { tick(0U); } }
static void save(const char *name,const void *bytes,size_t length)
{
    FILE *file=fopen(name,"wb"); assert(file); assert(fwrite(bytes,1,length,file)==length); fclose(file);
}
int main(void)
{
    unsigned before,packet_start;
    Records_Init(); g_gateway_records.status=GW_READY; Records_Progress(PROGRESS_INIT);
    assert(USART1Debug_Init()==0);
    tick(0U); tick('S'); /* S must work even while INIT text is pending. */
    assert(starts==1U); pump(600U);
#if GW_ENABLE_AUTO_PROGRESS
    assert(strstr((const char *)output,"INIT OK; AUTO CONNECT; READY=PA8"));
#endif
    assert(strstr((const char *)output,"G START ACCEPTED"));
#if GW_ENABLE_AUTO_PROGRESS
    assert(strstr((const char *)output,"stage=BIND"));
#endif
    {
        unsigned event;
        for (event=PROGRESS_CONNECT_P1;event<=PROGRESS_PASS;++event) { Records_Progress(event); }
        pump(1800U);
#if GW_ENABLE_AUTO_PROGRESS
        assert(strstr((const char*)output,"P1 CONNECTION COMPLETE"));
        assert(strstr((const char*)output,"P2 CONNECTION COMPLETE"));
        assert(strstr((const char*)output,"P1-P2 HANDSHAKE COMPLETE"));
        assert(strstr((const char*)output,"BUSINESS PREPARATION COMPLETE; READY; SEND S"));
        assert(strstr((const char*)output,"REPLAY STARTED"));
        assert(strstr((const char*)output,"REPLAY COMPLETE"));
        assert(strstr((const char*)output,"RUN COMPLETE: PASS"));
#endif
    }
    g_gateway_business_records.fault_phase=GW_FLOW_BIND;
    Records_Fail(103U); pump(500U);
#if GW_ENABLE_AUTO_PROGRESS
    assert(strstr((const char *)output,"G FAIL stage=BIND done=0 err=103"));
#endif
    tick('d'); pump(100U);
    assert(strstr((const char *)output,"G 00000004 00000067 00000000 00000000 00000000"));
    Records_Freeze(); tick('d'); pump(3U); /* Deliberately leave a partial text line. */
    packet_start=used; tick('D');
    assert(Records_ExportBusy());
    tick('S'); assert(starts==1U); /* No restart while exporting immutable records. */
    pump(2400U);
    assert(used-packet_start==GW_EXPORT_BYTES);
    assert(!memcmp(output+packet_start,"GDUMP001",8U));
    assert(output[packet_start+8U]==3U);
    assert(wire_crc16_ccitt_false(output+packet_start+13U,GW_RECORD_BYTES)==
        ((unsigned)output[used-2U]<<8|output[used-1U]));
    save("g-console.raw",output,used);
    save("g-console.packet",output+packet_start,GW_EXPORT_BYTES);
    before=used; pump(500U); assert(used==before); /* Auto text stays quiet. */
    tick('D'); pump(2400U);
    assert(used-before==GW_EXPORT_BYTES);
    assert(!memcmp(output+before,output+packet_start,GW_EXPORT_BYTES));
    puts("G actual console: INIT/progress/failure, S during text, legacy d, clean repeatable D and export exclusion passed");
    return 0;
}
