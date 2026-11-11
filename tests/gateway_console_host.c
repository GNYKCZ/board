#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "stm32f10x.h"
#include "usart1_debug.h"
#include "records.h"
#include "gateway.h"
#include "wire.h"
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
#include "hardware_links.h"
#include "motor_test.h"
#include "spi1_m.h"
volatile MotorTestDiagnostics g_motor_test;
MotorTiming g_motor_timing, g_motor_first_failure;
const char *g_motor_startup_retry="none";
volatile GmDiagnostics g_gm;
static unsigned virtual_us;
int MotorTest_KeyReady(void) { return g_motor_test.ready; }
int MotorTest_Start(uint32_t now) { (void)now; return -1; }
enum GatewayFlow Gateway_State(void) { return (enum GatewayFlow)g_gateway_business_records.phase; }
GatewayBootIssue GatewayLinks_BootIssue(void) { GatewayBootIssue issue={0}; return issue; }
GatewayBootIssue GatewayLinks_BootRetry(void)
{
    GatewayBootIssue issue={"peer_rejected",2U,2U,0U,32U};
    return issue;
}
GatewayBootIssue GatewayLinks_FirstReadyLoss(void) { GatewayBootIssue issue={0}; return issue; }
unsigned GatewayLinks_BootStage(void) { return 0U; }
void USART1_IRQHandler(void);
#endif
GPIO_TypeDef gpio_a,gpio_b;
SPI_TypeDef spi2;
USART_TypeDef uart2;
DMA_TypeDef dma1;
DMA_Channel_TypeDef channels[8];
EXTI_TypeDef exti;
AFIO_TypeDef afio;
volatile uint32_t g_gateway_ms;
static unsigned starts,used;
static unsigned char output[60000];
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
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
    if (uart2.DR>=256U) { USART1_IRQHandler(); }
#endif
    if (uart2.DR<256U) { assert(used<sizeof(output)-1U); output[used++]=(uint8_t)uart2.DR; output[used]=0; }
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
    virtual_us+=87U; g_gateway_ms=virtual_us/1000U;
#else
    ++g_gateway_ms;
#endif
}
static void pump(unsigned count) { while (count--) { tick(0U); } }
static void save(const char *name,const void *bytes,size_t length)
{
    FILE *file=fopen(name,"wb"); assert(file); assert(fwrite(bytes,1,length,file)==length); fclose(file);
}
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
int main(void)
{
    unsigned before, i, packet_start, trace_start;
    Records_Init(); g_gateway_records.status=GW_RUNNING;
    g_gateway_business_records.phase=GW_FLOW_READY;
    g_motor_test.ready=1; g_motor_test.session=42;
    assert(USART1Debug_Init()==0);
    Records_Progress(PROGRESS_INIT);
    Records_Progress(PROGRESS_CONNECT_P1);
    Records_Progress(PROGRESS_M_OK);
    Records_Progress(PROGRESS_P1_OK);
    Records_Progress(PROGRESS_CONNECT_P2);
    Records_Progress(PROGRESS_P2_OK);
    Records_Progress(PROGRESS_PEER_OK);
    Records_Progress(PROGRESS_PREPARED); pump(2000);
    assert(strstr((char *)output,"G CONNECTING P1\r\n"
        "G M SPI HANDSHAKE COMPLETE; MOTOR DISABLED\r\n"
        "G P1 CONNECTION COMPLETE\r\nG CONNECTING P2\r\n"
        "G P2 CONNECTION COMPLETE\r\nG P1-P2 HANDSHAKE COMPLETE\r\n"));
    assert(strstr((char *)output,"FOUR BOARDS READY; PRESS M KEY PA5"));
#if GW_STATE3_DISPLAY_TRACE
    assert(strstr((char *)output,"CSV4 MM DEGx100 Vx10"));
#endif
    Records_Progress(PROGRESS_LINK_RETRY); pump(2000U);
    assert(strstr((char *)output,"G STARTUP RETRY; WAITING FOR BOARDS"
        " cause=peer_rejected peer=2 stage=2 state=0 error=32\r\n"));
    before=used; g_motor_test.previews=400U; pump(10000);
    assert(used==before); /* 等待期间只保留一条按键提示。 */
    g_motor_test.m_fault=2U; g_motor_test.m_state=9U;
    g_motor_test.m_adc_detail=6U|(32U<<8)|(2U<<16);
    tick('m'); pump(4000U);
    assert(strstr((char *)output,"mfault=2 mstate=9 adc=6 dma_left=32 adc2_sr=2"));
    g_motor_test.m_fault=0U; g_motor_test.m_adc_detail=0U;
    g_motor_first_failure.flags=MOTOR_TIMING_PREVIEW|MOTOR_TIMING_START|MOTOR_TIMING_ACK|MOTOR_TIMING_READY;
    g_motor_first_failure.seq=73; g_motor_first_failure.ack_row=4;
    g_motor_first_failure.init_stage=5; g_motor_first_failure.init_ticks[3]=64500;
    g_motor_first_failure.preview_tick=65000; g_motor_first_failure.start_tick=464;
    g_motor_first_failure.ack_tick=52000; g_motor_first_failure.ready_tick=59000;
    tick('t'); pump(8000U);
    assert(strstr((char *)output,"GT START frozen=1 flags=15") && strstr((char *)output,"sync_us=1000"));
    assert(strstr((char *)output,"GT LINK stage=5") && strstr((char *)output,"p1_ack_tick=64500"));
    assert(strstr((char *)output,"GT ROUND row=4") && strstr((char *)output,"ack_ready_us=7000"));
    trace_start=before=used;
    for (i=0U;i<200U;++i) {
        unsigned slot=i%24U;
#if GW_STATE3_DISPLAY_TRACE
        g_motor_test.trace[slot].applied_deci_mv=18265;
        g_motor_test.y[slot][0]=5573; g_motor_test.y[slot][1]=-348;
#else
        g_motor_test.trace[slot].applied_mv=1998;
#if !THREE_BOARD_IP570_STATE3 || GW_STATE3_FULL_TRACE
        g_motor_test.y[slot][0]=655; g_motor_test.y[slot][1]=-131;
#endif
#endif
#if !THREE_BOARD_IP570_STATE3
        g_motor_test.u[slot]=INT64_C(2)<<32;
        g_motor_test.trace[slot].velocity[0]=-6553;
        g_motor_test.trace[slot].velocity[1]=1310;
        g_motor_test.trace[slot].pwm=1200;
        g_motor_test.trace[slot].supply_mv=12000;
        g_motor_test.trace[slot].limit_flags=2;
#endif
        g_motor_test.submitted_ms[slot]=g_gateway_ms;
        g_motor_test.published_ms[slot]=g_gateway_ms+5U;
        g_motor_test.ready_ms[slot]=g_gateway_ms+17U;
        g_motor_test.completed=i+1U;
        pump(220); /* 115200 波特率，每拍有足够时间发送完整一行。 */
        assert(used>before && !strstr((char *)output,"LOG GAP"));
        before=used;
    }
    {
        char *cursor=(char *)output+trace_start;
        unsigned lines=0U;
#if GW_STATE3_DISPLAY_TRACE
        const unsigned columns=4U;
        assert(strstr(cursor,"1,85.037,-30.424,18.265\n")==cursor);
#elif THREE_BOARD_IP570_STATE3 && GW_STATE3_FULL_TRACE
        const unsigned columns=4U;
        assert(strstr(cursor,"1,655,-131,1998\n")==cursor);
#elif THREE_BOARD_IP570_STATE3
        const unsigned columns=2U;
        assert(strstr(cursor,"1,1998\n")==cursor);
#else
        const unsigned columns=13U;
        assert(strstr(cursor,"1,9,-114,-99,1145,0,0,2000,1998,1200,12000,2,2\n")==cursor);
#endif
        while (*cursor) {
                double value;
            unsigned field;
            ++lines;
            for (field=0U;field<columns;++field) {
                int used_chars=0;
                assert(sscanf(cursor,"%lf%n",&value,&used_chars)==1);
                if (field==0U) { assert(value==(double)lines); }
                cursor+=used_chars;
                assert(*cursor==(field+1U==columns?'\n':','));
                ++cursor;
            }
        }
        assert(lines==200U);
    }
    Records_Fail(428U); g_gateway_business_records.fault_phase=GW_FLOW_APPLY;
    pump(200U); assert(strstr((char *)output,"F 428 5 200 0 0\r\n"));
    Records_Freeze(); packet_start=used; tick('D'); pump(GW_EXPORT_BYTES+10U);
    save("g-drive-console.raw",output,used);
    assert(!memcmp(output+packet_start,"GDUMP001",8U));
    before=used; pump(1000); assert(used==before);
    save("g-drive-console.raw",output,used);
    puts("PASS: one READY prompt, consecutive trace rows, CSV with LF, TX IRQ and quiet binary export");
    return 0;
}
#else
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
#endif
