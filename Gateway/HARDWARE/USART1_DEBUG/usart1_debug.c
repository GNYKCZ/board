#include "usart1_debug.h"
#include "gateway_config.h"
#include "stm32f10x.h"
#include "records.h"
#include "three_board_test.h"
#include "timebase.h"
#include "gateway.h"

int USART1Debug_Init(void)
{
#if GW_ENABLE_USART1_DEBUG
    GPIO_InitTypeDef pin;
    USART_InitTypeDef uart;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);
    GPIO_StructInit(&pin);
    pin.GPIO_Speed = GPIO_Speed_10MHz;
    pin.GPIO_Pin = GPIO_Pin_9;
    pin.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &pin);
    pin.GPIO_Pin = GPIO_Pin_10;
    pin.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &pin);
    USART_DeInit(USART1);
    USART_StructInit(&uart);
    uart.USART_BaudRate = GW_USART1_DEBUG_BAUD;
    USART_Init(USART1, &uart);
    USART_Cmd(USART1, ENABLE);
#endif
    return 0;
}


#if GW_ENABLE_USART1_DEBUG
static char line[128];
static unsigned sent,length,quiet,manual,start_reply;
static int start_result;
static uint32_t last_tick,last_status=~0U,last_phase=~0U,last_done=~0U,last_error=~0U;
static void text(const char *s)
{
    while (*s && length<sizeof(line)-2U) { line[length++]=*s++; }
}
static void number(uint32_t value)
{
    char reversed[10]; unsigned used=0U;
    do { reversed[used++]=(char)('0'+value%10U); value/=10U; } while (value);
    while (used && length<sizeof(line)-2U) { line[length++]=reversed[--used]; }
}
static const char *phase_name(unsigned phase)
{
    static const char *const names[]={"OFF","BIND","PRELOAD","READY","ROUND","APPLY","REFILL","DONE","STOPPED","FAULT"};
    return phase<sizeof(names)/sizeof(names[0])?names[phase]:"UNKNOWN";
}
static void end_line(void) { line[length++]='\r'; line[length++]='\n'; }
static void make_status(void)
{
    uint32_t status=g_gateway_records.status;
    unsigned phase=status==GW_FAIL?g_gateway_business_records.fault_phase:g_gateway_business_records.phase;
    sent=length=0U;
    text("G ");
    if (status==GW_READY) {
        text("IDLE");
    } else {
        if (status==GW_FAIL) { text(g_gateway_records.first_error<=3U?"INIT FAIL":"FAIL"); }
        else if (status==GW_PASS) { text("PASS"); }
        else if (g_gateway_records.public_completed==0U && phase<=GW_FLOW_READY) {
            text(phase==GW_FLOW_READY?"READY":"STARTUP");
        } else { text("RUN"); }
        text(" stage="); text(phase_name(phase));
        text(" done="); number(g_gateway_records.public_completed);
        text(" err="); number(g_gateway_records.first_error);
        if (status==GW_FAIL) { text(" pending="); number(g_gateway_business_records.pending_mask); }
    }
    end_line();
    last_status=status; last_phase=g_gateway_business_records.phase;
    last_done=g_gateway_records.public_completed; last_error=g_gateway_records.first_error;
    last_tick=g_gateway_ms;
}
static int make_progress(void)
{
    static const char *const messages[]={"", "CONNECTING P1", "P1 CONNECTION COMPLETE",
        "CONNECTING P2", "P2 CONNECTION COMPLETE", "P1-P2 HANDSHAKE COMPLETE",
        "BUSINESS PREPARATION COMPLETE; READY; SEND S", "REPLAY STARTED", "REPLAY COMPLETE",
        "RUN COMPLETE: PASS", "RUN COMPLETE: FAIL", "STARTUP RETRY; WAITING FOR BOARDS",
        "INIT OK; AUTO CONNECT"};
    unsigned event=Records_NextProgress();
    if (!event || event>=sizeof(messages)/sizeof(messages[0])) { return 0; }
    sent=length=0U; text("G "); text(messages[event]);
    if (event==PROGRESS_INIT) { text("; READY=PA"); number(GW_P2_READY_PIN_NUMBER); text(" SPI2="); number(GW_SPI2_HZ); }
    end_line();
    return 1;
}
static void make_legacy_status(void)
{
    static const char hex[]="0123456789abcdef";
    uint32_t values[5]; unsigned i,j;
    values[0]=g_gateway_records.status; values[1]=g_gateway_records.first_error;
    values[2]=g_gateway_records.public_completed; values[3]=g_gateway_records.dealer_completed;
    values[4]=g_gateway_records.uart_completed;
    sent=length=0U; text("G");
    for (i=0U;i<5U;++i) {
        text(" ");
        for (j=8U;j>0U;--j) { line[length++]=hex[(values[i]>>((j-1U)*4U))&15U]; }
    }
    end_line();
}
#endif
void USART1Debug_Poll(void)
{
#if GW_ENABLE_USART1_DEBUG
    uint32_t sr=USART1->SR;
    if (sr & (USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        uint8_t command=(uint8_t)USART1->DR;
        if (!(sr & (USART_SR_ORE|USART_SR_FE|USART_SR_NE))) {
            if (command=='D' && !Records_ExportBusy() && Records_ExportStart()==0) {
                /* An already shifted text prefix may still be on the wire.
                 * The PC collector synchronizes on GDUMP001 before the packet. */
                quiet=1U; sent=length=manual=start_reply=0U;
            }
#if GW_TEST_THREE_BOARD
            if (command=='S' && !Records_ExportBusy()) {
                start_result=ThreeBoardTest_Start(g_gateway_ms);
                start_reply=1U; quiet=0U;
            }
#endif
            if (command=='d' && !Records_ExportBusy()) { manual=1U; }
        }
    }
    if (!Records_ExportBusy() && sent==length) {
        if (start_reply) {
            sent=length=0U; text(start_result==0?"G START ACCEPTED; CHECKING LINKS":"G START REJECTED; WAIT FOR READY"); end_line(); start_reply=0U;
        } else if (manual) { make_legacy_status(); manual=0U; }
        else if (GW_ENABLE_AUTO_PROGRESS && !quiet && make_progress()) { /* Preserve each milestone. */ }
        else if (GW_ENABLE_AUTO_PROGRESS && !quiet && (last_status!=g_gateway_records.status ||
            last_phase!=g_gateway_business_records.phase || last_done!=g_gateway_records.public_completed ||
            last_error!=g_gateway_records.first_error) &&
            (last_status==~0U || (uint32_t)(g_gateway_ms-last_tick)>=250U)) { make_status(); }
    }
    if (USART1->SR & USART_SR_TXE) {
        uint8_t byte;
        if (Records_ExportNext(&byte)) { USART1->DR=byte; }
        else if (sent<length) { USART1->DR=(uint8_t)line[sent++]; }
    }
#endif
}
