/* Last modified: 2026-11-08 13:15:11 UTC+8. */
#include "usart1_debug.h"
#include "gateway_config.h"
#include "stm32f10x.h"
#include "records.h"
#include "three_board_test.h"
#include "timebase.h"
#include "gateway.h"
#include "../../../Common/inventory_trace.h"
#if GW_ENABLE_MOTOR_SPI
#include "motor_test.h"
#include "motor_remote.h"
#include "spi1_m.h"
#if THREE_BOARD_IP570_DRIVE
#include "hardware_links.h"
#endif
static unsigned motor_manual;
#if THREE_BOARD_IP570_DRIVE
static unsigned budget_manual;
#endif
#endif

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
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE && !IP570_B_OPENLOOP
    /* 逐拍文本由低优先级 TXE 中断发送，主循环继续计算和补料。 */
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_SetPriority(USART1_IRQn,6U);
#if IP570_EXPERIMENT_C
    USART1->CR1 |= USART_CR1_RXNEIE;
#endif
    NVIC_EnableIRQ(USART1_IRQn);
#endif
#endif
    return 0;
}

#if IP570_B_OPENLOOP
/* The PC verifies the B version over COM16 before arming M. No run command,
 * closed-loop scheduling, or periodic text is active on this target. */
void USART1Debug_Poll(void)
{
    static const char reply[]="GB,DIRECT,1\r\n";
    static unsigned sent=sizeof(reply)-1U;
    uint32_t sr=USART1->SR;
    if (sr&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
        uint8_t value=(uint8_t)USART1->DR;
        if (!(sr&(USART_SR_ORE|USART_SR_FE|USART_SR_NE)) &&
            value=='b' && sent==sizeof(reply)-1U) { sent=0; }
    }
    if (sent<sizeof(reply)-1U && (sr&USART_SR_TXE)) { USART1->DR=reply[sent++]; }
}
#elif IP570_EXPERIMENT_C
#include "experiment_c_serial.inc"
#else

#if GW_ENABLE_USART1_DEBUG
static char line[256];
static volatile unsigned sent,length;
static unsigned quiet,manual,start_reply;
static int start_result;
static uint32_t last_error=~0U;
#if GW_LIVE_REFILL_TRACE
static unsigned refill_manual;
#endif
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
static unsigned r3_manual;
#endif
#if !GW_ENABLE_MOTOR_SPI || !THREE_BOARD_IP570_DRIVE
static uint32_t last_tick,last_status=~0U,last_phase=~0U,last_done=~0U;
#endif
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
static uint32_t logged_steps, logged_session;
static unsigned timing_manual;
static unsigned startup_manual;
static MotorTiming timing_copy;
static unsigned timing_frozen;
#endif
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
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE && (!GW_STATE3_DISPLAY_TRACE || IP570_SCHEDULE_TELEMETRY || GW_IP570_MODEL_TRACE || GW_E3_DISTURBANCE)
static void signed_number(int32_t value)
{
    if (value<0) { text("-"); number(0U-(uint32_t)value); }
    else { number((uint32_t)value); }
}
#endif
#if !GW_ENABLE_MOTOR_SPI || !THREE_BOARD_IP570_DRIVE
static const char *phase_name(unsigned phase)
{
    static const char *const names[]={"OFF","BIND","PRELOAD","READY","ROUND","APPLY","REFILL","DONE","STOPPED","FAULT"};
    return phase<sizeof(names)/sizeof(names[0])?names[phase]:"UNKNOWN";
}
#endif
static void end_line(void) { line[length++]='\r'; line[length++]='\n'; }
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
static void timing_value(const char *label, uint32_t value)
{
    text(label); number(value);
}

static void make_timing(void)
{
    const MotorTiming *t=&timing_copy;
    sent=length=0U;
    if (timing_manual==3U) {
        timing_frozen=g_motor_first_failure.flags!=0U;
        timing_copy=timing_frozen?g_motor_first_failure:g_motor_timing;
        text("GT START");
        timing_value(" frozen=",timing_frozen); timing_value(" flags=",t->flags);
        timing_value(" session_hi=",t->session_hi); timing_value(" session_lo=",t->session_lo);
        timing_value(" seq=",t->seq); timing_value(" preview_ms=",t->preview_ms);
        timing_value(" preview_tick=",t->preview_tick); timing_value(" start_ms=",t->start_ms);
        timing_value(" start_tick=",t->start_tick);
        if ((t->flags&MOTOR_TIMING_START) && t->start_ms-t->preview_ms<65U) {
            timing_value(" sync_us=",(uint16_t)(t->start_tick-t->preview_tick));
        }
    } else if (timing_manual==2U) {
        text("GT LINK");
        timing_value(" stage=",t->init_stage);
        timing_value(" seed_tick=",t->init_ticks[0]);
        timing_value(" p2_lo_tick=",t->init_ticks[1]);
        timing_value(" p2_hi_tick=",t->init_ticks[2]);
        timing_value(" p1_ack_tick=",t->init_ticks[3]);
        timing_value(" p2_ready_tick=",t->init_ticks[4]);
        timing_value(" lo_tx=",t->init_attempts[0]); timing_value(" hi_tx=",t->init_attempts[1]);
        timing_value(" p1_tx=",t->init_attempts[2]); timing_value(" status_tx=",t->init_attempts[3]);
    } else {
        text("GT ROUND");
        timing_value(" row=",t->ack_row); timing_value(" ack_ms=",t->ack_ms);
        timing_value(" ack_tick=",t->ack_tick); timing_value(" ready_ms=",t->ready_ms);
        timing_value(" ready_tick=",t->ready_tick);
        if ((t->flags&MOTOR_TIMING_READY) && t->ready_ms-t->ack_ms<65U) {
            timing_value(" ack_ready_us=",(uint16_t)(t->ready_tick-t->ack_tick));
        }
        timing_value(" fault=",t->fault); timing_value(" mfault=",t->m_fault);
        timing_value(" spi=",t->spi_error); timing_value(" flow=",t->flow);
        timing_value(" idle_cs=",g_gm.idle_cs_edges);
        timing_value(" cs_fault=",g_gm.cs_fault_kind);
        timing_value(" cs_rx_left=",g_gm.cs_rx_left);
    }
    --timing_manual;
    end_line();
}
#endif
static void make_status(void)
{
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
    sent=length=0U; text("F ");
    number(g_gateway_records.first_error);
    text(" "); number(g_gateway_business_records.fault_phase);
    text(" "); number(g_motor_test.completed);
    text(" "); number(g_gateway_business_records.pending_mask);
    text(" "); number(g_motor_test.m_fault);
    end_line(); last_error=g_gateway_records.first_error;
#else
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
#if GW_ENABLE_MOTOR_SPI
            text(phase==GW_FLOW_READY?(MotorTest_KeyReady()?"READY":"WAIT_M"):"STARTUP");
#else
            text(phase==GW_FLOW_READY?"READY":"STARTUP");
#endif
        } else { text("RUN"); }
        text(" stage="); text(phase_name(phase));
        text(" done="); number(g_gateway_records.public_completed);
        text(" err="); number(g_gateway_records.first_error);
        if (status==GW_FAIL) { text(" pending="); number(g_gateway_business_records.pending_mask); }
    }
    end_line();
    last_error=g_gateway_records.first_error;
    last_status=status; last_phase=g_gateway_business_records.phase;
    last_done=g_gateway_records.public_completed;
    last_tick=g_gateway_ms;
#endif
}
static int make_progress(void)
{
    static const char *const messages[]={"", "CONNECTING P1", "P1 CONNECTION COMPLETE",
        "CONNECTING P2", "P2 CONNECTION COMPLETE", "P1-P2 HANDSHAKE COMPLETE",
        "BUSINESS PREPARATION COMPLETE; READY; SEND S", "REPLAY STARTED", "REPLAY COMPLETE",
        "RUN COMPLETE: PASS", "RUN COMPLETE: FAIL", "STARTUP RETRY; WAITING FOR BOARDS",
        "INIT OK; AUTO CONNECT", "M SPI HANDSHAKE COMPLETE; MOTOR DISABLED",
        "DRIVE ACTIVE; REAL PWM ACKNOWLEDGED", "M KEY START ACCEPTED; CHECKING LINKS",
        "STARTUP RETRY; WAITING FOR BOARDS"};
    unsigned event=Records_NextProgress();
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
    while (event==PROGRESS_KEY_START || event==PROGRESS_REPLAY_COMPLETE) {
        event=Records_NextProgress();
    }
#endif
    if (!event || event>=sizeof(messages)/sizeof(messages[0])) { return 0; }
    sent=length=0U; text("G ");
#if GW_ENABLE_MOTOR_SPI
#if IP570_SCHEDULE_TELEMETRY
    if (event==PROGRESS_REPLAY_START) {
        unsigned i;
        text("REPLAY STARTED");
        timing_value(" profile=",g_motor_test.profile);
        timing_value(" preview=",g_motor_test.initial_preview);
        timing_value(" session_hi=",g_motor_timing.session_hi);
        timing_value(" session_lo=",g_motor_timing.session_lo);
        for (i=0U;i<3U;++i) {
            text(" "); signed_number(g_motor_test.preview_state[i]);
        }
        end_line();
        return 1;
    }
#endif
#if LIVE52_BENCH
    if (event==PROGRESS_PREPARED || event==PROGRESS_DRIVE_ACTIVE || event==PROGRESS_INIT) {
        if (event==PROGRESS_INIT) { text("BENCH INIT"); }
        else if (event==PROGRESS_PREPARED) { text("FOUR BOARDS READY; BENCH"); }
        else { text("BENCH ACTIVE; VIRTUAL PWM"); }
        text("; MOTOR DISABLED; LINKS="); number(LIVE52_FAST_LINKS);
        end_line();
        return 1;
    }
#endif
    if (IP570_SCHEDULE_REPLAY && event==PROGRESS_DRIVE_ACTIVE) {
        text("REPLAY ACTIVE; VIRTUAL APPLICATION ACKNOWLEDGED");
        end_line();
        return 1;
    }
    if (event==PROGRESS_PREPARED) {
        text(THREE_BOARD_IP570_DRIVE?"FOUR BOARDS READY; PRESS M KEY PA5":"FOUR BOARDS READY; SEND S");
#if THREE_BOARD_IP570_VENDOR_MATCH == 8
        text("; PROFILE52 ACK CORRECTION FF0 TRAVEL200MM 12V");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 7
        text("; QX22500 R=3 S=0.15 M-FF520mV 12V");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 6
        text("; QX19500 R=3 S=0.15 M-FF520mV 12V");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 5
        text("; QX22000 12V REQUEST ONLY OBS19.8 R4");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 4
        text("; QX22000 12V REQUEST ONLY OBS24");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 3
        text("; QX22000 12V REQUEST ONLY");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 2
        text("; VENDOR VOLTAGE MATCH QX22000");
#elif THREE_BOARD_IP570_VENDOR_MATCH
        text("; VENDOR VOLTAGE MATCH");
#elif THREE_BOARD_IP570_QOMEGA400_S4
        text("; QX22000 QW400 R=3 S=4");
#elif THREE_BOARD_IP570_S4
        text("; QX22000 R=3 S=4");
#elif THREE_BOARD_IP570_QX20000
        text("; QX20000 R=3 S=6");
#elif THREE_BOARD_IP570_QX24000_R32
        text("; QX24000 R=3.2 S=6");
#elif THREE_BOARD_IP570_QX38000
        text("; QX38000");
#elif THREE_BOARD_IP570_VENDOR_AUG
        text("; VENDOR AUG S=0");
#if MR_LOW_SPEED_COMP
        text(" LOWSPEED");
#endif
#elif MR_LOW_SPEED_COMP
        text("; QX22000 LOWSPEED");
#endif
#if GW_DEADZONE_TRIM
        text("; QX22000 S=6 DEADZONE");
#endif
#if THREE_BOARD_IP570_S0
        text("; S=0");
#endif
    }
    else
#endif
    { text(messages[event]); }
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
    if (event==PROGRESS_LINK_RETRY) {
        GatewayBootIssue retry=GatewayLinks_BootRetry();
        text(" cause="); text(retry.event);
        timing_value(" peer=",retry.port);
        timing_value(" stage=",retry.stage);
        timing_value(" state=",retry.state);
        timing_value(" error=",retry.error);
    } else if (event==PROGRESS_RETRY) {
        text(" cause="); text(g_motor_startup_retry);
    }
#endif
    if (event==PROGRESS_INIT) {
#if THREE_BOARD_IP570_SHADOW
#if THREE_BOARD_IP570_DRIVE
#if THREE_BOARD_IP570_STATE3
#if THREE_BOARD_IP570_BDF2
        text("; BDF2 D10; CSV6 Q16 APPLIED REQ VBUS; PA5; UART2=");
#elif MR_LOW_SPEED_COMP
        text("; IP570 D10; CSV5 Q16; PA5; UART2=");
#elif GW_DEADZONE_TRIM
        text("; IP570 D10; CSV5 Q16 DZ; PA5; UART2=");
#elif GW_IP570_MODEL_TRACE
        text("; IP570 D10; CSV6 MM DEGx100 Vx10 REQmV APPLYus; PA5; UART2=");
#elif GW_STATE3_FULL_TRACE
        text("; IP570 D10; CSV4 MM DEGx100 Vx10; PA5; UART2=");
#else
        text("; IP570 D10; CSV2; PA5; UART2=");
#endif
        number(GW_USART2_BAUD);
#if GW_POSITION_INTEGRAL
        text("; POS-I");
#endif
#else
        text("; IP570 D10; CSV13; PA5");
#endif
#else
        text("; IP570 LIVE INPUT; MOTOR DISABLED");
#endif
#endif
        text("; READY=PA"); number(GW_P2_READY_PIN_NUMBER); text(" SPI2="); number(GW_SPI2_HZ);
        text(" STEPS="); number(THREE_RUN_STEPS); text(" PERIOD_MS=");
#if GW_ENABLE_MOTOR_SPI
        number(MR_PERIOD_US/1000U);
#else
        number(GW_TEST_PERIOD_MS);
#endif
#if THREE_BOARD_IP570
        text(" PROFILE=IP570-V");
#endif
#if THREE_BOARD_IP570_VENDOR_MATCH == 8
        text("; PROFILE52 ACK CORRECTION FF0 TRAVEL200MM 12V");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 7
        text("; QX22500 R=3 S=0.15 M-FF520mV 12V");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 6
        text("; QX19500 R=3 S=0.15 M-FF520mV 12V");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 5
        text("; QX22000 12V REQUEST ONLY OBS19.8 R4");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 4
        text("; QX22000 12V REQUEST ONLY OBS24");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 3
        text("; QX22000 12V REQUEST ONLY");
#elif THREE_BOARD_IP570_VENDOR_MATCH == 2
        text("; VENDOR VOLTAGE MATCH QX22000");
#elif THREE_BOARD_IP570_VENDOR_MATCH
        text("; VENDOR VOLTAGE MATCH");
#elif THREE_BOARD_IP570_QOMEGA400_S4
        text("; QX22000 QW400 R=3 S=4");
#elif THREE_BOARD_IP570_S4
        text("; QX22000 R=3 S=4");
#endif
    }
    end_line();
    return 1;
}
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
#if GW_STATE3_DISPLAY_TRACE && !IP570_SCHEDULE_TELEMETRY
static void trace_fixed3(int64_t milli)
{
    uint64_t magnitude=(uint64_t)(milli<0?-milli:milli);
    unsigned fraction=(unsigned)(magnitude%1000U);
    text(milli<0?",-":",");
    number((uint32_t)(magnitude/1000U));
    text(".");
    if (fraction<100U) { text("0"); }
    if (fraction<10U) { text("0"); }
    number(fraction);
}
static int64_t trace_scale_q16(int32_t value, int32_t scale)
{
    int64_t scaled=(int64_t)value*scale;
    return (scaled+(scaled<0?-32768:32768))/65536;
}
#endif
#if !GW_STATE3_DISPLAY_TRACE || IP570_SCHEDULE_TELEMETRY || GW_IP570_MODEL_TRACE || GW_E3_DISTURBANCE
static void trace_number(int32_t value)
{
    text(","); signed_number(value);
}
#endif
static int make_trace(void)
{
    uint32_t count=g_motor_test.completed;
    unsigned slot;
    const volatile MotorTrace *trace;
    if (logged_session!=(uint32_t)g_motor_test.session) {
        logged_session=(uint32_t)g_motor_test.session; logged_steps=0U;
    }
    if (logged_steps>=count || g_gateway_business_records.phase==GW_FLOW_ROUND ||
        g_gateway_business_records.phase==GW_FLOW_APPLY) { return 0; }
    if (count-logged_steps>24U) {
        sent=length=0U; text("G LOG GAP "); number(count-logged_steps-24U); end_line();
        logged_steps=count-24U;
        return 1;
    }
    slot=logged_steps%24U;
    if (!g_motor_test.ready_ms[slot] && logged_steps+1U<MR_MAX_STEPS &&
        g_gateway_records.status!=GW_FAIL) { return 0; }
    trace=&g_motor_test.trace[slot];
    sent=length=0U;
#if IP570_SCHEDULE_TELEMETRY
    text("IP570,");
    number(logged_steps+1U);
    trace_number(g_motor_test.y[slot][0]);
    trace_number(g_motor_test.y[slot][1]);
    {
        uint64_t request=(uint64_t)g_motor_test.u[slot];
        trace_number((int32_t)(request>>32));
        text(","); number((uint32_t)request);
    }
    trace_number(trace->applied_deci_mv);
    trace_number(trace->pwm);
    trace_number(trace->supply_mv);
    trace_number(trace->m_sample);
    trace_number(trace->m_command);
    trace_number(trace->m_boundary);
    trace_number(trace->g_measurement);
    trace_number(trace->g_publish);
    trace_number(trace->g_ack);
    trace_number(trace->g_ready);
    trace_number(trace->stock);
#else
    number(logged_steps+1U);
#if GW_STATE3_DISPLAY_TRACE
    trace_fixed3(trace_scale_q16(g_motor_test.y[slot][0],1000000)); /* mm */
    trace_fixed3(trace_scale_q16(g_motor_test.y[slot][1],5729578)); /* deg x 100 */
    trace_fixed3(trace->applied_deci_mv); /* V x 10 */
#if GW_IP570_MODEL_TRACE
    trace_number((int32_t)(g_motor_test.u[slot]*1000/INT64_C(4294967296)));
    trace_number(trace->apply_age_us);
#endif
#elif THREE_BOARD_IP570_STATE3
#if GW_STATE3_FULL_TRACE
    trace_number(g_motor_test.y[slot][0]);
    trace_number(g_motor_test.y[slot][1]);
#endif
    trace_number(trace->applied_mv);
#if THREE_BOARD_IP570_BDF2
    trace_number((int32_t)(g_motor_test.u[slot]*1000/INT64_C(4294967296)));
    trace_number(trace->bdf2_supply_mv);
#endif
#if MR_LOW_SPEED_COMP
    trace_number((int32_t)trace->low_speed_trim_q14*1000/16384);
#endif
#if GW_DEADZONE_TRIM
    trace_number(trace->dz_trim_mv);
#endif
#else
    trace_number((int32_t)((int64_t)g_motor_test.y[slot][0]*1000/65536));
    trace_number((int32_t)((int64_t)g_motor_test.y[slot][1]*57295780/65536000));
    trace_number((int32_t)((int64_t)trace->velocity[0]*1000/65536));
    trace_number((int32_t)((int64_t)trace->velocity[1]*57295780/65536000));
    trace_number((int32_t)((int64_t)trace->difference[0]*1000/65536));
    trace_number((int32_t)((int64_t)trace->difference[1]*57295780/65536000));
    trace_number((int32_t)(g_motor_test.u[slot]*1000/INT64_C(4294967296)));
    trace_number(trace->applied_mv); trace_number(trace->pwm); trace_number(trace->supply_mv);
    trace_number((int32_t)(g_motor_test.u[slot]*1000/INT64_C(4294967296))-trace->applied_mv);
    trace_number(trace->limit_flags);
#endif
#endif
    line[length++]='\n';
#if GW_E3_DISTURBANCE
    if (logged_steps+1U>=E3_DIST_TRACE_FIRST && logged_steps+1U<=E3_DIST_TRACE_LAST) {
        text("DP,"); number(logged_steps+1U);
        trace_number(g_motor_test.y[slot][0]);
        trace_number(g_motor_test.y[slot][1]);
        trace_number((int32_t)(g_motor_test.u[slot]*1000/INT64_C(4294967296)));
        trace_number(trace->disturbance_result==E3_DIST_INJECTED?-E3_DIST_MAG_MV:0);
        trace_number(trace->disturbance_pwm);
        trace_number(trace->disturbance_supply);
        trace_number(trace->disturbance_sample);
        trace_number(trace->disturbance_boundary);
        trace_number(trace->disturbance_result);
        line[length++]='\n';
    }
#endif
    ++logged_steps;
    return 1;
}
void USART1_IRQHandler(void)
{
    if ((USART1->CR1&(1U<<7)) && (USART1->SR&USART_SR_TXE)) {
        if (sent<length) { USART1->DR=(uint8_t)line[sent++]; }
        if (sent==length) { USART1->CR1 &= ~(1U<<7); }
    }
}
#endif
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
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
                USART1->CR1 &= ~(1U<<7);
#endif
                /* An already shifted text prefix may still be on the wire.
                 * The PC collector synchronizes on GDUMP001 before the packet. */
                quiet=1U; sent=length=manual=start_reply=0U;
            }
#if GW_TEST_THREE_BOARD && !GW_ENABLE_MOTOR_SPI
            if (command=='S' && !Records_ExportBusy()) {
                start_result=ThreeBoardTest_Start(g_gateway_ms);
                start_reply=1U; quiet=0U;
            }
#endif
#if GW_ENABLE_MOTOR_SPI
            if (command=='S' && !THREE_BOARD_IP570_DRIVE && !Records_ExportBusy()) {
                start_result=MotorTest_Start(g_gateway_ms);
                start_reply=1U; quiet=0U;
            }
            if (command=='m' && !Records_ExportBusy()) { motor_manual=1U; }
#if GW_E3_DISTURBANCE
            if (command=='i' && !Records_ExportBusy()) {
                MotorTest_DisturbanceArm();
                motor_manual=1U;
            }
#endif
#if THREE_BOARD_IP570_DRIVE
            if (command=='j' && !Records_ExportBusy()) { budget_manual=1U; }
            if (command=='t' && !Records_ExportBusy()) { timing_manual=3U; }
            if (command=='b' && !Records_ExportBusy() && !g_motor_test.ready &&
                g_motor_test.phase==0U) { startup_manual=1U; }
#endif
#endif
            if (command=='d' && !Records_ExportBusy()) { manual=1U; }
#if GW_LIVE_REFILL_TRACE
            if (command=='r' && !Records_ExportBusy()) { refill_manual=1U; }
#endif
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
            if (command=='v' && !Records_ExportBusy()) { r3_manual=1U; }
#if LIVE52_BENCH
            if (command>='0' && command<='4' && !Records_ExportBusy()) {
                g_r3_tamper_mode=(uint8_t)(command-'0');
                r3_manual=1U;
            }
#endif
#endif
        }
    }
    if (!Records_ExportBusy() && sent==length) {
#if defined(LIVE52_R3_V45) && LIVE52_R3_V45
        if (r3_manual) {
            sent=length=0U; r3_manual=0U;
            text("R3 phase="); number(g_r3_gateway.phase);
            text(" step="); number(g_r3_gateway.step);
            text(" err="); number(g_r3_last_error<0?(uint32_t)(-g_r3_last_error):0U);
            text(" delivered="); number(g_r3_gateway.delivered_commands);
            text(" warm="); number(g_r3_gateway.warm_start);
            text(" tx="); number(g_r3_gateway.tx_bytes);
            text(" rx="); number(g_r3_gateway.rx_bytes);
            text(" fault_step="); number(g_r3_fault_step);
            text(" diag="); number(g_r3_diag_code);
#if LIVE52_BENCH
            text(" tamper="); number(g_r3_tamper_mode);
            text(" tamper_step="); number(g_r3_tamper_step);
#endif
            end_line();
        } else
#endif
#if GW_LIVE_REFILL_TRACE
        if (refill_manual) {
            const GatewayRefillTiming *stats = &g_gateway_refill_timing;
            sent=length=0U; refill_manual=0U;
            text("RF stock="); number(GW_PREFILL_STOCK);
            text(" n="); number(stats->count);
            text(" min_us="); number(stats->min_us);
            text(" max_us="); number(stats->max_us);
            text(" sum_us="); number(stats->sum_us);
            text(" invalid="); number(stats->invalid);
            text(" empty="); number(stats->empty_before_next);
            text(" min_after="); number(stats->min_stock_before_next);
            end_line();
        } else
#endif
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
        if (budget_manual) {
            const MotorBudget *b=&g_motor_budget;
            sent=length=0U; budget_manual=0U;
            text("RT links="); number(LIVE52_FAST_LINKS);
            text(" hi="); number((uint32_t)(g_motor_test.session>>32));
            text(" lo="); number((uint32_t)g_motor_test.session);
            text(" done="); number(g_motor_test.terminal_done);
            text(" n="); number(b->commands);
            text(" cmd_max_us="); number(b->max_command_us);
            text(" cmd_row="); number(b->command_row);
            text(" prep_max_us="); number(b->max_prepare_us);
            text(" prep_row="); number(b->prepare_row);
            text(" gaps="); number(b->gaps);
            text(" gap_min_us="); number(b->min_gap_us);
            text(" gap_row="); number(b->gap_row);
            text(" missing="); number(b->missing);
#if LIVE52_RETRY
            text(" retries="); number(b->retry_count);
            text(" last_retry="); number(b->last_retry_row);
#endif
            if (b->rejected_row) {
                text(" bad_row="); number(b->rejected_row);
                text(" bad_type="); number(b->rejected_type);
                text(" bad_fields="); number(b->rejected_fields);
            }
            end_line();
        }
        else if (timing_manual) { make_timing(); }
        else if (startup_manual) {
            GatewayBootIssue issue=GatewayLinks_BootIssue();
            GatewayBootIssue lost=GatewayLinks_FirstReadyLoss();
            sent=length=0U; startup_manual=0U;
            text("G BOOT retry="); text(g_motor_startup_retry);
            timing_value(" flow=",Gateway_State());
            timing_value(" stage=",GatewayLinks_BootStage());
            text(" link="); text(issue.event?issue.event:"none");
            timing_value(" link_stage=",issue.stage);
            timing_value(" peer=",issue.port);
            timing_value(" state=",issue.state);
            timing_value(" error=",issue.error);
            text(" lost_link="); text(lost.event?lost.event:"none");
            timing_value(" lost_peer=",lost.port);
            timing_value(" lost_state=",lost.state);
            timing_value(" lost_error=",lost.error);
            end_line();
        }
        else
#endif
#if GW_ENABLE_MOTOR_SPI
        if (motor_manual) {
            sent=length=0U; motor_manual=0U;
            text("MOTOR");
#if THREE_BOARD_IP570_DRIVE
            text(" start=MKEY");
#endif
            text(" phase="); number(g_motor_test.phase);
            text(" ready="); number(g_motor_test.ready);
            text(" key_ready="); number(MotorTest_KeyReady());
            text(" err="); number(g_motor_test.error);
            text(" count="); number(g_motor_test.completed);
            text(" preview="); number(g_motor_test.previews);
            text(" init="); number(g_motor_test.initial_preview);
#if !THREE_BOARD_IP570_DRIVE
            text(" sync_ms="); number(g_motor_test.initial_sync_ms);
#endif
            text(" mfault="); number(g_motor_test.m_fault);
            text(" mstate="); number(g_motor_test.m_state);
            text(" adc="); number(g_motor_test.m_adc_detail&255U);
            text(" dma_left="); number((g_motor_test.m_adc_detail>>8)&255U);
            text(" adc2_sr="); number(g_motor_test.m_adc_detail>>16);
            text(" profile="); number(g_motor_test.profile);
            text(" spi_err="); number(g_gm.error);
            text(" frames="); number(g_gm.transactions);
#if GW_LIVE_REFILL_TRACE
            text(" stock="); number(GW_PREFILL_STOCK);
#endif
#if LIVE52_INVENTORY_TRACE
            text(" inventory=1");
#endif
#if GW_E3_DISTURBANCE
            text(" dist="); number(MotorTest_DisturbanceState());
            text(" dist_mv="); number(E3_DIST_MAG_MV);
            text(" dist_settle="); number(E3_DIST_REQUIRE_SETTLED);
#endif
#if !THREE_BOARD_IP570_DRIVE
            text(" rearm_us="); number(g_gm.max_rearm_us);
#endif
            end_line();
        } else
#endif
        if (start_reply) {
            sent=length=0U; text(start_result==0?"G START ACCEPTED; CHECKING LINKS":"G START REJECTED; WAIT FOR READY"); end_line(); start_reply=0U;
        } else if (manual) { make_legacy_status(); manual=0U; }
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
        else if (GW_ENABLE_AUTO_PROGRESS && !quiet && make_trace()) { }
        else if (GW_ENABLE_AUTO_PROGRESS && !quiet && make_progress()) { }
        else if (GW_ENABLE_AUTO_PROGRESS && !quiet && g_gateway_records.status==GW_FAIL &&
                 last_error!=g_gateway_records.first_error) { make_status(); }
#else
        else if (GW_ENABLE_AUTO_PROGRESS && !quiet && make_progress()) { /* Preserve each milestone. */ }
        else if (GW_ENABLE_AUTO_PROGRESS && !quiet && (last_status!=g_gateway_records.status ||
            last_phase!=g_gateway_business_records.phase || last_done!=g_gateway_records.public_completed ||
            last_error!=g_gateway_records.first_error
            ) &&
            (last_status==~0U || (uint32_t)(g_gateway_ms-last_tick)>=250U)) { make_status(); }
#endif
#if LIVE52_INVENTORY_TRACE
        if (!quiet && sent == length) {
            sent = 0U;
            length = InventoryTrace_Line(line);
        }
#endif
    }
    if (USART1->SR & USART_SR_TXE) {
        uint8_t byte;
        if (Records_ExportNext(&byte)) { USART1->DR=byte; }
        else if (sent<length) {
#if GW_ENABLE_MOTOR_SPI && THREE_BOARD_IP570_DRIVE
            USART1->CR1 |= 1U<<7;
#else
            USART1->DR=(uint8_t)line[sent++];
#endif
        }
    }
#endif
}

#endif /* IP570_B_OPENLOOP */
