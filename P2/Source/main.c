/* Last modified: 2026-11-06 12:01 +08:00. Report P25519 cycle probe results on USART1. */
#include "board.h"
#include "oled.h"
#include "field.h"
#include "wire.h"
#include "board_transport.h"
#include "test_records.h"
#include "peer_service.h"

#if defined(P25519_CYCLE_BENCH)
#include "../../experiments/p25519/cycle_probe.h"

static void bench_uart_init(void)
{
    GPIO_InitTypeDef pin;
    USART_InitTypeDef uart;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_USART1,ENABLE);
    GPIO_StructInit(&pin);
    pin.GPIO_Speed=GPIO_Speed_10MHz;
    pin.GPIO_Pin=GPIO_Pin_9;
    pin.GPIO_Mode=GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA,&pin);
    pin.GPIO_Pin=GPIO_Pin_10;
    pin.GPIO_Mode=GPIO_Mode_IPU;
    GPIO_Init(GPIOA,&pin);
    USART_DeInit(USART1);
    USART_StructInit(&uart);
    uart.USART_BaudRate=115200U;
    USART_Init(USART1,&uart);
    USART_Cmd(USART1,ENABLE);
}

static void bench_text(const char *text)
{
    while (*text) {
        unsigned spins=100000U;
        while (!(USART1->SR&USART_SR_TXE) && spins) { --spins; }
        if (!spins) { return; }
        USART1->DR=(uint8_t)*text++;
    }
}

static void bench_number(uint32_t value)
{
    char digits[11];
    unsigned pos=sizeof(digits)-1U;
    digits[pos]='\0';
    do {
        digits[--pos]=(char)('0'+value%10U);
        value/=10U;
    } while (value);
    bench_text(digits+pos);
}

static void bench_send_report(uint32_t init_result)
{
    bench_text("P25519 ");
    if (init_result) {
        bench_text("ERR BOARD_INIT code=");
        bench_number(init_result);
    } else if (!p255_cycle_report.self_check) {
        bench_text("ERR SELF_CHECK");
    } else if (!p255_cycle_report.available) {
        bench_text("ERR DWT_UNAVAILABLE");
    } else {
        bench_text("OK core_hz=");
        bench_number(SystemCoreClock);
        bench_text(" prefix50=");
        bench_number(p255_cycle_report.prefix50);
        bench_text(" dealer30=");
        bench_number(p255_cycle_report.dealer30);
        bench_text(" suffix10=");
        bench_number(p255_cycle_report.suffix10);
        bench_text(" scale8=");
        bench_number(p255_cycle_report.scale8);
    }
    bench_text("\r\n");
}
#endif

int main(void)
{
    uint32_t init_result=Board_Init();
#if defined(P25519_CYCLE_BENCH)
    bench_uart_init();
    if (init_result==0U) { p255_bench_run(); }
    bench_send_report(init_result);
    for (;;) {
        uint32_t status=USART1->SR;
        if (status&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE)) {
            uint8_t command=(uint8_t)USART1->DR;
            if (!(status&(USART_SR_ORE|USART_SR_FE|USART_SR_NE))) {
                if (command=='R' && init_result==0U) { p255_bench_run(); }
                if (command=='R' || command=='?') { bench_send_report(init_result); }
            }
        }
    }
#else
#if BOARD_OLED_ENABLED
    OLED_ShowBootRole();
#endif
    if (init_result==0U) {
        g_board.errors=Board_CheckIdleConfiguration();
        g_board.field_self_test_errors=field_self_test();
        g_board.wire_self_test_errors=wire_self_test();
        if (g_board.field_self_test_errors) { g_board.errors|=BOARD_ERROR_FIELD; }
        if (g_board.wire_self_test_errors) { g_board.errors|=BOARD_ERROR_WIRE; }
        if (g_board.errors) { g_board.initialized=0U; }
    }
    if (g_board.initialized) {
        Transport_Init();
        PeerService_Init();
    }
    for (;;) {
        int work=0;
        if (g_board.initialized) {
            work=PeerService_Poll();
        }
#if BOARD_OLED_ENABLED
        if (!g_board.initialized) {
            unsigned bit=0U;
            while (bit<10U && !(g_board.errors & (1UL<<bit))) { ++bit; }
            OLED_RequestStatus(TEST_FAIL,900U+bit);
        } else if (g_peer_service.terminal) {
            OLED_RequestStatus(g_peer_service.failure?TEST_FAIL:test_records_status(&g_test_records),g_peer_service.failure);
        } else if (BOARD_OLED_LIVE_STATUS) {
            OLED_RequestStatus(g_peer_service.boot_state==6U?5U:1U,
                               g_peer_service.boot_state==6U?g_peer_service.row:g_peer_service.boot_state);
        }
        OLED_StatusPoll();
#endif
        if (!work) { __WFI(); }
    }
#endif
}
