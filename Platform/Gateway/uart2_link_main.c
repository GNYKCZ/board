/* Last modified: 2026-11-05 12:44 +08:00 */
#include "gateway_uart2.h"
#include "client_uart_frame.h"
#include "stm32f10x.h"

#ifndef GATEWAY_UART_TEST_MASTER
#error Select the G or P1 USART2 test target
#endif

enum {
    REQUEST = 0xa1, RESPONSE = 0xa2, ROUNDS = 24,
    FAIL_INIT = 10, FAIL_ARM, FAIL_TIMEOUT, FAIL_CRC, FAIL_CONTENT
};

static volatile uint32_t ticks;
static uint8_t request[CLIENT_UART_INPUT_BYTES], response[CLIENT_UART_RESULT_BYTES];
volatile unsigned g_uart_link_rounds, g_uart_link_failure;
volatile uint32_t g_uart_link_assert_line;

void SysTick_Handler(void) { ++ticks; }

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    g_uart_link_assert_line = line;
    g_uart_link_failure = FAIL_INIT;
    for (;;) { }
}

static void init_console(void)
{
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
    USART_StructInit(&uart);
    uart.USART_BaudRate = 115200U;
    USART_Init(USART1, &uart);
    USART_Cmd(USART1, ENABLE);
}

static void print(const char *message)
{
    while (*message != '\0') {
        while ((USART1->SR & USART_SR_TXE) == 0U) { }
        USART1->DR = (uint8_t)*message++;
    }
}

static void print_number(unsigned value)
{
    char number[4];
    number[0] = (char)('0' + value / 100U);
    number[1] = (char)('0' + value / 10U % 10U);
    number[2] = (char)('0' + value % 10U);
    number[3] = '\0';
    print(number);
}

static void report(void)
{
    print(GATEWAY_UART_TEST_MASTER ? "G USART2 v1 " : "P1 USART2 v1 ");
    print(g_uart_link_failure == 0U ? "PASS rounds=" : "FAIL rounds=");
    print_number(g_uart_link_rounds);
    print(" error=");
    print_number(g_uart_link_failure);
    print("\r\n");
}

static unsigned transport_error(void)
{
    return g_gateway_uart_error == GW_UART_OK ? 0U : 20U + g_gateway_uart_error;
}

static unsigned wait_transfer(uint32_t started, uint32_t budget, int rx, int tx)
{
    for (;;) {
        unsigned error = transport_error();
        if (error != 0U) { return error; }
        if ((uint32_t)(ticks - started) >= budget) { return FAIL_TIMEOUT; }
        if ((!rx || g_gateway_uart_rx == GW_UART_DONE) &&
            (!tx || g_gateway_uart_tx == GW_UART_DONE)) { return 0U; }
    }
}

static uint8_t pattern(unsigned tag, unsigned round, size_t offset)
{
    if (offset == 0U) { return (uint8_t)tag; }
    if (offset == 1U) { return 1U; } /* Link-test wire version. */
    if (offset == 2U) { return (uint8_t)round; }
    return (uint8_t)(tag + 17U * round + 29U * offset);
}

static void encode(uint8_t *frame, size_t length, unsigned tag, unsigned round)
{
    size_t i;
    for (i = 0U; i < length - 2U; ++i) { frame[i] = pattern(tag, round, i); }
    (void)client_uart_seal(frame, length);
}

static unsigned check(const uint8_t *frame, size_t length, unsigned tag, unsigned round)
{
    size_t i;
    if (client_uart_check(frame, length) != 0) { return FAIL_CRC; }
    for (i = 0U; i < length - 2U; ++i) {
        if (frame[i] != pattern(tag, round, i)) { return FAIL_CONTENT; }
    }
    return 0U;
}

static unsigned run(void)
{
    unsigned round, error;
#if GATEWAY_UART_TEST_MASTER
    uint32_t startup = ticks;
    while ((uint32_t)(ticks - startup) < 1000U) {
        if (transport_error() != 0U) { return transport_error(); }
    }
#else
    if (GatewayUart2_Receive(request, sizeof(request)) != 0) { return FAIL_ARM; }
#endif
    for (round = 0U; round < ROUNDS; ++round) {
        uint32_t started = ticks;
#if GATEWAY_UART_TEST_MASTER
        encode(request, sizeof(request), REQUEST, round);
        if (GatewayUart2_Receive(response, sizeof(response)) != 0 ||
            GatewayUart2_Send(request, sizeof(request)) != 0) { return FAIL_ARM; }
        error = wait_transfer(started, 500U, 1, 1);
        if (error == 0U) { error = check(response, sizeof(response), RESPONSE, round); }
#else
        error = wait_transfer(started, round == 0U ? 30000U : 500U, 1, 0);
        if (error == 0U) { error = check(request, sizeof(request), REQUEST, round); }
        if (error == 0U) {
            encode(response, sizeof(response), RESPONSE, round);
            if ((round + 1U < ROUNDS && GatewayUart2_Receive(request, sizeof(request)) != 0) ||
                GatewayUart2_Send(response, sizeof(response)) != 0) { return FAIL_ARM; }
            error = wait_transfer(ticks, 500U, 0, 1);
        }
#endif
        if (error != 0U) { return error; }
        ++g_uart_link_rounds;
    }
    {
        uint32_t quiet = ticks;
        while ((uint32_t)(ticks - quiet) < 5U) {
            if (transport_error() != 0U) { return transport_error(); }
        }
    }
    return transport_error();
}

int main(void)
{
    init_console();
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U || GatewayUart2_Init() != 0) {
        g_uart_link_failure = FAIL_INIT;
    } else {
        g_uart_link_failure = run();
        GatewayUart2_Stop();
    }
    report();
    for (;;) {
        if ((USART1->SR & USART_SR_RXNE) && (uint8_t)USART1->DR == 'D') { report(); }
    }
}
