#include "uart_link_test.h"
#include "gateway_config.h"
#include "usart2_p1.h"
#include "p1_link.h"
enum { STARTUP, WAIT_REPLY, COMPLETE, FAILED };
static unsigned phase, round;
static uint32_t started;
static uint8_t request[CLIENT_UART_INPUT_BYTES], reply[CLIENT_UART_RESULT_BYTES];

static uint8_t pattern(unsigned tag, unsigned row, unsigned at)
{
    if (at == 0U) { return (uint8_t)tag; }
    if (at == 1U) { return 1U; }
    if (at == 2U) { return (uint8_t)row; }
    return (uint8_t)(tag + row * 17U + at * 29U);
}
void UartLinkTest_Init(uint32_t now)
{
    phase = STARTUP; round = 0U; started = now;
}
unsigned UartLinkTest_Completed(void) { return round; }
int UartLinkTest_Poll(uint32_t now)
{
    unsigned i;
    if (phase == COMPLETE) { return 1; }
    if (phase == FAILED) { return -1; }
    if (g_gateway_uart_error != GW_UART_OK) { phase = FAILED; return -1; }
    if (phase == STARTUP) {
        if ((uint32_t)(now - started) < GW_UART_STARTUP_MS) { return 0; }
        for (i = 0U; i < sizeof(request) - 2U; ++i) { request[i] = pattern(0xa1U, round, i); }
        if (client_uart_seal(request, sizeof(request)) != 0 ||
            GatewayUart2_Receive(reply, sizeof(reply)) != 0 ||
            GatewayUart2_Send(request, sizeof(request)) != 0) { phase = FAILED; return -1; }
        started = now;
        phase = WAIT_REPLY;
    }
    if ((uint32_t)(now - started) >= GW_UART_TIMEOUT_MS) { phase = FAILED; return -1; }
    if (g_gateway_uart_rx == GW_UART_DONE && g_gateway_uart_tx == GW_UART_DONE) {
        if (client_uart_check(reply, sizeof(reply)) != 0) { phase = FAILED; return -1; }
        for (i = 0U; i < sizeof(reply) - 2U; ++i) {
            if (reply[i] != pattern(0xa2U, round, i)) { phase = FAILED; return -1; }
        }
        if (++round == GW_PUBLIC_STEPS) { phase = COMPLETE; return 1; }
        phase = STARTUP;
        started = now - GW_UART_STARTUP_MS;
    }
    return 0;
}
