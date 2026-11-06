#include "stm32f10x.h"
#include "client_replay.h"
#include "client_probe.h"
#include "three_client.h"
#include "dealer_benchmark.h"

enum { BOOT, RUNNING, PASS, FAIL };
enum { FAIL_CLOCK = 0x10, FAIL_MOTOR_CLOCK, FAIL_TICK, FAIL_FIELD, FAIL_WIRE, FAIL_OVERRUN };

/* Inspect by SWD. Signed results preserve the full Q32 integer. */
volatile struct {
    uint32_t status, error, completed, hclk_hz, fault_vector, round_fault;
    int64_t output_q32[CLIENT_REPLAY_STEPS];
    double last_virtual_force_n;
} g_client_replay;
volatile ThreeClientRecords g_three_client;

static volatile uint32_t ticks_ms;
static ClientRound round;

void SysTick_Handler(void)
{
    ++ticks_ms;
}

static void exception_stop(void)
{
    g_client_replay.fault_vector = SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk;
    g_client_replay.status = FAIL;
    SysTick->CTRL = 0U;
    for (;;) { __WFI(); }
}

void NMI_Handler(void)       { exception_stop(); }
void HardFault_Handler(void) { exception_stop(); }
void MemManage_Handler(void) { exception_stop(); }
void BusFault_Handler(void)  { exception_stop(); }
void UsageFault_Handler(void){ exception_stop(); }

static void init_console(void)
{
    GPIO_InitTypeDef pin;
    USART_InitTypeDef serial;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA |
                          RCC_APB2Periph_USART1, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    GPIO_StructInit(&pin);
    pin.GPIO_Pin = GPIO_Pin_9;
    pin.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &pin);
    pin.GPIO_Pin = GPIO_Pin_10;
    pin.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &pin);
    USART_StructInit(&serial);
    serial.USART_BaudRate = 115200U;
    serial.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &serial);
    USART_Cmd(USART1, ENABLE);
}

static void run_replay(void)
{
    RCC_ClocksTypeDef clocks;
    uint32_t next;
    unsigned i;
    int error;
    RCC_GetClocksFreq(&clocks);
    g_client_replay.hclk_hz = clocks.HCLK_Frequency;
    if (clocks.HCLK_Frequency != 72000000U || clocks.PCLK1_Frequency != 36000000U ||
        clocks.PCLK2_Frequency != 72000000U) {
        g_client_replay.error = FAIL_CLOCK;
        return;
    }
    if (RCC->APB1ENR & RCC_APB1Periph_TIM3) {
        g_client_replay.error = FAIL_MOTOR_CLOCK;
        return;
    }
    if (SysTick_Config(clocks.HCLK_Frequency / 1000U) != 0U) {
        g_client_replay.error = FAIL_TICK;
        return;
    }
    if (field_self_test() != 0U) { g_client_replay.error = FAIL_FIELD; return; }
    if (wire_self_test() != 0U) { g_client_replay.error = FAIL_WIRE; return; }
    error = client_replay_init(&round);
    if (error != REPLAY_OK) { g_client_replay.error = (uint32_t)error; return; }
    g_client_replay.status = RUNNING;
    next = ticks_ms + CLIENT_REPLAY_PERIOD_MS;
    for (i = 0U; i < CLIENT_REPLAY_STEPS; ++i) {
        int64_t output;
        error = client_replay_prepare(&round);
        if (error != REPLAY_OK) { g_client_replay.error = (uint32_t)error; return; }
        while (ticks_ms - next >= 0x80000000UL) { __WFI(); }
        if (ticks_ms - next >= CLIENT_REPLAY_PERIOD_MS) {
            g_client_replay.error = FAIL_OVERRUN;
            return;
        }
        error = client_replay_step(&round, i, next, &output);
        if (error != REPLAY_OK) { g_client_replay.error = (uint32_t)error; return; }
        if (ticks_ms - next >= CLIENT_REPLAY_PERIOD_MS) {
            g_client_replay.error = FAIL_OVERRUN;
            return;
        }
        g_client_replay.output_q32[i] = output;
        g_client_replay.last_virtual_force_n = (double)output / 4294967296.0;
        g_client_replay.completed = i + 1U;
        next += CLIENT_REPLAY_PERIOD_MS;
    }
}

static void send_console(const char *message)
{
    while (*message != '\0') {
        if (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == SET) {
            USART_SendData(USART1, (uint8_t)*message++);
        }
    }
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {}
}

static unsigned console_command(void)
{
    uint32_t status = USART1->SR;
    if (status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        unsigned command = USART1->DR & 0xffU;
        if (!(status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE))) { return command; }
    }
    return 0U;
}

int main(void)
{
    static const char hex[] = "0123456789ABCDEF";
    char fail_line[] = "CLIENT REPLAY FAIL code=00\r\n";
    const char *message = "CLIENT REPLAY PASS 24/24\r\n";
    uint32_t error;
    init_console();
    run_replay();
    error = g_client_replay.error;
    g_client_replay.round_fault = (uint32_t)round.fault;
    g_client_replay.status = error == 0U ? PASS : FAIL;
    if (error != 0U) {
        fail_line[24] = hex[(error >> 4) & 0x0fU];
        fail_line[25] = hex[error & 0x0fU];
        message = fail_line;
    }
    send_console(message);
    if (error == 0U) {
        /* No link traffic until the user explicitly selects a diagnostic. */
        for (;;) {
            unsigned command = console_command();
            if (command == 'M') {
                send_console(dealer_benchmark(&ticks_ms) == 0 ? "DEALER KAT PASS 8/8\r\n" :
                             "DEALER KAT FAIL\r\n");
                break;
            }
            if (command == 'T' || command == 't') {
                int status_code = three_client_run(&ticks_ms, &g_three_client,
                                                   command == 'T' ? 300000U : 100000U);
                char failed[] = "THREE BOARD FAIL code=00\r\n";
                failed[22] = hex[((unsigned)status_code >> 4) & 15U];
                failed[23] = hex[(unsigned)status_code & 15U];
                send_console(status_code == 0 ? "THREE BOARD PASS 24/24\r\n" : failed);
                for (;;) {
                    if (console_command() == 'D') { three_client_export(&g_three_client, send_console); }
                    __WFI();
                }
            }
            if (command == 'U' || command == 'I') {
                send_console(client_probe(command, &ticks_ms, round.binding));
                break;
            }
            __WFI();
        }
    }
    SysTick->CTRL = 0U;
    for (;;) { __WFI(); }
}
