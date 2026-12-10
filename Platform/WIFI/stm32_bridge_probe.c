#include "stm32f10x.h"
#include "stm32_bridge.h"
#include "bridge_echo_probe.h"

#if BRIDGE_PROBE_ROLE == 0
#include "spi1_m.h"
void EXTI4_IRQHandler(void) { GmCSIRQ(); }
void DMA1_Channel2_IRQHandler(void) { GmDmaIRQ(); }
void DMA1_Channel3_IRQHandler(void) { GmDmaIRQ(); }
void SPI1_IRQHandler(void) { GmErrorIRQ(); }
#endif

/* Inspect over SWD. A status of 2 is success; negative values indicate failure. */
volatile int g_bridge_probe_status;
volatile unsigned g_bridge_probe_completed;

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    g_bridge_probe_status = -5;
    BridgeSPI_Stop();
    for (;;) { __WFI(); }
}

uint16_t Timebase_Microseconds(void) { return (uint16_t)TIM2->CNT; }

static int transfer(const uint8_t *tx, uint8_t *response)
{
#if BRIDGE_PROBE_ROLE == 0
    /* The preceding reply has been verified. Reuse its buffer to drain M. */
    (void)GmTake(response);
#endif
    uint16_t began = Timebase_Microseconds();
    int started;
    do {
        const uint16_t now = Timebase_Microseconds();
        if ((uint16_t)(now - began) >= 20000U) { return -1; }
        started = BridgeSPI_Start(tx, response, PROBE_BYTES, now, 1000U);
    } while (!started);
    if (started < 0) { return -1; }

    enum BridgeState state;
    do { state = BridgeSPI_Poll(Timebase_Microseconds()); } while (state == BRIDGE_BUSY);
    return state == BRIDGE_DONE ? 0 : -1;
}

static int run_probe(void)
{
    SystemCoreClockUpdate();
    if (SystemCoreClock != 72000000U || (RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV2 ||
        (RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1) { return -1; }
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->PSC = 71U;
    TIM2->ARR = UINT16_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
    if (BridgeSPI_Init((enum BridgeBoard)BRIDGE_PROBE_ROLE) != 0) { return -2; }
#if BRIDGE_PROBE_ROLE == 0
    if (GmInit() != 0) { return -2; }
#endif
    g_bridge_probe_status = 1;
    return BridgeEchoRun(transfer, &g_bridge_probe_completed);
}

int main(void)
{
    g_bridge_probe_status = run_probe();
    BridgeSPI_Stop();
    for (;;) { __WFI(); }
}
