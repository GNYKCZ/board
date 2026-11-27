/* Last modified: 2026-11-06 22:40:28 UTC+8. M127 four-board 4096-step public replay at 20 ms. */
/* Last modified: 2026-11-06 21:22 +08:00. P25519 O1, event-safe polling, concurrent refill, cycle/wall metrics. */
#include "stm32f10x.h"
#if IP570_B_OPENLOOP
#include "usart1_debug.h"

int main(void)
{
    /* Standalone B keeps the control links idle. M owns sampling and PWM. */
    USART1Debug_Init();
    for (;;) { USART1Debug_Poll(); }
}
#else
#include "gateway.h"
#include "records.h"
#include "../../Common/run_events.h"
int main(void)
{
    Gateway_Init();
    /* Connection and preparation are automatic; S starts replay after READY. */
    for (;;) {
        uint32_t observed = g_run_event_epoch;
        int work;
        Records_MetricMax(GW_METRIC_IRQ_POLL, RunEvents_TakeLatency());
        work = Gateway_Poll();
        RunEvents_Idle(observed, work);
    }
}
#endif
