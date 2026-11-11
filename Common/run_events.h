#ifndef SECURE_CONTROL_RUN_EVENTS_H
#define SECURE_CONTROL_RUN_EVENTS_H
#include "runtime_clock.h"

/* Include CMSIS before this header. The epoch coalesces wakeups, not IRQ counts.
 * Define storage once in each board's interrupt translation unit. */
#ifdef RUN_EVENTS_DEFINE
volatile uint32_t g_run_event_epoch, g_run_irq_cycle, g_run_irq_pending;
volatile uint32_t g_run_wall_us, g_run_wall_tick;
#else
extern volatile uint32_t g_run_event_epoch, g_run_irq_cycle, g_run_irq_pending;
#endif

static inline void RunEvents_Notify(void)
{
#if RUNTIME_PROFILE_ENABLED
    if (!g_run_irq_pending) {
        g_run_irq_cycle = RuntimeClock_Cycles();
        g_run_irq_pending = 1U;
    }
#endif
    ++g_run_event_epoch;
}
static inline uint32_t RunEvents_TakeLatency(void)
{
#if RUNTIME_PROFILE_ENABLED
    uint32_t mask = __get_PRIMASK(), elapsed = 0U;
    __disable_irq();
    if (g_run_irq_pending) {
        elapsed = RuntimeClock_Cycles() - g_run_irq_cycle;
        g_run_irq_pending = 0U;
    }
    __set_PRIMASK(mask);
    return elapsed;
#else
    return 0U;
#endif
}
static inline void RunEvents_Idle(uint32_t observed, int work)
{
    uint32_t mask;
    if (work) { return; }
    mask = __get_PRIMASK();
    __disable_irq();
    if (observed == g_run_event_epoch) {
        __DSB();
        __WFI();
    }
    __set_PRIMASK(mask);
}
#endif
