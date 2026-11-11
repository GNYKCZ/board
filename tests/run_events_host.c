#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static uint32_t mask;
static unsigned inject_before_mask, inject_after_check, pending, waits, dispatched;
static uint32_t get_mask(void) { return mask; }
static void disable(void);
static void restore(uint32_t value);
static void barrier(void);
static void wait_irq(void);
#define __get_PRIMASK get_mask
#define __disable_irq disable
#define __set_PRIMASK restore
#define __DSB barrier
#define __WFI wait_irq
#define RUN_EVENTS_DEFINE
#include "../Common/run_events.h"

static void disable(void)
{
    if (inject_before_mask) { inject_before_mask=0U; RunEvents_Notify(); }
    mask=1U;
}
static void restore(uint32_t value)
{
    mask=value;
    if (!mask && pending) { pending=0U; ++dispatched; RunEvents_Notify(); }
}
static void barrier(void)
{
    if (inject_after_check) { inject_after_check=0U; pending=1U; }
}
static void wait_irq(void)
{
    assert(mask==1U);
    ++waits;
    /* The model returns at wakeup. A masked pending IRQ runs after restore. */
}
int main(void)
{
    uint32_t observed;
    g_run_wall_us=65000U; g_run_wall_tick=65000U;
    RuntimeClock_AdvanceTick(464U);
    assert(g_run_wall_us==66000U && g_run_wall_tick==464U);
    RuntimeClock_AdvanceTick(1464U);
    assert(g_run_wall_us==67000U);
    g_run_wall_us=UINT32_MAX-499U; g_run_wall_tick=100U;
    RuntimeClock_AdvanceTick(1100U);
    assert(g_run_wall_us==500U);
    RunEvents_Idle(g_run_event_epoch,1);
    assert(!waits && !mask);

    observed=g_run_event_epoch;
    RunEvents_Notify();
    RunEvents_Idle(observed,0);
    assert(!waits && !mask);

    observed=g_run_event_epoch;
    inject_before_mask=1U;
    RunEvents_Idle(observed,0);
    assert(!waits && !mask);

    observed=g_run_event_epoch;
    inject_after_check=1U;
    RunEvents_Idle(observed,0);
    assert(waits==1U && dispatched==1U && !pending && !mask);
    assert(g_run_event_epoch!=observed);

    observed=g_run_event_epoch;
    pending=1U;
    RunEvents_Idle(observed,0);
    assert(waits==2U && dispatched==2U && !mask);

    g_run_event_epoch=UINT32_MAX;
    observed=g_run_event_epoch;
    RunEvents_Notify();
    assert(g_run_event_epoch==0U);
    RunEvents_Idle(observed,0);
    assert(waits==2U && !mask);

    assert(g_run_irq_pending);
    (void)RunEvents_TakeLatency();
    assert(!g_run_irq_pending && !mask);
    puts("Runtime idle: IRQ before check, before mask, after check, pending IRQ, epoch wrap and PRIMASK restoration passed");
    return 0;
}
