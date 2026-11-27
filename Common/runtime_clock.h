#ifndef SECURE_CONTROL_RUNTIME_CLOCK_H
#define SECURE_CONTROL_RUNTIME_CLOCK_H
#include <stdint.h>
#include "ip570_schedule.h"

#if defined(THREE_BOARD_IP570_DRIVE) && THREE_BOARD_IP570_DRIVE
#define RUNTIME_PROFILE_ENABLED 0
#else
#define RUNTIME_PROFILE_ENABLED 1
#endif
#if defined(__CC_ARM) || defined(__arm__) || defined(__thumb__)
#include "stm32f10x.h"
#endif

extern volatile uint32_t g_run_wall_us, g_run_wall_tick;

static inline void RuntimeClock_AdvanceTick(uint32_t tick)
{
    g_run_wall_us += (uint16_t)(tick - g_run_wall_tick);
    g_run_wall_tick = tick;
}

/* TIM2 keeps running in normal sleep. SysTick extends its 16-bit 1 MHz
 * counter; IRQ masking must remain shorter than one 65.536 ms wrap. */
static inline void RuntimeClock_WallTick(void)
{
#if (RUNTIME_PROFILE_ENABLED || IP570_SCHEDULE_REPLAY) && (defined(__CC_ARM) || defined(__arm__) || defined(__thumb__))
    uint32_t tick = *(volatile uint32_t *)0x40000024UL;
    RuntimeClock_AdvanceTick(tick);
#endif
}
static inline uint32_t RuntimeClock_WallUs(void)
{
#if (RUNTIME_PROFILE_ENABLED || IP570_SCHEDULE_REPLAY) && (defined(__CC_ARM) || defined(__arm__) || defined(__thumb__))
    uint32_t mask = __get_PRIMASK(), elapsed;
    __disable_irq();
    elapsed = g_run_wall_us + (uint16_t)(*(volatile uint32_t *)0x40000024UL - g_run_wall_tick);
    __set_PRIMASK(mask);
    return elapsed;
#else
    return 0U;
#endif
}

static inline uint32_t RuntimeClock_WallCycles(void)
{
#if RUNTIME_PROFILE_ENABLED
    /* Same 72 MHz unit as DWT, including sleep; short differences only. */
    return RuntimeClock_WallUs() * 72U;
#else
    return 0U;
#endif
}

/* Cortex-M3 DWT. Host transport models deliberately report no CPU timing. */
static inline void RuntimeClock_Init(void)
{
#if RUNTIME_PROFILE_ENABLED && (defined(__CC_ARM) || defined(__arm__) || defined(__thumb__))
    volatile uint32_t *demcr = (volatile uint32_t *)0xe000edfcUL;
    volatile uint32_t *control = (volatile uint32_t *)0xe0001000UL;
    volatile uint32_t *cycles = (volatile uint32_t *)0xe0001004UL;
    *demcr |= 1UL << 24;
    *cycles = 0U;
    *control |= 1U;
#endif
}
static inline uint32_t RuntimeClock_Cycles(void)
{
#if RUNTIME_PROFILE_ENABLED && (defined(__CC_ARM) || defined(__arm__) || defined(__thumb__))
    return *(volatile uint32_t *)0xe0001004UL;
#else
    return 0U;
#endif
}
#endif
