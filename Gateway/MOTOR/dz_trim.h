/* Last modified: 2026-11-09 20:44:00 UTC+8. */
#ifndef GATEWAY_DZ_TRIM_H
#define GATEWAY_DZ_TRIM_H
#include <stdint.h>

/* Dead-zone supplement for the IP570 position loop.
 *
 * The measured static-friction band holds the cart for any sustained command
 * below roughly 1.7 V to 2.5 V. A linear loop therefore parks where its own
 * request enters that band, which is 31 mm/V of held voltage (47 mm at 1.44 V
 * in run 20261109-170706). This block lifts the request to just above the
 * band in the request's own direction whenever the cart has been still and a
 * real position error remains. It never adds a state and never changes the
 * matrix, the shares, the wire frames or the transport timing.
 *
 * Units: position Q16 m, angle Q16 rad, request and trim Q32 V.
 * All thresholds are compile-time constants so the host mirror stays exact.
 */
#define DZ_TRIM_ENTER_Q16    328   /* 5.0 mm: real position error */
#define DZ_TRIM_EXIT_Q16     164   /* 2.5 mm: release and reset */
#define DZ_TRIM_LIMIT_Q16    5243  /* 80 mm: outside this the loop is moving */
#define DZ_TRIM_ANGLE_Q16    2288  /* 2 degrees, same gate as the 2026-11-08 trial */
#define DZ_TRIM_QUIET_Q16    15    /* two encoder counts across four samples */
#define DZ_TRIM_MOVED_Q16    7     /* one encoder count between two samples */
#define DZ_TRIM_PROGRESS_Q16 66    /* 1 mm of progress clears the attempt count */
#define DZ_TRIM_UNLOCK_Q16   131   /* 2 mm of change re-arms a locked supplement */
#define DZ_TRIM_DWELL        10U   /* 200 ms of confirmed stillness */
#ifndef DZ_TRIM_PULSE
#define DZ_TRIM_PULSE        6U    /* burst cap; a detected motion ends it earlier */
#endif
#if DZ_TRIM_PULSE < 1U
#error DZ_TRIM_PULSE must include at least the trigger sample
#endif
#define DZ_TRIM_COOLDOWN     15U   /* 300 ms between bursts */
#define DZ_TRIM_ATTEMPTS     2U    /* no-motion bursts before the lockout */
#define DZ_TRIM_BREAKAWAY_POS_MV 2600
#define DZ_TRIM_BREAKAWAY_NEG_MV 3100
#define DZ_TRIM_MAX_MV       1500

#define DZ_TRIM_Q32(mv) ((int64_t)(mv) * (INT64_C(1) << 32) / 1000)

typedef struct {
    int32_t positions[4];        /* four previous position samples, oldest first */
    int32_t attempt_position;
    uint16_t dwell, active, cooldown, attempts;
    uint16_t bursts, active_steps;
    int16_t last_mv;
    uint8_t started;
} DzTrimState;

void DzTrimReset(DzTrimState *state);
/* Returns this tick's supplement in Q32 V. request is the plain LQR request.
 * Q32 volts need 64 bits: 11.5 V overflows a signed 32-bit value. */
int64_t DzTrimUpdate(DzTrimState *state, int32_t position_q16, int32_t angle_q16,
                     int64_t request_q32);
#endif
