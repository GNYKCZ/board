#ifndef MOTOR_READY_H
#define MOTOR_READY_H
#include <stdint.h>

/* G holds READY high until M asserts CS for the result. An EXTI edge
 * during measurement DMA must never arm the following read. */
typedef struct {
    uint32_t edges;
    uint16_t since;
    uint8_t tracking;
} MrReadyGate;

static int MrReadyHigh(MrReadyGate *gate, uint16_t now, uint32_t edges, unsigned high)
{
    if (!high) {
        gate->tracking=0;
        return 0;
    }
    if (!gate->tracking || gate->edges!=edges) {
        gate->tracking=1;
        gate->since=now;
        gate->edges=edges;
        return 0;
    }
    return (uint16_t)(now-gate->since)>=8U;
}
#endif
