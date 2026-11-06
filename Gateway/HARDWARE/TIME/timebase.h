#ifndef GATEWAY_TIMEBASE_H
#define GATEWAY_TIMEBASE_H
#include <stdint.h>
extern volatile uint32_t g_gateway_ms;
int Timebase_Init(void);
/* Free-running TIM2 low 16-bit microsecond counter, used only for short guards. */
uint16_t Timebase_Microseconds(void);
#endif
