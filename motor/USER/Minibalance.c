/* Last modified: 2026-11-06 22:40:28 UTC+8. M127 four-board 4096-step public replay at 20 ms. */
#include "motor_remote.h"

int main(void)
{
#if IP570_LOCAL_EXPERIMENT
    /* If ADC initialization failed after UART setup, report the fault to the PC. */
    (void)MrInit();
#else
    if (MrInit()!=0) {
        for (;;) { }
    }
#endif
    for (;;) { MrPoll(); }
}
