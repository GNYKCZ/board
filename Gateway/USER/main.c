/* Last modified: 2026-11-05; duplex SPI1, local-only records, bounded lookahead. */
/* Last modified: 2026-11-05 19:40 +08:00. Automatic startup v2; S starts prepared replay; READY PA8. */
#include "stm32f10x.h"
#include "gateway.h"
int main(void)
{
    Gateway_Init();
    /* Connection and preparation are automatic; S starts replay after READY. */
    for (;;) {
        if (!Gateway_Poll()) { __WFI(); }
    }
}
