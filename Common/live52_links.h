#ifndef LIVE52_LINKS_H
#define LIVE52_LINKS_H

/* One bit per physical link. Keep the baseline rates for untested wiring.
 * SPI1 uses APB2, SPI2 uses APB1. BR encodes log2(divisor) - 1. */
#define LIVE52_UART_GP1 1
#define LIVE52_SPI_P1P2 2
#define LIVE52_SPI_GP2  4
#define LIVE52_SPI_MG   8
#ifndef LIVE52_FAST_LINKS
#define LIVE52_FAST_LINKS 0
#endif
#if (LIVE52_FAST_LINKS & ~15)
#error Invalid Live52 link mask
#endif

#define LIVE52_BAUD ((LIVE52_FAST_LINKS & LIVE52_UART_GP1) ? 1000000U : 500000U)
#define LIVE52_PEER_BR ((LIVE52_FAST_LINKS & LIVE52_SPI_P1P2) ? 3U : 4U)
#define LIVE52_P2_BR ((LIVE52_FAST_LINKS & LIVE52_SPI_GP2) ? 2U : 3U)
#if LIVE52_MG1125
#if LIVE52_FAST_LINKS != 7
#error MG1125 requires the RT07 peer link settings
#endif
#define LIVE52_MOTOR_BR 5U  /* SPI1 master, 72 MHz / 64 */
#else
#define LIVE52_MOTOR_BR ((LIVE52_FAST_LINKS & LIVE52_SPI_MG) ? 3U : 4U)
#endif
#define LIVE52_PEER_HZ  (72000000U >> (LIVE52_PEER_BR + 1U))
#define LIVE52_P2_HZ    (36000000U >> (LIVE52_P2_BR + 1U))
#define LIVE52_MOTOR_HZ (72000000U >> (LIVE52_MOTOR_BR + 1U))

#ifndef LIVE52_R3_V45
#define LIVE52_R3_V45 0
#endif
#endif
