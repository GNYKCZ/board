#ifndef GATEWAY_CONFIG_H
#define GATEWAY_CONFIG_H
#include "../../Common/live52_links.h"

#ifndef GW_ENABLE_MOTOR_SPI
#define GW_ENABLE_MOTOR_SPI 0
#endif

#ifndef GW_PREFILL_STOCK
#define GW_PREFILL_STOCK 2U
#endif
#ifndef GW_LIVE_REFILL_TRACE
#define GW_LIVE_REFILL_TRACE 0
#endif

#ifndef GW_POSITION_INTEGRAL
#define GW_POSITION_INTEGRAL 0
#endif
#if GW_POSITION_INTEGRAL && (!GW_ENABLE_MOTOR_SPI || !THREE_BOARD_IP570_STATE3)
#error Position integral requires the three-state motor gateway
#endif
#if GW_POSITION_INTEGRAL && THREE_BOARD_IP570_QX38000
#error The Qx=38000 trial excludes position integral trim
#endif

/* G-side dead-zone supplement for the steady position offset. It adds no
 * state, matrix word, share or wire byte; see MOTOR/dz_trim.h. */
#ifndef GW_DEADZONE_TRIM
#define GW_DEADZONE_TRIM 0
#endif
#if GW_DEADZONE_TRIM && (!GW_ENABLE_MOTOR_SPI || !THREE_BOARD_IP570_STATE3)
#error The dead-zone supplement requires the three-state motor gateway
#endif
#if GW_DEADZONE_TRIM && GW_POSITION_INTEGRAL
#error The dead-zone supplement replaces the local position integral
#endif
#if GW_DEADZONE_TRIM && THREE_BOARD_IP570_QX38000
#error The Qx=38000 trial excludes the dead-zone supplement
#endif

/* Set a test to 0 (or comment out its definition) to stop it at startup. */
#define GW_TEST_PUBLIC_REPLAY 0
#define GW_TEST_DEALER        0
#define GW_TEST_UART          0
#define GW_ENABLE_USART1_DEBUG 1
#define GW_ENABLE_AUTO_PROGRESS 1 /* Set 0 for manual d/D only; S stays enabled. */
#define GW_TEST_THREE_BOARD    1

#ifndef GW_TEST_PUBLIC_REPLAY
#define GW_TEST_PUBLIC_REPLAY 0
#endif
#ifndef GW_TEST_DEALER
#define GW_TEST_DEALER 0
#endif
#ifndef GW_TEST_UART
#define GW_TEST_UART 0
#endif
#ifndef GW_ENABLE_USART1_DEBUG
#define GW_ENABLE_USART1_DEBUG 0
#endif
#ifndef GW_TEST_THREE_BOARD
#define GW_TEST_THREE_BOARD 0
#endif

#if defined(THREE_BOARD_IP570_STATE3) && THREE_BOARD_IP570_STATE3
#define GW_USART2_BAUD       LIVE52_BAUD
#else
#define GW_USART2_BAUD       250000U
#endif
#define GW_USART1_DEBUG_BAUD 115200U
#define GW_UART_TIMEOUT_MS   500U
#define GW_UART_STARTUP_MS   1000U
#define GW_PUBLIC_PERIOD_MS 25U
#define GW_PUBLIC_STEPS     24U
#define GW_SPI2_HZ          LIVE52_P2_HZ
#define GW_SPI2_PRESCALER   (LIVE52_P2_BR << 3)
#define GW_P2_READY_PIN_NUMBER 8U /* GPIOA: 8 default; 0 keeps the previous wiring. */
#define GW_SPI2_CS_SETUP_US 2U
#define GW_LINK_TIMEOUT_MS 500U
#define GW_BOOT_TIMEOUT_MS 30000U
#define GW_TEST_PERIOD_MS 25U
#define GW_TEST_ROUND_BUDGET_MS 500U /* Functional first run, not real-time acceptance. */

#if GW_TEST_UART && (GW_TEST_PUBLIC_REPLAY || GW_TEST_DEALER)
#error Run the hardware UART test separately from numerical self-tests
#endif
#if GW_TEST_THREE_BOARD && (GW_TEST_PUBLIC_REPLAY || GW_TEST_DEALER || GW_TEST_UART)
#error Three-board test uses the normal business flow; disable other startup tests
#endif
#endif
