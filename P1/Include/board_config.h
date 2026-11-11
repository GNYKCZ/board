#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* P1: gateway USART2, peer SPI1 master. */
#define BOARD_GATEWAY_LINK            1
#define BOARD_OLED_ENABLED            1
#if THREE_BOARD_IP570_STATE3
#define BOARD_OLED_LIVE_STATUS        0
#else
#define BOARD_OLED_LIVE_STATUS        1
#endif
#define BOARD_ROLE_P1                 1
#if defined(THREE_BOARD_IP570_STATE3) && THREE_BOARD_IP570_STATE3
#define BOARD_CLIENT_BAUD             500000UL
#else
#define BOARD_CLIENT_BAUD             250000UL
#endif
/* Six-pin reference OLED: GND,VCC,SCL,SDA,RES,D/C. Software SPI, no DMA. */
#define BOARD_OLED_CLOCK_PORT         GPIOB
#define BOARD_OLED_CLOCK_PIN          GPIO_Pin_8
#define BOARD_OLED_DATA_PORT          GPIOB
#define BOARD_OLED_DATA_PIN           GPIO_Pin_9
#define BOARD_OLED_RESET_PORT         GPIOA
#define BOARD_OLED_RESET_PIN          GPIO_Pin_0
#define BOARD_OLED_DC_PORT            GPIOA
#define BOARD_OLED_DC_PIN             GPIO_Pin_1
#include "../../Common/wire.h"
#define BOARD_DMA_BUFFER_SIZE         80U
#define BOARD_SPI_BUFFER_SIZE         (WIRE_MAX_TX_BYTES + 2U)
#define BOARD_EXPECTED_HCLK           72000000UL
#define BOARD_SPI_PRESCALER           SPI_BaudRatePrescaler_32 /* SPI1: 72 MHz / 32 = 2.25 MHz */

#endif
