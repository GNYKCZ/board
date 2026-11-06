#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* P2: gateway SPI2 slave, peer SPI1 slave. */
#define BOARD_GATEWAY_LINK            1
#define BOARD_OLED_ENABLED            1
#define BOARD_OLED_LIVE_STATUS        1 /* 0 keeps only boot and terminal/error display. */
#define BOARD_ROLE_P1                 0
/* Six-pin reference OLED: GND,VCC,SCL,SDA,RES,D/C. Software SPI, no DMA. */
#define BOARD_OLED_CLOCK_PORT         GPIOB
#define BOARD_OLED_CLOCK_PIN          GPIO_Pin_8
#define BOARD_OLED_DATA_PORT          GPIOB
#define BOARD_OLED_DATA_PIN           GPIO_Pin_9
#define BOARD_OLED_RESET_PORT         GPIOA
#define BOARD_OLED_RESET_PIN          GPIO_Pin_0
#define BOARD_OLED_DC_PORT            GPIOA
#define BOARD_OLED_DC_PIN             GPIO_Pin_1
#define BOARD_DMA_BUFFER_SIZE         64U
#define BOARD_SPI_BUFFER_SIZE         1100U
#define BOARD_CLIENT_RX_BUFFER_SIZE   72U /* 71-byte compact frame plus overflow detection byte */
#define BOARD_EXPECTED_HCLK           72000000UL
#define BOARD_SPI_PRESCALER           SPI_BaudRatePrescaler_32 /* SPI1 master rate selected by P1: 2.25 MHz */

#endif
