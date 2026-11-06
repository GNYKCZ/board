#ifndef CLIENT_LINK_H
#define CLIENT_LINK_H

#include <stdint.h>

enum ClientLinkLane { LINK_UART_TX, LINK_UART_RX, LINK_I2C, LINK_LANES };
enum ClientLinkState { LINK_IDLE, LINK_ACTIVE, LINK_DONE, LINK_ADDRESS_NACK, LINK_FAULT };
enum ClientLinkError { LINK_NO_ERROR, LINK_TIMEOUT, LINK_DMA_ERROR, LINK_BUS_ERROR, LINK_UNEXPECTED_RX,
                       LINK_CANCELLED };

/* Main-loop API. Buffers are borrowed until terminal status and release. */
int client_link_init(uint32_t i2c_hz);
int client_link_uart_tx(const uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout);
int client_link_uart_rx(uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout);
int client_link_i2c_write(const uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout);
int client_link_i2c_read(uint8_t *data, uint16_t length, uint32_t now, uint32_t timeout);
void client_link_poll(uint32_t now);
enum ClientLinkState client_link_state(enum ClientLinkLane lane);
enum ClientLinkError client_link_error(void);
int client_link_release(enum ClientLinkLane lane);
/* Stop all DMA before a session owner returns or reuses its buffers. */
void client_link_abort(void);
/* Configures software state after one-time peripheral setup, with interrupts masked. */
void client_link_enable(void);

#endif
