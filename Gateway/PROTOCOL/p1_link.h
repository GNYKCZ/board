#ifndef CLIENT_UART_FRAME_H
#define CLIENT_UART_FRAME_H

#include "wire.h"

#define CLIENT_UART_INPUT_BYTES (WIRE_HEADER_BYTES + 2U * FIELD_BYTES + 2U)
#define CLIENT_UART_RESULT_BYTES (WIRE_HEADER_BYTES + FIELD_BYTES + 2U)

/* Fixed-size online envelope. Frames append CRC16 in big endian. */
int client_uart_seal(uint8_t *frame, size_t frame_length);
int client_uart_check(const uint8_t *frame, size_t frame_length);

#endif
