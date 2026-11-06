#include "p1_link.h"

static int valid_length(size_t length)
{
    return length == CLIENT_UART_INPUT_BYTES || length == CLIENT_UART_RESULT_BYTES || length == 27U;
}

int client_uart_seal(uint8_t *frame, size_t length)
{
    uint16_t crc;
    if (frame == NULL || !valid_length(length)) { return -1; }
    crc = wire_crc16_ccitt_false(frame, length - 2U);
    frame[length - 2U] = (uint8_t)(crc >> 8);
    frame[length - 1U] = (uint8_t)crc;
    return 0;
}

int client_uart_check(const uint8_t *frame, size_t length)
{
    uint16_t received;
    if (frame == NULL || !valid_length(length)) { return -1; }
    received = (uint16_t)(((uint16_t)frame[length - 2U] << 8) | frame[length - 1U]);
    return received == wire_crc16_ccitt_false(frame, length - 2U) ? 0 : -1;
}
