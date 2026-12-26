/* Last modified: 2026-11-07 22:01:13 UTC+8. */
#ifndef CLIENT_UART_FRAME_H
#define CLIENT_UART_FRAME_H

#include "wire.h"

#define CLIENT_UART_INPUT_BYTES (WIRE_HEADER_BYTES + 2U * FIELD_BYTES + 2U)
#define CLIENT_UART_RESULT_BYTES (WIRE_HEADER_BYTES + FIELD_BYTES + 2U)

/* Fixed-size online envelope. Frames append CRC16 in big endian. */
int client_uart_seal(uint8_t *frame, size_t frame_length);
int client_uart_check(const uint8_t *frame, size_t frame_length);

#define CLIENT_DRIVE_CORRECTION 0xb8U
#define CLIENT_DRIVE_CORRECTION_ACK 0xb9U
#if THREE_BOARD_IP570_STATE3
#define CLIENT_DRIVE_SHARE_TAG 0xbaU
#define CLIENT_DRIVE_CORRECTION_BYTES WIRE_P2_DRIVE_SHARE_BYTES
#define CLIENT_DRIVE_CORRECTION_ACK_BYTES (WIRE_DRIVE_SHARE_HEADER_BYTES + 2U)
int client_drive_ack_encode(uint8_t frame[CLIENT_DRIVE_CORRECTION_ACK_BYTES], uint64_t step, uint64_t epoch);
int client_drive_share_encode(uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES], uint64_t step,
                              uint64_t epoch, const FieldElement shares[SC_DRIVE_WORDS]);
int client_drive_share_decode(const uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES], uint64_t step,
                              uint64_t epoch, FieldElement shares[SC_DRIVE_WORDS]);
int client_drive_masks(FieldElement masks[SC_DRIVE_WORDS], const uint8_t key[32],
                       uint64_t epoch, uint64_t next_step);
#else
#define CLIENT_DRIVE_CORRECTION_BYTES CLIENT_UART_INPUT_BYTES
#define CLIENT_DRIVE_CORRECTION_ACK_BYTES CLIENT_UART_RESULT_BYTES
/* This off-cycle command is bound to the next step and the startup epoch. */
void client_drive_correction_encode(uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES],
                                    uint64_t step, uint64_t epoch, int32_t delta_q16, int32_t r_delta_q16);
int client_drive_correction_decode(const uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES],
                                   uint64_t step, uint64_t epoch, int32_t *delta_q16, int32_t *r_delta_q16);
#endif
#if !LIVE52_RECEIPT
void client_drive_state_correction(int32_t delta_q16, int32_t r_delta_q16, int32_t correction[4]);
#endif

#endif
