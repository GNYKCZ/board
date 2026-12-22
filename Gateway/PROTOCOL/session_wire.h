/* Last modified: 2026-11-07 13:50:09 UTC+8. */
#ifndef GATEWAY_SESSION_WIRE_H
#define GATEWAY_SESSION_WIRE_H
#include "wire.h"
#define GW_BOOT_HELLO 0x70U
#define GW_BOOT_READY 0x6fU
#define GW_BOOT_ACK 0x71U
#define GW_TERMINAL 0x72U
#define GW_TERMINAL_ACK 0x73U
#define GW_P2_BOOT_BYTES WIRE_P2_COMPACT_RESULT_BYTES
/* Startup v2: every SPI clocked request is self-describing, including polls.
 * Responses echo the request sequence; SPI returns the previous response. */
#define BOOT_BYTES (WIRE_HEADER_BYTES + 2U*FIELD_BYTES + 2U)
#if LIVE52_COMPACT
#define INIT_PART_BYTES FIELD_BYTES
#else
#define INIT_PART_BYTES (2U*FIELD_BYTES)
#endif
#define INIT_STATE_BYTES (2U*INIT_PART_BYTES)
#if LIVE52_COMPACT && (BOOT_BYTES > WIRE_P2_TRANSFER_MAX_BYTES || 9U + INIT_PART_BYTES + 2U > BOOT_BYTES || INIT_STATE_BYTES != SC_STATE * FIELD_BYTES)
#error Initial state does not fit the compact startup frames
#endif
#define BOOT_REQUEST 0xb0U
#define BOOT_RESPONSE 0xb1U
#define INIT_P1 0xb2U
#define INIT_P2_LO 0xb3U
#define INIT_P2_HI 0xb4U
enum BootCommand { BOOT_CONNECT=1, BOOT_PEER, BOOT_PREPARE, BOOT_STATUS };
enum BootState { BOOT_WAIT, BOOT_CONNECTED, BOOT_PEER_WAIT, BOOT_PEER_OK,
                 BOOT_PREPARING, BOOT_PREPARED, BOOT_RUNNING, BOOT_CONTROL_READY };
typedef struct {
    unsigned command, role, state, error;
    uint32_t sequence;
    uint64_t epoch;
} BootFrame;
void boot_encode(uint8_t out[BOOT_BYTES], unsigned response, const BootFrame *frame,
                 const uint8_t fingerprint[32]);
int boot_decode(BootFrame *frame, const uint8_t *data, size_t length, unsigned response,
                unsigned role, const uint8_t fingerprint[32]);
int session_wire_hello(uint8_t *out, size_t capacity, WireRole peer, const uint8_t binding[32],
                        uint64_t first, const uint8_t fingerprint[32]);
int session_wire_ack(const uint8_t *data, size_t length, WireRole peer, const uint8_t binding[32],
                      uint64_t first, const uint8_t fingerprint[32]);
int session_wire_ready(const uint8_t data[27], uint64_t first, const uint8_t fingerprint[32]);
int session_wire_terminal(uint8_t out[BOOT_BYTES], uint64_t last, const uint8_t manifest[32],
                           unsigned passed, unsigned count, uint32_t error);
int session_wire_terminal_ack(const uint8_t data[27], uint64_t last, const uint8_t manifest[32]);
#endif
