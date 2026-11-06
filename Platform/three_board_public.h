#ifndef THREE_BOARD_PUBLIC_H
#define THREE_BOARD_PUBLIC_H

#include "wire.h"
#include "wire_identity.h"

#define THREE_FIRST UINT64_C(4294967296)
#define THREE_TIMEOUT_MS 500U
#define THREE_BOOT_TIMEOUT_MS 30000U
#define THREE_HELLO 0x60U
#define THREE_ACK 0x61U
#define THREE_UART_IN (WIRE_HEADER_BYTES + 2U * FIELD_BYTES + 2U)
#define THREE_UART_OUT (WIRE_HEADER_BYTES + FIELD_BYTES + 2U)

#if defined(BOARD_THREE_BOARD_TEST) && !BOARD_ROLE_P1
static const uint8_t three_key[32] = {
    0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,
    16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
};
#endif

#ifdef BOARD_THREE_BOARD_TEST
static int three_binding(uint8_t out[32])
{
    uint8_t context[32], minimal[32];
    if (wire_context_digest(context, "client-public", "client-public-25ms", "0") != 0 ||
        wire_binding(minimal, context, 4U) != 0) { return -1; }
    return wire_p2_compact_binding(out, minimal);
}
#endif

/* Public test startup has fixed directional lengths, like the online frames. */
static inline void three_boot_frame(uint8_t *out, uint8_t tag, const uint8_t binding[32], size_t body)
{
    uint64_t step = THREE_FIRST;
    unsigned i;
    out[0] = tag;
    for (i = 8U; i > 0U; --i) { out[i] = (uint8_t)step; step >>= 8; }
    for (i = 0U; i < body; ++i) { out[WIRE_HEADER_BYTES + i] = binding[i]; }
}

#endif
