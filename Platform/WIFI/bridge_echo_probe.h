#ifndef IP570_BRIDGE_ECHO_PROBE_H
#define IP570_BRIDGE_ECHO_PROBE_H

#include <stdint.h>
#include <string.h>

enum { PROBE_ROUNDS = 4096, PROBE_BYTES = 64 };

/* Full duplex: request n clocks out reply n-1. Only the final read needs padding. */
static int BridgeEchoRun(int (*exchange)(const uint8_t *, uint8_t *), volatile unsigned *completed)
{
    static uint8_t request[2][PROBE_BYTES], response[PROBE_BYTES];
    *completed = 0;
    for (unsigned n = 0; n <= PROBE_ROUNDS; ++n) {
        uint8_t *tx = request[n & 1U];
        if (n < PROBE_ROUNDS) {
            tx[0] = 0xa7U;
            tx[1] = (uint8_t)n;
            tx[2] = (uint8_t)(n >> 8);
            memset(tx + 3, (int)(n ^ 0x5aU), PROBE_BYTES - 3U);
        } else {
            memset(tx, 0, PROBE_BYTES);
        }
        if (exchange(tx, response) != 0) { return -3; }
        if (n) {
            if (memcmp(request[(n - 1U) & 1U], response, PROBE_BYTES) != 0) { return -4; }
            *completed = n;
        }
    }
    return 2;
}

#endif
