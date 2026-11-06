#ifndef CLIENT_PROBE_H
#define CLIENT_PROBE_H

#include <stdint.h>

/* Manual, one-shot link probe after local replay. U = UART loopback, I = P2 credit. */
const char *client_probe(unsigned command, const volatile uint32_t *ticks, const uint8_t binding[32]);

#endif
