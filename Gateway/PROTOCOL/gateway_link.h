/* Last modified: 2026-11-07 15:27:04 UTC+8. */
#ifndef GATEWAY_LINK_H
#define GATEWAY_LINK_H
#include <stdint.h>
#include <stddef.h>
#include "wire.h"
enum GatewayPoll { GW_LINK_IDLE, GW_LINK_WORK, GW_LINK_URGENT };
enum GatewayPort { GW_PORT_P1, GW_PORT_P2, GW_PORTS };
enum GatewayIOKind { GW_IO_BIND, GW_IO_INPUT, GW_IO_PERMIT, GW_IO_RESULT,
                     GW_IO_MATERIAL, GW_IO_QUERY, GW_IO_CREDIT, GW_IO_DRIVE_CORRECTION };
/* Normalized adapter contract. BIND installs the full configuration remotely,
 * verifies its peer/version/readiness, then returns the 32-byte binding.
 * BIND metadata here is not a proposed SPI/UART initialization wire frame. */
typedef struct {
    enum GatewayIOKind kind;
    uint32_t token;
    uint64_t step;
    uint8_t binding[32], tx[WIRE_P2_TRANSFER_MAX_BYTES];
    uint16_t tx_length, rx_length;
} GatewayLinkRequest;
typedef struct {
    /* GW_LINK_URGENT requests another pass before running background work. */
    int (*poll)(void *context, uint32_t now);
    /* Must synchronously stop DMA before this returns. */
    void (*stop)(void *context);
    void *context;
} GatewayLinkDriver;

/* Main-loop adapter API. One acquired request per port owns its buffers until
 * Complete or stop. IRQ handlers record facts for driver.poll to deliver. */
const GatewayLinkRequest *Gateway_NextRequest(enum GatewayPort port);
int Gateway_LinkComplete(enum GatewayPort port, uint32_t token, const uint8_t *data,
                         size_t length, int normal_end, uint32_t now);
#endif
