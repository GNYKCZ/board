#ifndef IP570_SPI_ECHO_H
#define IP570_SPI_ECHO_H

#include <stdint.h>
#include <string.h>

/* ESP-IDF limits reported trans_len to the descriptor capacity. Leave one
 * DMA word beyond the wire frame so an overclocked frame cannot look valid. */
enum { SPI_ECHO_BYTES = 64, SPI_ECHO_REQUEST = 0xa7 };
#if WIFI_IRQ
#include "BenchLink.h"
enum { SPI_DMA_BYTES = BL_CELL + 4 };
#else
enum { SPI_DMA_BYTES = SPI_ECHO_BYTES + 4 };
#endif

/* Call only after DMA returns both buffers. The received frame is the next reply. */
static inline void SpiEchoRotate(uint8_t **tx, uint8_t **rx, size_t received_bits)
{
    uint8_t *received = *rx;
    if (received_bits != SPI_ECHO_BYTES * 8U || received[0] != SPI_ECHO_REQUEST) {
        memset(received, 0, SPI_ECHO_BYTES);
    }
    *rx = *tx;
    *tx = received;
}

#endif
