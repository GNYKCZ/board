#ifndef IP570_SPI_ECHO_H
#define IP570_SPI_ECHO_H

#include <stdint.h>
#include <string.h>

enum { SPI_ECHO_BYTES = 64, SPI_ECHO_REQUEST = 0xa7 };

static inline void SpiEchoPrepareReply(uint8_t tx[SPI_ECHO_BYTES],
                                       const uint8_t rx[SPI_ECHO_BYTES], size_t received_bits)
{
    if (received_bits == SPI_ECHO_BYTES * 8U && rx[0] == SPI_ECHO_REQUEST) {
        memcpy(tx, rx, SPI_ECHO_BYTES);
    } else {
        memset(tx, 0, SPI_ECHO_BYTES);
    }
}

#endif
