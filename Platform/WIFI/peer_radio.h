#ifndef IP570_PEER_RADIO_H
#define IP570_PEER_RADIO_H

#include <stddef.h>
#include <stdint.h>

/* Each authenticated peer direction has its own sequence, starting at 1.
 * The hardware adapter supplies the agreed epoch and checks the paired MAC. */
#define PEER_RADIO_HEADER_BYTES 12U
#define PEER_RADIO_MAX_PACKET_BYTES 1470U

typedef struct {
    uint64_t epoch;
    uint32_t last_sequence;
    uint16_t last_length;
    uint16_t last_crc;
} PeerRadioReceiver;

enum PeerRadioResult { PEER_RADIO_REJECT = -1, PEER_RADIO_DUPLICATE = 0, PEER_RADIO_DELIVER = 1 };

void PeerRadio_Init(PeerRadioReceiver *receiver, uint64_t epoch);
/* Return -1 for bad input, 0 for a valid SPI placeholder, or the wire length. */
int PeerRadio_Pack(uint8_t *packet, size_t capacity, uint64_t epoch, uint32_t sequence,
                   const uint8_t *spi_frame, size_t frame_length);
int PeerRadio_MakePlaceholder(uint8_t *spi_frame, size_t frame_length);
/* The caller should acknowledge a duplicate again without delivering it to SPI.
 * A new epoch is installed only after startup establishes the new peer session. */
enum PeerRadioResult PeerRadio_Receive(PeerRadioReceiver *receiver, const uint8_t *packet,
                                      size_t packet_length, uint8_t *spi_frame, size_t expected_length);
/* Times are on one local monotonic clock and include the remaining downstream budget. */
int PeerRadio_RetryFits(uint64_t now_us, uint64_t deadline_us, uint32_t budget_us, unsigned already_retried);

#endif
