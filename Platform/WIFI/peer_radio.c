#include "peer_radio.h"
#include "../../Common/wire.h"
#include <string.h>

static void write_be(uint8_t *bytes, size_t count, uint64_t value)
{
    while (count) {
        bytes[--count] = (uint8_t)value;
        value >>= 8;
    }
}

static uint64_t read_be(const uint8_t *bytes, size_t count)
{
    uint64_t value = 0;
    while (count--) { value = (value << 8) | *bytes++; }
    return value;
}

static int valid_length(size_t length)
{
    return length >= 3U && length <= PEER_RADIO_MAX_PACKET_BYTES - PEER_RADIO_HEADER_BYTES;
}

static uint16_t frame_crc(const uint8_t *frame, size_t length)
{
    return wire_crc16_ccitt_false(frame, length - 2U);
}

void PeerRadio_Init(PeerRadioReceiver *receiver, uint64_t epoch)
{
    receiver->epoch = epoch;
    receiver->last_sequence = 0U;
    receiver->last_length = 0U;
    receiver->last_crc = 0U;
}

int PeerRadio_Pack(uint8_t *packet, size_t capacity, uint64_t epoch, uint32_t sequence,
                   const uint8_t *spi_frame, size_t frame_length)
{
    size_t offset;
    if (!spi_frame || !epoch || !sequence || !valid_length(frame_length) ||
        frame_crc(spi_frame, frame_length) != read_be(spi_frame + frame_length - 2U, 2U)) { return -1; }
    if (spi_frame[0] == 0U) {
        for (offset = 1; offset < frame_length - 2U; ++offset) {
            if (spi_frame[offset] != 0U) { return -1; }
        }
        return 0;
    }
    if (!packet || capacity < PEER_RADIO_HEADER_BYTES + frame_length) { return -1; }
    write_be(packet, 8U, epoch);
    write_be(packet + 8U, 4U, sequence);
    memcpy(packet + PEER_RADIO_HEADER_BYTES, spi_frame, frame_length);
    return (int)(PEER_RADIO_HEADER_BYTES + frame_length);
}

int PeerRadio_MakePlaceholder(uint8_t *spi_frame, size_t frame_length)
{
    if (!spi_frame || !valid_length(frame_length)) { return -1; }
    memset(spi_frame, 0, frame_length - 2U);
    write_be(spi_frame + frame_length - 2U, 2U, frame_crc(spi_frame, frame_length));
    return 0;
}

enum PeerRadioResult PeerRadio_Receive(PeerRadioReceiver *receiver, const uint8_t *packet,
                                      size_t packet_length, uint8_t *spi_frame, size_t expected_length)
{
    if (!receiver || !packet || packet_length < PEER_RADIO_HEADER_BYTES + 3U ||
        packet_length > PEER_RADIO_MAX_PACKET_BYTES || !receiver->epoch ||
        read_be(packet, 8U) != receiver->epoch) { return PEER_RADIO_REJECT; }

    const uint32_t sequence = (uint32_t)read_be(packet + 8U, 4U);
    const uint8_t *frame = packet + PEER_RADIO_HEADER_BYTES;
    const size_t length = packet_length - PEER_RADIO_HEADER_BYTES;
    const uint16_t crc = frame_crc(frame, length);
    if (!sequence || !frame[0] || crc != read_be(frame + length - 2U, 2U)) { return PEER_RADIO_REJECT; }
    if (sequence == receiver->last_sequence && length == receiver->last_length && crc == receiver->last_crc) {
        return PEER_RADIO_DUPLICATE;
    }
    if (!spi_frame || length != expected_length || receiver->last_sequence == UINT32_MAX ||
        sequence != receiver->last_sequence + 1U) { return PEER_RADIO_REJECT; }

    memcpy(spi_frame, frame, length);
    receiver->last_sequence = sequence;
    receiver->last_length = (uint16_t)length;
    receiver->last_crc = crc;
    return PEER_RADIO_DELIVER;
}

int PeerRadio_RetryFits(uint64_t now_us, uint64_t deadline_us, uint32_t budget_us, unsigned already_retried)
{
    return !already_retried && now_us < deadline_us && budget_us < deadline_us - now_us;
}
