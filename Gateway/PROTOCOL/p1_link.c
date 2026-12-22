/* Last modified: 2026-11-07 22:01:13 UTC+8. */
#include "p1_link.h"
#if THREE_BOARD_IP570_STATE3
#include "wire_identity.h"
#endif
#include "../../motor/REMOTE/prearm_observer_ip570.h"
#include <string.h>

static int valid_length(size_t length)
{
    return length == CLIENT_UART_INPUT_BYTES || length == CLIENT_UART_RESULT_BYTES || length == 27U ||
           length == CLIENT_DRIVE_CORRECTION_BYTES || length == CLIENT_DRIVE_CORRECTION_ACK_BYTES;
}

int client_uart_seal(uint8_t *frame, size_t length)
{
    uint16_t crc;
    if (frame == NULL || !valid_length(length)) { return -1; }
    crc = wire_crc16_ccitt_false(frame, length - 2U);
    frame[length - 2U] = (uint8_t)(crc >> 8);
    frame[length - 1U] = (uint8_t)crc;
    return 0;
}

int client_uart_check(const uint8_t *frame, size_t length)
{
    uint16_t received;
    if (frame == NULL || !valid_length(length)) { return -1; }
    received = (uint16_t)(((uint16_t)frame[length - 2U] << 8) | frame[length - 1U]);
    return received == wire_crc16_ccitt_false(frame, length - 2U) ? 0 : -1;
}

#if !THREE_BOARD_IP570_STATE3
void client_drive_correction_encode(uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES],
                                    uint64_t step, uint64_t epoch, int32_t delta_q16, int32_t r_delta_q16)
{
    uint32_t delta = (uint32_t)delta_q16;
    unsigned i;
    memset(frame, 0, CLIENT_DRIVE_CORRECTION_BYTES);
    frame[0] = CLIENT_DRIVE_CORRECTION;
    for (i = 0U; i < 8U; ++i) {
        frame[8U - i] = (uint8_t)(step >> (8U * i));
        frame[16U - i] = (uint8_t)(epoch >> (8U * i));
    }
    for (i = 0U; i < 4U; ++i) {
        frame[20U - i] = (uint8_t)(delta >> (8U * i));
        frame[24U - i] = (uint8_t)((uint32_t)r_delta_q16 >> (8U * i));
    }
    (void)client_uart_seal(frame, CLIENT_DRIVE_CORRECTION_BYTES);
}

int client_drive_correction_decode(const uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES],
                                   uint64_t step, uint64_t epoch, int32_t *delta_q16, int32_t *r_delta_q16)
{
    uint8_t expected[CLIENT_DRIVE_CORRECTION_BYTES];
    uint32_t delta = 0U, r_delta = 0U;
    int32_t decoded, r_decoded;
    unsigned i;
    for (i = 17U; i < 21U; ++i) {
        delta = (delta << 8U) | frame[i];
        r_delta = (r_delta << 8U) | frame[i + 4U];
    }
    decoded = delta <= INT32_MAX ? (int32_t)delta : -1 - (int32_t)(UINT32_MAX - delta);
    r_decoded = r_delta <= INT32_MAX ? (int32_t)r_delta : -1 - (int32_t)(UINT32_MAX - r_delta);
    if (decoded < -(128L << 16) || decoded > (128L << 16) ||
        r_decoded < decoded - 1 || r_decoded > decoded + 1) { return -1; }
    client_drive_correction_encode(expected, step, epoch, decoded, r_decoded);
    if (memcmp(frame, expected, sizeof(expected)) != 0) { return -1; }
    *delta_q16 = decoded;
    *r_delta_q16 = r_decoded;
    return 0;
}

#else
static void drive_share_header(uint8_t header[WIRE_DRIVE_SHARE_HEADER_BYTES], uint8_t tag,
                               uint64_t step, uint64_t epoch)
{
    unsigned i;
#if LIVE52_COMPACT
    step-=WIRE_FIRST_STEP;
    header[0]=tag;
    header[1]=(uint8_t)(step>>8); header[2]=(uint8_t)step;
    for (i=0U;i<8U;++i) {
        header[WIRE_DRIVE_SHARE_HEADER_BYTES-1U-i]=(uint8_t)(epoch>>(8U*i));
    }
#else
    header[0]=tag;
    for (i=0U;i<8U;++i) {
        header[8U-i]=(uint8_t)(step>>(8U*i));
        header[16U-i]=(uint8_t)(epoch>>(8U*i));
    }
#endif
}

int client_drive_share_encode(uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES], uint64_t step,
                              uint64_t epoch, const FieldElement shares[SC_DRIVE_WORDS])
{
    unsigned i;
#if LIVE52_COMPACT
    if (!wire_step_valid(step)) { return -1; }
#endif
    drive_share_header(frame,CLIENT_DRIVE_SHARE_TAG,step,epoch);
    for (i=0U;i<SC_DRIVE_WORDS;++i) {
        if (field_to_bytes_be(frame+WIRE_DRIVE_SHARE_HEADER_BYTES+i*FIELD_BYTES,&shares[i])!=FIELD_OK) { return -1; }
    }
    return client_uart_seal(frame,CLIENT_DRIVE_CORRECTION_BYTES);
}

int client_drive_share_decode(const uint8_t frame[CLIENT_DRIVE_CORRECTION_BYTES], uint64_t step,
                              uint64_t epoch, FieldElement shares[SC_DRIVE_WORDS])
{
    uint8_t header[WIRE_DRIVE_SHARE_HEADER_BYTES];
    unsigned i;
#if LIVE52_COMPACT
    if (!wire_step_valid(step)) { return -1; }
#endif
    drive_share_header(header,CLIENT_DRIVE_SHARE_TAG,step,epoch);
    if (client_uart_check(frame,CLIENT_DRIVE_CORRECTION_BYTES)!=0 ||
        memcmp(header,frame,sizeof(header))!=0) { return -1; }
    for (i=0U;i<SC_DRIVE_WORDS;++i) {
        if (field_from_bytes_be(&shares[i],frame+sizeof(header)+i*FIELD_BYTES)!=FIELD_OK) { return -1; }
    }
    return 0;
}

int client_drive_ack_encode(uint8_t frame[CLIENT_DRIVE_CORRECTION_ACK_BYTES], uint64_t step, uint64_t epoch)
{
#if LIVE52_COMPACT
    if (!wire_step_valid(step)) { return -1; }
#endif
    drive_share_header(frame,CLIENT_DRIVE_CORRECTION_ACK,step,epoch);
    return client_uart_seal(frame,CLIENT_DRIVE_CORRECTION_ACK_BYTES);
}

static void erase(void *memory, size_t length)
{
    volatile uint8_t *p=(volatile uint8_t *)memory;
    while (length--) { *p++=0U; }
}

int client_drive_masks(FieldElement masks[SC_DRIVE_WORDS], const uint8_t key[32],
                       uint64_t epoch, uint64_t next_step)
{
    uint8_t nonce[12]={'C','R','0','2'}, epoch_block[64];
#if LIVE52_RECEIPT
    nonce[2]='A'; nonce[3]='2';
#elif THREE_BOARD_IP570_VENDOR_MATCH == 8
    nonce[2]='5'; nonce[3]='3';
#endif
    WireSeedStream stream;
    unsigned i;
    if (!epoch) { return -1; }
    for (i=0U;i<8U;++i) { nonce[4U+i]=(uint8_t)(epoch>>(8U*i)); }
    /* Derive a distinct stream key for each boot epoch. Draw canonical
     * uniform field residues with the same rejection sampler as materials. */
    if (wire_chacha_block(epoch_block,key,nonce,1U)!=0) { return -1; }
    (void)wire_seed_stream_init_id(&stream,epoch_block,next_step,1U);
    erase(epoch_block,sizeof(epoch_block));
    for (i=0U;i<SC_DRIVE_WORDS;++i) {
        int status;
        do { status=wire_seed_field(&stream,&masks[i]); } while (status==0);
        if (status<0) { break; }
    }
    erase(&stream,sizeof(stream));
    if (i!=SC_DRIVE_WORDS) { erase(masks,SC_DRIVE_WORDS*sizeof(*masks)); return -1; }
    return 0;
}
#endif

#if !LIVE52_RECEIPT
void client_drive_state_correction(int32_t delta_q16, int32_t r_delta_q16, int32_t correction[4])
{
#if THREE_BOARD_IP570_VENDOR_MATCH >= 3 && THREE_BOARD_IP570_VENDOR_MATCH != 8
    (void)delta_q16;
    (void)r_delta_q16;
    memset(correction,0,4U*sizeof(*correction));
#elif THREE_BOARD_IP570_BDF2
    (void)delta_q16;
    correction[0] = correction[1] = correction[3] = 0;
    correction[2] = r_delta_q16;
#else
    static const int32_t gain_q30[4] = IP570_DRIVE_CORRECTION_Q30;
    unsigned i;
    for (i = 0U; i < 4U; ++i) {
        int64_t product = (int64_t)gain_q30[i] * (i == 2U ? r_delta_q16 : delta_q16);
        int64_t half = INT64_C(1) << 29;
        correction[i] = (int32_t)((product + (product < 0 ? -half : half)) / (INT64_C(1) << 30));
    }
#endif
}
#endif
