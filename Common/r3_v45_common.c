#include "r3_v45_types.h"
#include "wire.h"
#include <string.h>

static uint32_t r3_read_le32(const uint8_t p[4])
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t r3_read_be16(const uint8_t p[2])
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void r3_write_be16(uint8_t p[2], uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFU);
}

/* Portable 128-bit signed integer arithmetic (NO bare int64_t accumulator). */
void r3_i128_zero(R3Int128 *out)
{
    out->w[0] = 0U; out->w[1] = 0U; out->w[2] = 0U; out->w[3] = 0U;
}

void r3_i128_from_i64(R3Int128 *out, int64_t v)
{
    uint64_t u = (uint64_t)v;
    uint32_t sign_ext = v < 0 ? 0xFFFFFFFFU : 0U;
    out->w[0] = (uint32_t)u;
    out->w[1] = (uint32_t)(u >> 32);
    out->w[2] = sign_ext;
    out->w[3] = sign_ext;
}

void r3_i128_neg(R3Int128 *x)
{
    uint64_t carry = 1U;
    unsigned i;
    for (i = 0U; i < 4U; ++i) {
        uint64_t sum = (uint64_t)(~x->w[i]) + carry;
        x->w[i] = (uint32_t)sum;
        carry = sum >> 32;
    }
}

void r3_i128_add(R3Int128 *acc, const R3Int128 *rhs)
{
    uint64_t carry = 0U;
    unsigned i;
    for (i = 0U; i < 4U; ++i) {
        uint64_t sum = (uint64_t)acc->w[i] + (uint64_t)rhs->w[i] + carry;
        acc->w[i] = (uint32_t)sum;
        carry = sum >> 32;
    }
}

void r3_i128_sub(R3Int128 *acc, const R3Int128 *rhs)
{
    R3Int128 neg_rhs = *rhs;
    r3_i128_neg(&neg_rhs);
    r3_i128_add(acc, &neg_rhs);
}

static void r3_i128_mul_acc(R3Int128 *acc, int32_t a, int64_t b, int negate)
{
    int neg;
    uint32_t ua;
    uint64_t ub;
    uint32_t ub_lo, ub_hi;
    uint64_t p0, p1;
    R3Int128 prod;

    if (a == 0 || b == 0) { return; }
    neg = ((a < 0) ^ (b < 0)) ^ (negate != 0);
    ua = a < 0 ? (uint32_t)(-(a + 1)) + 1U : (uint32_t)a;
    ub = b < 0 ? (uint64_t)(-(b + 1)) + 1U : (uint64_t)b;
    ub_lo = (uint32_t)ub;
    ub_hi = (uint32_t)(ub >> 32);

    p0 = (uint64_t)ua * (uint64_t)ub_lo;
    p1 = (uint64_t)ua * (uint64_t)ub_hi + (p0 >> 32);

    prod.w[0] = (uint32_t)p0;
    prod.w[1] = (uint32_t)p1;
    prod.w[2] = (uint32_t)(p1 >> 32);
    prod.w[3] = 0U;
    if (neg) { r3_i128_neg(&prod); }
    r3_i128_add(acc, &prod);
}

void r3_i128_mul_add_i32_i64(R3Int128 *acc, int32_t a, int64_t b)
{
    r3_i128_mul_acc(acc, a, b, 0);
}

void r3_i128_mul_sub_i32_i64(R3Int128 *acc, int32_t a, int64_t b)
{
    r3_i128_mul_acc(acc, a, b, 1);
}

int r3_i128_rr_pow2(const R3Int128 *x, unsigned shift, int64_t *out)
{
    R3Int128 mag, half;
    int neg;
    uint32_t q[4];
    uint64_t mag64;

    if (x == NULL || out == NULL || shift < 1U || shift > 63U) { return R3_ERR_ARG; }
    mag = *x;
    neg = (mag.w[3] >> 31) != 0U;
    if (neg) { r3_i128_neg(&mag); }

    r3_i128_zero(&half);
    if (shift - 1U < 32U) {
        half.w[0] = (uint32_t)1U << (shift - 1U);
    } else {
        half.w[1] = (uint32_t)1U << (shift - 33U);
    }
    r3_i128_add(&mag, &half);

    if (shift < 32U) {
        unsigned r = shift;
        unsigned l = 32U - shift;
        q[0] = (mag.w[0] >> r) | (mag.w[1] << l);
        q[1] = (mag.w[1] >> r) | (mag.w[2] << l);
        q[2] = (mag.w[2] >> r) | (mag.w[3] << l);
        q[3] = (mag.w[3] >> r);
    } else if (shift == 32U) {
        q[0] = mag.w[1];
        q[1] = mag.w[2];
        q[2] = mag.w[3];
        q[3] = 0U;
    } else {
        unsigned r = shift - 32U;
        unsigned l = 64U - shift;
        q[0] = (mag.w[1] >> r) | (mag.w[2] << l);
        q[1] = (mag.w[2] >> r) | (mag.w[3] << l);
        q[2] = (mag.w[3] >> r);
        q[3] = 0U;
    }

    if (q[2] != 0U || q[3] != 0U) { return R3_ERR_RANGE; }
    mag64 = (uint64_t)q[0] | ((uint64_t)q[1] << 32);
    if (!neg) {
        if (mag64 > (uint64_t)INT64_MAX) { return R3_ERR_RANGE; }
        *out = (int64_t)mag64;
    } else {
        if (mag64 > (uint64_t)INT64_MAX + 1ULL) { return R3_ERR_RANGE; }
        if (mag64 == (uint64_t)INT64_MAX + 1ULL) {
            *out = INT64_MIN;
        } else {
            *out = -(int64_t)mag64;
        }
    }
    return R3_OK;
}

int r3_compute_feedback_q16(int32_t d_out[R3_NO], const int32_t L_q30[R3_NO][R3_NU],
                            const int64_t a_q32[R3_NU], const int64_t u_q32[R3_NU])
{
    unsigned j, r;
    if (d_out == NULL || L_q30 == NULL || a_q32 == NULL || u_q32 == NULL) { return R3_ERR_ARG; }
    for (j = 0U; j < R3_NO; ++j) {
        R3Int128 acc;
        int64_t rounded = 0;
        r3_i128_zero(&acc);
        for (r = 0U; r < R3_NU; ++r) {
            r3_i128_mul_add_i32_i64(&acc, L_q30[j][r], a_q32[r]);
            r3_i128_mul_sub_i32_i64(&acc, L_q30[j][r], u_q32[r]);
        }
        if (r3_i128_rr_pow2(&acc, 46U, &rounded) != R3_OK) { return R3_ERR_RANGE; }
        if (rounded < (int64_t)INT32_MIN || rounded > (int64_t)INT32_MAX) { return R3_ERR_RANGE; }
        d_out[j] = (int32_t)rounded;
    }
    return R3_OK;
}

int r3_round_q32_to_q16(int64_t a_q32, int32_t *out_q16)
{
    R3Int128 x;
    int64_t rounded = 0;
    if (out_q16 == NULL) { return R3_ERR_ARG; }
    r3_i128_from_i64(&x, a_q32);
    if (r3_i128_rr_pow2(&x, 16U, &rounded) != R3_OK) { return R3_ERR_RANGE; }
    if (rounded < (int64_t)INT32_MIN || rounded > (int64_t)INT32_MAX) { return R3_ERR_RANGE; }
    *out_q16 = (int32_t)rounded;
    return R3_OK;
}

int r3_stream_init(R3Stream *s, const uint8_t key[32], uint8_t domain, uint8_t party, uint64_t step)
{
    unsigned i;
    if (s == NULL || key == NULL) { return R3_ERR_ARG; }
    memset(s, 0, sizeof(*s));
    memcpy(s->key, key, 32U);
    s->nonce[0] = (uint8_t)'R';
    s->nonce[1] = (uint8_t)'3';
    s->nonce[2] = domain;
    s->nonce[3] = party;
    for (i = 0U; i < 8U; ++i) {
        s->nonce[4U + i] = (uint8_t)(step >> (8U * i));
    }
    s->counter = 1U;
    s->used = 64U;
    s->failed = 0U;
    return R3_OK;
}

int r3_stream_read(R3Stream *s, uint8_t *out, size_t len)
{
    size_t pos = 0U;
    if (s == NULL || (len != 0U && out == NULL) || s->failed) { return R3_ERR_STREAM; }
    while (pos < len) {
        size_t chunk;
        if (s->used == 64U) {
            if (s->counter == 0U || wire_chacha_block(s->block, s->key, s->nonce, s->counter++) != 0) {
                s->failed = 1U;
                return R3_ERR_STREAM;
            }
            s->used = 0U;
        }
        chunk = (size_t)(64U - s->used);
        if (chunk > len - pos) { chunk = len - pos; }
        memcpy(out + pos, s->block + s->used, chunk);
        pos += chunk;
        s->used = (uint8_t)(s->used + chunk);
    }
    return R3_OK;
}

int r3_stream_field(R3Stream *s, FieldElement *out)
{
    uint8_t raw[FIELD_BYTES];
    FieldElement cand;
    unsigned attempt, i;
    if (s == NULL || out == NULL) { return R3_ERR_ARG; }
    for (attempt = 0U; attempt < 8U; ++attempt) {
        if (r3_stream_read(s, raw, sizeof(raw)) != R3_OK) { return R3_ERR_STREAM; }
        for (i = 0U; i < FIELD_LIMBS; ++i) {
            cand.limb[i] = r3_read_le32(raw + 4U * i);
        }
        cand.limb[FIELD_LIMBS - 1U] &= 0x7FFFFFFFU;
        if (field_is_canonical(&cand)) {
            *out = cand;
            return R3_OK;
        }
    }
    s->failed = 1U;
    return R3_ERR_STREAM;
}

int r3_stream_h237(R3Stream *s, FieldElement *out)
{
    static const FieldElement h_bias = {{0U, 0U, 0U, 0U, 0U, 0U, 0U, 0x00001000U}};
    uint8_t raw[30];
    FieldElement u;
    unsigned i;
    if (s == NULL || out == NULL) { return R3_ERR_ARG; }
    if (r3_stream_read(s, raw, sizeof(raw)) != R3_OK) { return R3_ERR_STREAM; }
    for (i = 0U; i < 7U; ++i) {
        u.limb[i] = r3_read_le32(raw + 4U * i);
    }
    u.limb[7] = ((uint32_t)raw[28] | ((uint32_t)raw[29] << 8)) & 0x00001FFFU;
    p255_sub(out, &u, &h_bias);
    return R3_OK;
}

int r3_stream_i16_centered(R3Stream *s, int32_t *out)
{
    uint8_t raw[2];
    uint32_t u;
    if (s == NULL || out == NULL) { return R3_ERR_ARG; }
    if (r3_stream_read(s, raw, sizeof(raw)) != R3_OK) { return R3_ERR_STREAM; }
    u = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8);
    *out = (int32_t)u - 32768;
    return R3_OK;
}

int r3_frame_encode(uint8_t *out, size_t cap, size_t *out_len,
                    uint8_t tag, uint8_t flags, uint16_t step,
                    uint8_t frag_idx, uint8_t frag_total,
                    const FieldElement *elems, size_t elem_count)
{
    size_t payload_len, total_len, i;
    uint16_t crc;
    if (out == NULL || out_len == NULL || elem_count > R3_MAX_FRAG_ELEMS ||
        (elem_count != 0U && elems == NULL) || frag_total == 0U || frag_idx >= frag_total) {
        return R3_ERR_ARG;
    }
    payload_len = elem_count * FIELD_BYTES;
    total_len = R3_FRAME_HDR_BYTES + payload_len + R3_FRAME_CRC_BYTES;
    if (cap < total_len) { return R3_ERR_ARG; }
    for (i = 0U; i < elem_count; ++i) {
        if (!field_is_canonical(&elems[i])) { return R3_ERR_CANON; }
    }
    out[0] = tag;
    out[1] = flags;
    r3_write_be16(out + 2U, step);
    out[4] = frag_idx;
    out[5] = frag_total;
    r3_write_be16(out + 6U, (uint16_t)payload_len);
    for (i = 0U; i < elem_count; ++i) {
        p255_encode(out + R3_FRAME_HDR_BYTES + i * FIELD_BYTES, &elems[i]);
    }
    crc = wire_crc16_ccitt_false(out, R3_FRAME_HDR_BYTES + payload_len);
    r3_write_be16(out + R3_FRAME_HDR_BYTES + payload_len, crc);
    *out_len = total_len;
    return R3_OK;
}

int r3_frame_decode(R3Frame *hdr, FieldElement *elems, size_t max_elems,
                    size_t *out_count, const uint8_t *data, size_t len)
{
    uint16_t payload_len, rx_crc, calc_crc;
    size_t count, i;
    FieldElement tmp;
    if (hdr == NULL || out_count == NULL || data == NULL) { return R3_ERR_ARG; }
    if (len < R3_FRAME_HDR_BYTES + R3_FRAME_CRC_BYTES || len > R3_MAX_FRAME_BYTES) {
        return R3_ERR_CRC;
    }
    payload_len = r3_read_be16(data + 6U);
    if ((size_t)payload_len + R3_FRAME_HDR_BYTES + R3_FRAME_CRC_BYTES != len) {
        return R3_ERR_CRC;
    }
    if ((payload_len % FIELD_BYTES) != 0U) { return R3_ERR_CRC; }
    rx_crc = r3_read_be16(data + R3_FRAME_HDR_BYTES + payload_len);
    calc_crc = wire_crc16_ccitt_false(data, R3_FRAME_HDR_BYTES + payload_len);
    if (rx_crc != calc_crc) { return R3_ERR_CRC; }

    hdr->tag = data[0];
    hdr->flags = data[1];
    hdr->step = r3_read_be16(data + 2U);
    hdr->frag_idx = data[4];
    hdr->frag_total = data[5];
    hdr->payload_len = payload_len;
    hdr->payload = data + R3_FRAME_HDR_BYTES;
    if (hdr->frag_total == 0U || hdr->frag_idx >= hdr->frag_total) { return R3_ERR_FRAG; }

    count = payload_len / FIELD_BYTES;
    if (count > max_elems || (count != 0U && elems == NULL)) { return R3_ERR_ARG; }
    for (i = 0U; i < count; ++i) {
        if (field_from_bytes_be(&tmp, hdr->payload + i * FIELD_BYTES) != FIELD_OK) {
            return R3_ERR_CANON;
        }
        elems[i] = tmp;
    }
    *out_count = count;
    return R3_OK;
}

int32_t r3_rem_from_opened(const FieldElement *opened)
{
    int32_t low = p255_centered_low16(opened);
    return low < 0 ? low + 32768 : low - 32768;
}

int r3_field_is_zero(const FieldElement *x)
{
    uint32_t acc = 0U;
    unsigned i;
    for (i = 0U; i < FIELD_LIMBS; ++i) { acc |= x->limb[i]; }
    return acc == 0U;
}
