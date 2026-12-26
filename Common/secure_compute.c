#include "secure_compute.h"
#include <stddef.h>
#if defined(LIVE52_ESP32_FAST) && LIVE52_ESP32_FAST && defined(ESP_PLATFORM)
#include "esp_attr.h"
#define SC_IRAM IRAM_ATTR
#else
#define SC_IRAM
#endif

enum { EMPTY, PREFIX_SENT, PREFIX_OPEN, BOUND, SUFFIX_SENT, TERMINAL };

static SC_IRAM int valid(const FieldElement *values, unsigned count)
{
    unsigned i;
    if (values == NULL) { return 0; }
    for (i = 0U; i < count; ++i) {
        if (!field_is_canonical(&values[i])) { return 0; }
    }
    return 1;
}

void sc_abort(SecureMatrixRound *round)
{
    if (round != NULL) {
        round->phase = TERMINAL;
        round->u = NULL;
        round->v = NULL;
    }
}

static int prefix_impl(SecureMatrixRound *round, uint8_t party, const FieldElement *matrix,
              const FieldElement *state, const FieldElement *u, const FieldElement *v,
              const FieldElement **out, const FieldElement *cached)
{
    unsigned i;
    if (round == NULL || round->phase != EMPTY) { return -1; }
    sc_abort(round);
    if (party > 1U || out == NULL || !valid(matrix, SC_ROWS * SC_INNER) ||
        !valid(state, SC_PREFIX_INPUTS) || !valid(u, SC_ROWS * SC_INNER) || !valid(v, SC_INNER) ||
        (cached!=NULL && !valid(cached,SC_ROWS*SC_INNER))) { return -1; }
    /* valid() checks all inputs before use. Internal P255 operations
     * preserve canonical residues, including when an operand aliases out. */
    round->party = party;
    round->u = u;
    round->v = v;
    for (i = 0U; i < SC_ROWS * SC_INNER; ++i) {
        if (cached!=NULL) { round->prefix[i]=cached[i]; }
        else { p255_sub(&round->prefix[i], &matrix[i], &u[i]); }
    }
    for (i = 0U; i < SC_PREFIX_INPUTS; ++i) {
        unsigned offset = SC_ROWS * SC_INNER + i;
        p255_sub(&round->prefix[offset], &state[i], &v[i]);
    }
    round->phase = PREFIX_SENT;
    *out = round->prefix;
    return 0;
}

int sc_prefix(SecureMatrixRound *round,uint8_t party,const FieldElement *matrix,
              const FieldElement *state,const FieldElement *u,const FieldElement *v,const FieldElement **out)
{ return prefix_impl(round,party,matrix,state,u,v,out,NULL); }
int sc_prefix_cached(SecureMatrixRound *round,uint8_t party,const FieldElement *matrix,
              const FieldElement *state,const FieldElement *u,const FieldElement *v,const FieldElement **out,
              const FieldElement *cached)
{ return prefix_impl(round,party,matrix,state,u,v,out,cached); }

int sc_open_prefix(SecureMatrixRound *round, const FieldElement *peer)
{
    unsigned row, col, i;
    if (round == NULL || round->phase != PREFIX_SENT) { return -1; }
    if (!valid(peer, SC_PREFIX_WORDS)) {
        sc_abort(round);
        return -1;
    }
    for (i = 0U; i < SC_PREFIX_WORDS; ++i) {
        p255_add(&round->prefix[i], &round->prefix[i], &peer[i]);
    }
    for (row = 0U; row < SC_ROWS; ++row) {
        FieldAccumulator sum;
        field_acc_init(&sum,NULL);
        for (col = 0U; col < SC_INNER; ++col) {
            unsigned offset = row * SC_INNER + col;
            FieldElement left = round->u[offset];
            const FieldElement *e = &round->prefix[offset];
            /* 公开交叉项只归 party 0。整行最多10项后统一约简。 */
            if (round->party == 0U) { p255_add(&left, &left, e); }
            field_acc_product_canonical(&sum, e, &round->v[col]);
            if (col < SC_PREFIX_INPUTS) {
                field_acc_product_canonical(&sum, &left, &round->prefix[SC_ROWS * SC_INNER + col]);
            } else {
                round->suffix[row * SC_INPUT + col - SC_PREFIX_INPUTS] = left;
            }
        }
        (void)field_acc_finish(&round->base[row],&sum);
    }
    /* 只保留测量对应的 V 分量，释放 U/V 工作区供后续阶段复用。 */
    for (i = 0U; i < SC_INPUT; ++i) {
        round->input_mask[i] = round->v[SC_PREFIX_INPUTS + i];
    }
    round->u = NULL;
    round->v = NULL;
    round->phase = PREFIX_OPEN;
    return 0;
}

int sc_bind(SecureMatrixRound *round, const FieldElement *w)
{
    unsigned i;
    if (round == NULL || round->phase != PREFIX_OPEN) { return -1; }
    sc_abort(round);
    if (!valid(w, SC_ROWS)) { return -1; }
    for (i = 0U; i < SC_ROWS; ++i) {
        p255_add(&round->base[i], &round->base[i], &w[i]);
    }
    round->phase = BOUND;
    return 0;
}

SC_IRAM int sc_suffix(SecureMatrixRound *round, const FieldElement *input, FieldElement *out)
{
    unsigned i;
    if (round == NULL || round->phase != BOUND) { return -1; }
    sc_abort(round);
    if (out == NULL || !valid(input, SC_INPUT)) { return -1; }
    for (i = 0U; i < SC_INPUT; ++i) {
        p255_sub(&round->input_mask[i], &input[i], &round->input_mask[i]);
        out[i] = round->input_mask[i];
    }
    round->phase = SUFFIX_SENT;
    return 0;
}

enum { TRUNC_EMPTY, TRUNC_PREPARED, TRUNC_EXPORTED, TRUNC_TERMINAL };

void sc_trunc_abort(SecureTruncationRound *round)
{
    if (round != NULL) { round->phase = TRUNC_TERMINAL; }
}

SC_IRAM int sc_trunc_prepare(SecureTruncationRound *round, uint8_t party, const FieldElement *raw,
                     const FieldElement *r, const FieldElement *r_prime)
{
    static const FieldElement half = {{32768U}};
    unsigned i;
    if (round == NULL || round->phase != TRUNC_EMPTY) { return -1; }
    sc_trunc_abort(round);
    if (party > 1U || !valid(raw, SC_STATE) || !valid(r, SC_STATE) ||
        !valid(r_prime, SC_STATE)) { return -1; }
    for (i = 0U; i < SC_STATE; ++i) {
        FieldElement mask;
        /* base=m_i+r'_i，掩码为 base+2^16*r_i，只有 P1 加半单位。 */
#if LIVE52_COMPACT
        /* All three arrays passed valid() above. Use the same canonical
         * operations without repeating input checks on every temporary. */
        p255_add(&round->base[i], &raw[i], &r_prime[i]);
        p255_scale(&mask, &r[i]);
        p255_add(&mask, &mask, &round->base[i]);
        if (party == 0U) { p255_add(&mask, &mask, &half); }
#else
        (void)field_add(&round->base[i], &raw[i], &r_prime[i]);
        (void)field_scale_q16(&mask, &r[i]);
        (void)field_add(&mask, &mask, &round->base[i]);
        if (party == 0U) { (void)field_add(&mask, &mask, &half); }
#endif
        round->masked[i] = mask;
    }
    round->party = party;
    round->phase = TRUNC_PREPARED;
    return 0;
}

SC_IRAM int sc_trunc_p2_message(SecureTruncationRound *round, FieldElement *out)
{
    unsigned i;
    if (round == NULL || round->party != 1U || round->phase != TRUNC_PREPARED) { return -1; }
    sc_trunc_abort(round);
    if (out == NULL) { return -1; }
    for (i = 0U; i < SC_STATE; ++i) { out[i] = round->masked[i]; }
    round->phase = TRUNC_EXPORTED;
    return 0;
}

SC_IRAM int sc_trunc_finish(SecureTruncationRound *round, const FieldElement *peer, FieldElement *out)
{
    unsigned i;
    if (round == NULL || round->phase != (round->party == 0U ? TRUNC_PREPARED : TRUNC_EXPORTED)) {
        return -1;
    }
    sc_trunc_abort(round);
    if (out == NULL || (round->party == 0U ? !valid(peer, SC_STATE) : peer != NULL)) { return -1; }
    for (i = 0U; i < SC_STATE; ++i) {
        FieldElement numerator = round->base[i];
        if (round->party == 0U) {
            FieldElement opened, correction;
            int32_t low = 0;
#if LIVE52_COMPACT
            p255_add(&opened, &round->masked[i], &peer[i]);
            low = p255_centered_low16(&opened);
#else
            (void)field_add(&opened, &round->masked[i], &peer[i]);
            (void)field_centered_low_bits(&low, &opened, 16U);
#endif
            /* 减 2^15 后再中心化等价于翻转符号半区。
             * 先恢复 opened 的中心代表元，不能先在 q 内减半单位再恢复。 */
            low += low < 0 ? 32768 : -32768;
            (void)field_from_i64(&correction, low);
#if LIVE52_COMPACT
            p255_sub(&numerator, &numerator, &correction);
        }
        p255_unscale(&out[i], &numerator);
#else
            (void)field_sub(&numerator, &numerator, &correction);
        }
        (void)field_unscale_q16(&out[i], &numerator);
#endif
    }
    return 0;
}

SC_IRAM int sc_finish(SecureMatrixRound *round, const FieldElement *peer, FieldElement *out)
{
    FieldElement opened[SC_INPUT];
    unsigned row, col;
    if (round == NULL || round->phase != SUFFIX_SENT) { return -1; }
    sc_abort(round);
    if (out == NULL || !valid(peer, SC_INPUT)) { return -1; }
    for (col = 0U; col < SC_INPUT; ++col) {
#if LIVE52_COMPACT
        /* sc_suffix set input_mask and valid() checked the entire peer vector. */
        p255_add(&opened[col], &round->input_mask[col], &peer[col]);
#else
        (void)field_add(&opened[col], &round->input_mask[col], &peer[col]);
#endif
    }
    for (row = 0U; row < SC_ROWS; ++row) {
        FieldAccumulator sum;
        field_acc_init(&sum,&round->base[row]);
        for (col = 0U; col < SC_INPUT; ++col) {
            field_acc_product_canonical(&sum, &round->suffix[row * SC_INPUT + col], &opened[col]);
        }
        (void)field_acc_finish(&out[row],&sum);
    }
    return 0;
}
