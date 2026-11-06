#include "client_dealer.h"
#include <string.h>

enum { V_END = 2U * SC_INNER, U_END = V_END + 2U * SC_ROWS * SC_INNER,
       W_END = U_END + SC_ROWS, MASK_END = W_END + 2U * SC_STATE };
enum { IDLE, RUNNING, READY };

static void wipe(void *data, size_t n)
{
    volatile uint8_t *p = (volatile uint8_t *)data;
    while (n-- != 0U) { *p++ = 0U; }
}

void client_dealer_clear(ClientDealer *job)
{
    wipe(job, sizeof(*job));
}

static int fail(ClientDealer *job)
{
    client_dealer_clear(job);
    return -1;
}

int client_dealer_begin(ClientDealer *job, const DealerSeed seeds[2],
                        uint64_t step, DealerRandom random, void *context)
{
    if (job == NULL || seeds == NULL || job->phase != IDLE || random == NULL || step == UINT64_MAX ||
        seeds[0].key == NULL || seeds[1].key == NULL || seeds[0].digest == NULL || seeds[1].digest == NULL ||
        memcmp(seeds[0].key, seeds[1].key, 32U) == 0 ||
        memcmp(seeds[0].digest, seeds[1].digest, 32U) == 0) { return -1; }
    wire_seed_stream_init(&job->stream[0], seeds[0].key, seeds[0].digest, step);
    wire_seed_stream_init(&job->stream[1], seeds[1].key, seeds[1].digest, step);
    job->random = random;
    job->random_context = context;
    job->phase = RUNNING;
    return 0;
}

static int apply_mask(ClientDealer *job, unsigned index, const FieldElement *first)
{
    uint8_t raw[FIELD_BYTES] = {0U};
    uint8_t midpoint[FIELD_BYTES] = {0U};
    FieldElement value, half;
    unsigned offset = (index & 1U) ? 14U : 2U;
    int status = job->random(job->random_context, raw + offset, FIELD_BYTES - offset);
    /* ell=16, kappa=62, lambda=64. r spans 110 bits, r-prime spans 16. */
    raw[offset] &= (uint8_t)(offset == 2U ? 0x3fU : 0xffU);
    midpoint[offset] = (uint8_t)(offset == 2U ? 0x20U : 0x80U);
    if (status == 0) {
        status = field_from_bytes_be(&value, raw) |
                 field_from_bytes_be(&half, midpoint);
        if (status == FIELD_OK) {
            status = field_sub(&value, &value, &half);
            if (status == FIELD_OK) {
                status = field_sub(&job->correction.masks[index / 2U][index & 1U], &value, first);
            }
        }
    }
    wipe(raw, sizeof(raw));
    wipe(&value, sizeof(value));
    return status;
}

int client_dealer_poll(ClientDealer *job)
{
    unsigned at = job->position, index, role = 0U;
    FieldElement value;
    enum WireSeedLabel label;
    int status;
    if (job->phase == READY) { return 1; }
    if (job->phase != RUNNING) { return -1; }
    if (job->multiply) {
        unsigned cell = (at - V_END - 1U) / 2U;
        FieldElement *sum = &job->correction.w[cell / SC_INNER];
        if (field_mul(&value, &job->pair, &job->v[cell % SC_INNER]) != FIELD_OK ||
            field_add(sum, sum, &value) != FIELD_OK) { return fail(job); }
        job->multiply = 0U;
        return 0;
    }
    if (at < U_END) {
        label = at < V_END ? WIRE_SEED_V : WIRE_SEED_U;
        index = (at < V_END ? at : at - V_END) / 2U;
        role = at & 1U;
    } else if (at < W_END) {
        label = WIRE_SEED_W;
        index = at - U_END;
    } else {
        label = (at - W_END) & 1U ? WIRE_SEED_R_PRIME : WIRE_SEED_R;
        index = (at - W_END) / 2U;
    }
    status = wire_seed_attempt(&job->stream[role], label, index, job->retry, &value);
    if (status < 0) { return fail(job); }
    if (status == 0) { return ++job->retry == 256U ? fail(job) : 0; }
    job->retry = 0U;
    if (at < U_END) {
        if (role == 0U) { job->pair = value; }
        else if (at < V_END) {
            if (field_add(&job->v[index], &job->pair, &value) != FIELD_OK) { return fail(job); }
        } else {
            if (field_add(&job->pair, &job->pair, &value) != FIELD_OK) { return fail(job); }
            job->multiply = 1U;
        }
    } else if (at < W_END) {
        FieldElement *sum = &job->correction.w[index];
        if (field_sub(sum, sum, &value) != FIELD_OK) { return fail(job); }
    } else if (apply_mask(job, at - W_END, &value) != 0) { return fail(job); }
    if (++job->position == MASK_END) { job->phase = READY; return 1; }
    return 0;
}

int client_dealer_take(ClientDealer *job, RuntimeCorrection *out)
{
    if (job->phase != READY || out == NULL) { return -1; }
    *out = job->correction;
    client_dealer_clear(job);
    return 0;
}
