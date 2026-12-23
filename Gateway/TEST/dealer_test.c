#include "dealer_test.h"
#include "dealer.h"
#include <string.h>

typedef struct { uint64_t step; uint8_t randomness[64], expected[208]; } DealerCase;
#include "dealer_kat.inc"
typedef struct { const uint8_t *bytes; size_t remaining; } TestRandom;
volatile DealerTestRecords g_dealer_test;
static ClientDealer job;
static TestRandom random_input;
static uint8_t digests[2][32];
static uint32_t started, group_started, polls;
static unsigned active;

static int read_random(void *context, uint8_t *out, size_t length)
{
    TestRandom *source = context;
    if (length > source->remaining) { return -1; }
    memcpy(out, source->bytes, length);
    source->bytes += length;
    source->remaining -= length;
    return 0;
}

static int fail(unsigned reason)
{
    g_dealer_test.failure = reason;
    client_dealer_clear(&job);
    return -1;
}

int DealerTest_Init(uint32_t now)
{
    unsigned i;
    memset((void *)&g_dealer_test, 0, sizeof(g_dealer_test));
    client_dealer_clear(&job);
    started = now;
    active = 0U;
    for (i = 0U; i < 2U; ++i) {
        if (wire_context_digest_role(digests[i], "dealer-public", "dealer-25ms", "0", i) != 0 ||
            memcmp(digests[i], expected_digests[i], 32U) != 0) { return fail(1U); }
    }
    return 0;
}

int DealerTest_Poll(uint32_t now)
{
    const DealerSeed seeds[2] = {{keys[0], digests[0]}, {keys[1], digests[1]}};
    const DealerCase *test;
    RuntimeCorrection correction;
    unsigned j;
    int status;
    if (g_dealer_test.failure) { return -1; }
    if (g_dealer_test.completed == sizeof(cases) / sizeof(cases[0])) { return 1; }
    test = &cases[g_dealer_test.completed];
    if (!active) {
        random_input.bytes = test->randomness;
        random_input.remaining = sizeof(test->randomness);
        group_started = now;
        polls = 0U;
        if (client_dealer_begin(&job, seeds, test->step, read_random, &random_input) != 0) { return fail(2U); }
        active = 1U;
    }
    status = client_dealer_poll(&job);
    ++polls;
    if (status < 0) { return fail(3U); }
    if (status == 0) { return 0; }
    if (random_input.remaining != 0U || client_dealer_take(&job, &correction) != 0) { return fail(4U); }
    for (j = 0U; j < 13U; ++j) {
        uint8_t raw[FIELD_BYTES];
        const FieldElement *value = j < 5U ? &correction.w[j] :
                                  &correction.masks[(j - 5U) / 2U][(j - 5U) & 1U];
        if (field_to_bytes_be(raw, value) != FIELD_OK ||
            memcmp(raw, test->expected + j * 16U, 16U) != 0) { return fail(5U); }
    }
    if (now - group_started > g_dealer_test.max_group_ms) { g_dealer_test.max_group_ms = now - group_started; }
    if (polls > g_dealer_test.max_polls) { g_dealer_test.max_polls = polls; }
    ++g_dealer_test.completed;
    g_dealer_test.total_ms = now - started;
    active = 0U;
    return g_dealer_test.completed == sizeof(cases) / sizeof(cases[0]) ? 1 : 0;
}
