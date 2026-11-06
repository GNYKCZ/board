#include "dealer_benchmark.h"
#include "client_dealer.h"
#include <string.h>

typedef struct {
    uint64_t step;
    uint8_t randomness[64], expected[208];
} DealerCase;
#include "dealer_kat.inc"

typedef struct {
    const uint8_t *bytes;
    size_t remaining;
} TestRandom;

volatile DealerBenchmark g_dealer_benchmark;
static ClientDealer job;

static int read_test_random(void *context, uint8_t *out, size_t length)
{
    TestRandom *source = context;
    if (length > source->remaining) { return -1; }
    memcpy(out, source->bytes, length);
    source->bytes += length;
    source->remaining -= length;
    return 0;
}

int dealer_benchmark(const volatile uint32_t *ticks)
{
    uint8_t digests[2][32];
    const DealerSeed seeds[2] = {{keys[0], digests[0]}, {keys[1], digests[1]}};
    uint32_t started = *ticks;
    unsigned i, j;
    g_dealer_benchmark.completed = 0U;
    g_dealer_benchmark.max_group_ms = 0U;
    g_dealer_benchmark.max_polls = 0U;
    g_dealer_benchmark.total_ms = 0U;
    g_dealer_benchmark.failure = 1U;
    for (i = 0U; i < 2U; ++i) {
        if (wire_context_digest_role(digests[i], "dealer-public", "dealer-25ms", "0", i) != 0 ||
            memcmp(digests[i], expected_digests[i], 32U) != 0) { return -1; }
    }
    for (i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        const DealerCase *test = &cases[i];
        TestRandom random = {test->randomness, sizeof(test->randomness)};
        RuntimeCorrection correction;
        unsigned polls = 0U;
        uint32_t start = *ticks, elapsed;
        int status;
        g_dealer_benchmark.failure = 2U;
        if (client_dealer_begin(&job, seeds, test->step, read_test_random, &random) != 0) { return -1; }
        do {
            status = client_dealer_poll(&job);
            ++polls;
        } while (status == 0);
        if (status != 1 || random.remaining != 0U || client_dealer_take(&job, &correction) != 0) {
            client_dealer_clear(&job);
            return -1;
        }
        elapsed = *ticks - start;
        if (elapsed > g_dealer_benchmark.max_group_ms) { g_dealer_benchmark.max_group_ms = elapsed; }
        if (polls > g_dealer_benchmark.max_polls) { g_dealer_benchmark.max_polls = polls; }
        g_dealer_benchmark.failure = 3U;
        for (j = 0U; j < 13U; ++j) {
            uint8_t raw[16];
            const FieldElement *value = j < 5U ? &correction.w[j] :
                                      &correction.masks[(j - 5U) / 2U][(j - 5U) & 1U];
            if (field_to_bytes_be(raw, value) != FIELD_OK ||
                memcmp(raw, test->expected + 16U * j, sizeof(raw)) != 0) { return -1; }
        }
        ++g_dealer_benchmark.completed;
    }
    g_dealer_benchmark.total_ms = *ticks - started;
    g_dealer_benchmark.failure = 0U;
    return 0;
}
