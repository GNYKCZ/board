#include "client_dealer.h"
#include "dealer_benchmark.h"
#include <assert.h>
#include <string.h>

static int fail_random(void *context, uint8_t *out, size_t length)
{
    (void)context;
    memset(out, 0xa5, length);
    return -1;
}

int main(void)
{
    static ClientDealer job;
    static const ClientDealer cleared;
    uint32_t ticks = 0U;
    uint8_t keys[2][32] = {{1U}, {2U}}, digests[2][32] = {{3U}, {4U}};
    const DealerSeed seeds[2] = {{keys[0], digests[0]}, {keys[1], digests[1]}};
    const DealerSeed repeated[2] = {{keys[0], digests[0]}, {keys[0], digests[1]}};
    RuntimeCorrection output, sentinel;
    unsigned count = 0U;
    int status;
    assert(dealer_benchmark(&ticks) == 0 && g_dealer_benchmark.completed == 8U);
    assert(g_dealer_benchmark.max_polls > 115U); /* At least one rejected HMAC. */
    assert(client_dealer_begin(&job, seeds, UINT64_MAX, fail_random, NULL) == -1);
    assert(client_dealer_begin(&job, repeated, 1U, fail_random, NULL) == -1);
    assert(client_dealer_begin(&job, seeds, 1U, fail_random, NULL) == 0);
    assert(client_dealer_begin(&job, seeds, 2U, fail_random, NULL) == -1);
    memset(&sentinel, 0x5a, sizeof(sentinel));
    output = sentinel;
    assert(client_dealer_take(&job, &output) == -1);
    do {
        status = client_dealer_poll(&job);
        assert(++count <= 256U * 85U + 30U);
    } while (status == 0);
    assert(status == -1 && memcmp(&job, &cleared, sizeof(job)) == 0);
    assert(client_dealer_take(&job, &output) == -1 && memcmp(&output, &sentinel, sizeof(output)) == 0);
    return 0;
}
