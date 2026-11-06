#ifndef DEALER_BENCHMARK_H
#define DEALER_BENCHMARK_H
#include <stdint.h>
typedef struct {
    uint32_t completed, failure, max_group_ms, total_ms, max_polls;
} DealerBenchmark;
extern volatile DealerBenchmark g_dealer_benchmark;
int dealer_benchmark(const volatile uint32_t *ticks);
#endif
