#ifndef P25519_CYCLE_PROBE_H
#define P25519_CYCLE_PROBE_H
#include <stdint.h>

typedef struct {
    uint32_t available, self_check;
    uint32_t prefix50, dealer30, suffix10, scale8;
} P255CycleReport;

extern volatile P255CycleReport p255_cycle_report;
void p255_bench_run(void);
#endif
