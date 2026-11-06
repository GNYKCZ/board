#include "p25519.h"

typedef struct {
    uint32_t available, self_check;
    uint32_t prefix50, dealer30, suffix10, scale8;
} P255CycleReport;

volatile P255CycleReport p255_cycle_report;
static volatile uint32_t cycle_sink;

static uint32_t dot_cycles(const P255 *x, const P255 *y, unsigned terms)
{
    volatile uint32_t *counter=(volatile uint32_t *)0xe0001004UL;
    uint32_t start=*counter, elapsed;
    unsigned row, col;
    for (row=0;row<5;++row) {
        P255Accumulator acc={{0}};
        P255 result;
        for (col=0;col<terms;++col) { p255_acc_add(&acc,x,y); }
        p255_acc_finish(&result,&acc);
        cycle_sink=result.word[row];
    }
    elapsed=*counter-start;
    return elapsed;
}

/* Call once from a board-side debugger harness after configuring the clock.
   Read p255_cycle_report in the debugger. No production caller is installed. */
void p255_bench_run(void)
{
    volatile uint32_t *demcr=(volatile uint32_t *)0xe000edfcUL;
    volatile uint32_t *ctrl=(volatile uint32_t *)0xe0001000UL;
    volatile uint32_t *counter=(volatile uint32_t *)0xe0001004UL;
    P255 x=p255_modulus, y, z;
    unsigned i;
    uint32_t start;
    p255_cycle_report.available=0;
    x.word[0]--;
    p255_scale(&y,&x);
    p255_unscale(&z,&y);
    p255_cycle_report.self_check=1;
    for (i=0;i<8;++i) {
        if (x.word[i]!=z.word[i]) { p255_cycle_report.self_check=0; return; }
    }
    *demcr|=1UL<<24;
    *ctrl|=1U;
    start=*counter;
    for (i=0;i<32;++i) { cycle_sink=*counter; }
    if (*counter==start) { return; }
    p255_cycle_report.available=1;
    p255_cycle_report.prefix50=dot_cycles(&x,&y,10);
    p255_cycle_report.dealer30=dot_cycles(&x,&y,6);
    p255_cycle_report.suffix10=dot_cycles(&x,&y,2);
    start=*counter;
    for (i=0;i<4;++i) {
        p255_scale(&y,&x);
        p255_unscale(&z,&y);
        cycle_sink=z.word[i];
    }
    p255_cycle_report.scale8=*counter-start;
}
