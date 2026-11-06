#include "p25519.h"
#include "cycle_probe.h"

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

/* Call after configuring the clock. The caller exports the completed report. */
void p255_bench_run(void)
{
    volatile uint32_t *demcr=(volatile uint32_t *)0xe000edfcUL;
    volatile uint32_t *ctrl=(volatile uint32_t *)0xe0001000UL;
    volatile uint32_t *counter=(volatile uint32_t *)0xe0001004UL;
    P255 x=p255_modulus, y, z;
    unsigned i;
    uint32_t start;
    p255_cycle_report.available=0;
    p255_cycle_report.self_check=0;
    p255_cycle_report.prefix50=p255_cycle_report.dealer30=0;
    p255_cycle_report.suffix10=p255_cycle_report.scale8=0;
    x.word[0]--;
    p255_scale(&y,&x);
    p255_unscale(&z,&y);
    for (i=0;i<8;++i) {
        if (x.word[i]!=z.word[i]) { return; }
    }
    {
        P255Accumulator acc={{0}};
        for (i=0;i<10;++i) { p255_acc_add(&acc,&x,&x); }
        p255_acc_finish(&z,&acc);
        if (z.word[0]!=10U) { return; }
        for (i=1;i<8;++i) { if (z.word[i]!=0U) { return; } }
    }
    p255_cycle_report.self_check=1;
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
