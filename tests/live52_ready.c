#include <assert.h>
#include "../motor/REMOTE/motor_ready.h"

int main(void)
{
    MrReadyGate g={0};
    /* Trial 02: edge at 210 us, Y transfer ends at 216 us. */
    assert(!MrReadyHigh(&g,316,1,0));
    assert(!MrReadyHigh(&g,317,1,1));
    assert(!MrReadyHigh(&g,321,1,0));
    assert(!MrReadyHigh(&g,3540,3,1));
    assert(!MrReadyHigh(&g,3547,3,1));
    assert(MrReadyHigh(&g,3548,3,1));
    g.tracking=0;
    assert(!MrReadyHigh(&g,65530,4,1));
    assert(!MrReadyHigh(&g,1,4,1));
    assert(MrReadyHigh(&g,2,4,1));
    assert(!MrReadyHigh(&g,3,5,1));
    assert(!MrReadyHigh(&g,12,6,1));
    assert(MrReadyHigh(&g,20,6,1));
    return 0;
}
