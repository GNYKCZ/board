"""Check actual linked stack allocation against ARM's known call depth.

The reserve is a build gate, not a proof of interrupt or function-pointer peaks.
"""
import re

INTERRUPT_AND_UNKNOWN_RESERVE=1024

def check_stack(startup,map_text,callgraph,initial_sp):
    allocated=int(re.search(r"Stack_Size\s+EQU\s+(\S+)",startup.read_text())[1],0)
    section=re.search(r"^\s+0x([0-9a-fA-F]+)\s+(?:(?:-|0x[0-9a-fA-F]+)\s+)?0x([0-9a-fA-F]+)\s+Zero\s+RW\s+\d+\s+STACK\s+",map_text,re.M)
    assert section,"Linked STACK section not found"
    base,size=(int(section[i],16) for i in (1,2))
    assert size==allocated and base+size==initial_sp,"Vector/STACK allocation mismatch"
    assert allocated==4096,"Current three-board baseline reserves 4 KiB per MCU"
    html=callgraph.read_text()
    known=int(re.search(r"Maximum Stack Usage\s*=\s*(\d+)\s+bytes",html)[1])
    assert known+INTERRUPT_AND_UNKNOWN_RESERVE<=allocated,(
        f"Known call depth {known} + reserve {INTERRUPT_AND_UNKNOWN_RESERVE} exceeds stack {allocated}")
    return dict(stack_bytes=allocated,known_call_depth_bytes=known,
        remaining_after_known_depth_bytes=allocated-known,
        extra_reserve_required_bytes=INTERRUPT_AND_UNKNOWN_RESERVE,
        runtime_peak_measured=False)
