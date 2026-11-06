"""Test-only owner wrapper: ensure startup never retries material exhaustion."""
import ctypes as c
import json
from check_three_gateway import BOARD, OUT, build

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    wrapper=OUT/'gateway_terminal_owner.c'
    wrapper.write_text('#include "'+(BOARD/'Gateway/APP/gateway.c').as_posix()+'"\n'
                       'void host_material_failure(void) { (void)business_fail(GW_BUS_MATERIAL,1U); }\n')
    gateway,_=build(wrapper)
    gateway.Gateway_Init()
    gateway.host_material_failure()
    records=(c.c_uint32*10).in_dll(gateway,'g_gateway_records')
    for now in range(2,40002):
        gateway.host_poll(now)
        assert records[0]==4 and records[1]==106 and records[5]==0
    assert gateway.ThreeBoardTest_Start(40002)==-1
    events=[]
    while (event:=gateway.Records_NextProgress()): events.append(event)
    assert 11 not in events,events  # PROGRESS_RETRY
    summary=dict(passed=True,terminal_error=106,polls_without_retry=40000,outputs=0,events=events,
                 scope='Actual C startup owner, injected material error; modeled host time')
    (OUT/'m127-terminal.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))

if __name__=='__main__': main()
