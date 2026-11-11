# Last modified: 2026-11-07 13:50:09 UTC+8.
"""Startup/reset scenarios using real G/P owners and the M v2 frame actor."""
import ctypes as c
import itertools
import json
from pathlib import Path
import shutil
import check_motor_three as h

out=h.OUT/"startup-v4"
out.mkdir(exist_ok=True)
serial=0
def fresh(kind,label):
    global serial
    serial+=1
    path=out/f"{kind}-{label}-{serial}.dll"
    shutil.copyfile(h.OUT/f"{kind}.dll",path)
    return c.CDLL(str(path))
def scenario(name,power,action=None,wait_s=1000,startup_only=False):
    h.gateway=fresh("gateway",name)
    peers=[fresh("p1",name),fresh("p2",name)]
    h.three.configure_abi(h.gateway,peers)
    h.gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
    actor=h.Actor(); actor.allow_s=False
    online=[False]*4; origins=list(power); acted=False; ready_at=None
    pending=[]; g_boot=1
    def reset(index,now):
        nonlocal actor,g_boot,ready_at
        ready_at=None
        if index==0:
            g_boot+=1
            h.gateway=fresh("gateway",name+"reset")
            h.three.configure_abi(h.gateway,peers)
            h.gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
            bkp=(c.c_uint32*2).in_dll(h.gateway,"mock_bkp")
            bkp[0]=g_boot
            h.gateway.Gateway_Init()
        elif index in (1,2):
            peers[index-1].host_init()
        else:
            oldboot=actor.boot
            actor=h.Actor(); actor.boot=oldboot+1; actor.allow_s=False
        origins[index]=now
    full_runs=2 if action=="after_done_all" else 1
    for now in range(max(power)+90000+(full_runs*h.STEPS*20 if h.LONG_RUN else 0)):
        for i in range(4):
            if not online[i] and now>=power[i]:
                online[i]=True
                if i==0: h.gateway.Gateway_Init()
                elif i<3: peers[i-1].host_init()
        for index,due in list(pending):
            if now>=due:
                reset(index,now); pending.remove((index,due))
        for pulse in range(8):
            if online[0]: h.gateway.host_poll(now-origins[0])
            if online[3]: actor.poll(now)
            for i,p in enumerate(peers):
                if online[i+1]: p.host_poll(now-origins[i+1])
            if all(online[1:3]) and all(p.host_peer_length() for p in peers):
                n=peers[0].host_peer_length()
                if n==peers[1].host_peer_length():
                    packets=[c.string_at(p.host_peer_data(),n) for p in peers]
                    peers[0].host_peer_deliver(packets[1],n)
                    peers[1].host_peer_deliver(packets[0],n)
            if online[0] and online[1]:
                g=h.gateway; p=peers[0]
                if p.host_uart_tx_length() and g.host_uart_rx_length()==p.host_uart_tx_length():
                    n=p.host_uart_tx_length(); g.host_uart_deliver(c.string_at(p.host_uart_tx_data(),n),n); p.host_uart_tx_done()
                if g.host_uart_tx_length():
                    n=g.host_uart_tx_length()
                    if p.host_uart_rx_length()==n:
                        p.host_uart_deliver(c.string_at(g.host_uart_tx_data(),n),n)
                    g.host_uart_tx_done()
            if online[0] and online[2]:
                g=h.gateway; p=peers[1]; n=g.host_spi_length()
                if n and p.host_spi_ready():
                    data=c.string_at(g.host_spi_tx_data(),n)
                    if p.host_spi_transmitting():
                        g.host_spi_complete(c.string_at(p.host_spi_tx_data(),n),n); p.host_spi_tx_done(n)
                    else:
                        p.host_spi_deliver(data,n)
                        reply=c.string_at(p.host_spi_tx_data(),min(n,h.three.BOOT_BYTES))
                        g.host_spi_complete(reply+bytes(max(0,n-h.three.BOOT_BYTES)),n)
            if online[0]:
                diag=(c.c_uint32*7).in_dll(h.gateway,"g_motor_test")
                if diag[1] and not getattr(actor,"reported_error",False):
                    actor.reported_error=True
                    debug=(c.c_uint32*12).in_dll(h.gateway,"g_gateway_business_records")
                    print("DEBUG",name,now,list(diag),list(debug),actor.mode,actor.row,flush=True)
                ready=bool(diag[5])
                if ready: assert all(online),(name,"READY before all boards powered")
                if ready and ready_at is None: ready_at=now
                if not acted and action in ("p1_prepare","p2_handshake","m_prepare"):
                    role=0 if action!="p2_handshake" else 1
                    stage=(c.c_uint32*12).in_dll(peers[role],"g_peer_service")[10]
                    if stage==(2 if action=="p2_handshake" else 5 if h.DRIVE else 4):
                        reset(3 if action=="m_prepare" else role+1,now); acted=True
                if not acted and action is not None and action not in ("p1_prepare","p2_handshake","m_prepare","after_done_all","running_all") and ready_at is not None and now-ready_at>=500:
                    if action=="all":
                        reset(0,now); pending[:]=[(2,now+1800),(1,now+3700),(3,now+6000)]
                    elif action=="after_s_m":
                        if h.DRIVE:
                            actor.allow_s=True
                            if diag[5] or not actor.sent_s: continue
                        else:
                            assert h.gateway.MotorTest_Start(now-origins[0])==0
                        reset(3,now)
                    else: reset(action,now)
                    acted=True
                if ready and ready_at is not None and now-ready_at>=wait_s and not pending and (action is None or acted or action in ("after_done_all","running_all")):
                    actor.allow_s=True
                if not actor.sent_s:
                    assert diag[3]==0,(name,"started without S",list(diag))
                    if ready and h.DRIVE:
                        assert all((c.c_uint32*2).in_dll(p,'g_peer_service')[1]==0 for p in peers),(name,'previews consumed control steps')
                if startup_only and actor.session:
                    assert actor.row==0 and all(online) and acted==(action is not None)
                    (out/(name+".json")).write_text(json.dumps(dict(passed=True,start_ms=now,power=power,action=action)))
                    print(name,"PASS startup",now,"ms",flush=True)
                    return
                if action=="running_all" and not acted and actor.row>=5:
                    reset(0,now); pending[:]=[(2,now+1800),(1,now+3700),(3,now+6000)]
                    acted=True
                    continue
                if diag[4]:
                    if action=="after_done_all" and not acted:
                        reset(0,now); pending[:]=[(2,now+1800),(1,now+3700),(3,now+6000)]
                        acted=True
                        continue
                    assert actor.row==h.STEPS,(name,actor.row)
                    packets=[bytes(p.host_export_byte(ord("D") if i==0 else 0) for i in range(4431 if h.LONG_RUN else 4367)) for p in peers]
                    assert h.gateway.Records_ExportStart()==0
                    b=c.c_uint8(); raw=bytearray()
                    while h.gateway.Records_ExportNext(c.byref(b)): raw.append(b.value)
                    summary,_,_=h.verify_run.verify_packets(raw,*packets,
                        h.session_profile,(h.BOARD/"tests"/h.KAT_NAME).read_bytes())
                    assert summary["passed"],(name,summary)
                    (out/(name+".json")).write_text(json.dumps(dict(passed=True,finish_ms=now,power=power,action=action)))
                    print(name,"PASS",now,"ms",flush=True)
                    return
    raise AssertionError((name,list(diag),actor.mode,actor.prepared))
if __name__=="__main__":
    for order in itertools.permutations(range(4)):
        power=[0]*4
        for rank,index in enumerate(order): power[index]=rank*700
        scenario("power_"+"".join(map(str,order)),power,startup_only=h.LONG_RUN)
    for index in range(4): scenario("reset_ready_"+str(index),(0,0,0,0),index,startup_only=h.LONG_RUN)
    scenario("all_resets_staggered",(0,0,0,0),"all",startup_only=h.LONG_RUN)
    scenario("m_reset_after_S",(0,0,0,0),"after_s_m",startup_only=h.LONG_RUN)
    scenario("p1_reset_during_prepare",(0,0,0,0),"p1_prepare",startup_only=h.LONG_RUN)
    scenario("p2_reset_during_handshake",(0,0,0,0),"p2_handshake",startup_only=h.LONG_RUN)
    scenario("m_reset_during_prepare",(0,0,0,0),"m_prepare",startup_only=h.LONG_RUN)
    scenario("long_power_delays",(70000,0,40000,10000),startup_only=h.LONG_RUN)
    scenario("all_resets_after_completed_run",(0,0,0,0),"after_done_all")
    scenario("all_resets_during_run",(0,0,0,0),"running_all")
    scenario("ready_waits_65s",(0,0,0,0),wait_s=65000,startup_only=h.LONG_RUN)
