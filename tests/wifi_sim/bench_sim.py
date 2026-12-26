"""Run the actual WifiBench adapters and Arduino code against the Live52 host motor."""
import argparse
import csv
import ctypes as C
import heapq
import json
import math
import os
from pathlib import Path
import random
import shutil
import check_arduino_radio as radio
import simulate as sim


def run(args):
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cc = shutil.which("gcc") or "D:/mingw64/bin/gcc.exe"
    if not args.reuse:
        sim.build(cc, out, bench=True)
        radio.build(out, shared=True)
    os.add_dll_directory(str(radio.CPP.resolve().parent))
    boards = [C.CDLL(str(out / (name + ".dll"))) for name in ("g", "p1", "p2")]
    g, p1, p2 = boards
    g.MrDrivePwm.argtypes = [C.c_int64, C.c_uint32]
    g.MrDrivePwm.restype = C.c_int32
    g.host_m_cs_begin.argtypes = [C.c_void_p]
    g.host_m_cs_end.argtypes = [C.c_char_p]
    r = C.CDLL(str(out / "radio.dll"))
    r.bench_status.restype = C.c_char_p
    r.bench_begin()
    g.Gateway_Init()
    p1.host_init()
    p2.host_init()
    motor = sim.Motor(g)
    tx = [C.create_string_buffer(64) for _ in boards]
    rx = [C.create_string_buffer(64) for _ in boards]
    online = [C.c_uint.in_dll(b, "g_wifi_online") for b in boards]
    faults = [C.c_uint.in_dll(b, "g_wifi_fault") for b in boards]
    for i,b in enumerate(boards):
        b.WifiPrepare(tx[i])
    events, available, frames, lost = [], 0, 0, 0
    packet = C.create_string_buffer(1500)
    rng = random.Random(570)
    step = 25
    for now in range(0, 15_000_000 + args.slots*motor.period, step):
        for i,start in enumerate((2*args.stagger,0,args.stagger)):
            if now==start:
                r.bench_launch(i)
        while events and events[0][0] <= now:
            _, data = heapq.heappop(events)
            r.bench_arrive(data, len(data))
        if now and now % args.cell_us == 0:
            for i,b in enumerate(boards):
                b.WifiComplete(rx[i])
                r.bench_spi(i,rx[i],tx[i])
                b.WifiDispatch()
                b.WifiPrepare(tx[i])
        r.bench_poll(now)
        while (n := r.bench_take(packet)):
            data = packet.raw[:n]
            frames += 1
            available = max(now,available) + args.overhead + rng.randint(0,50) + math.ceil((n-2)*8/24)
            selected = data[5] == 0 if args.drop=="ack" else data[5] != 0
            if args.loss and motor.sample is not None and selected and lost < args.loss:
                lost += 1
            else:
                heapq.heappush(events,(available,data))
        for b,ready in zip(boards,online):
            if ready.value:
                for _ in range(8):
                    if not b.host_poll(now):
                        break
        if motor.row < args.slots or motor.pending:
            motor.poll(now)
        if any(x.value for x in faults) or g.host_g_failed() or motor.failure or p1.host_peer_error() or p2.host_peer_error():
            break
        if g.host_m_completed()==args.slots and (args.slots<4096 or g.host_m_terminal()):
            break
    with (out/"bench.csv").open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow(("slot","sample_us","command_us","request_q32","simulated_pwm","apply_age_us"))
        w.writerows(motor.rows)
    times=sorted(row[2] for row in motor.rows)
    report=dict(slots=args.slots,completed=g.host_m_completed(),terminal=bool(g.host_m_terminal()),
                now_us=now,cell_us=args.cell_us,overhead_us=args.overhead,frames=frames,lost=lost,
                injected=args.drop,stagger_us=args.stagger,
                faults=[x.value for x in faults],errors=[g.host_g_error(),g.host_m_error(),p1.host_peer_error(),p2.host_peer_error()],
                motor_failure=motor.failure,max_us=max(times,default=None),
                p99_us=times[math.ceil(.99*len(times))-1] if times else None,
                min_ready_us=min(motor.ready_margins,default=None),
                radio=[r.bench_status(i).decode().splitlines()[0] for i in range(3)])
    if args.reference:
        with args.reference.open() as f:
            expected=[tuple(int(row[k]) for k in ("request_q32","simulated_pwm","apply_age_us")) for row in csv.DictReader(f)]
        report["matches_wired"]=expected[:len(times)]==[tuple(row[3:]) for row in motor.rows]
    print(json.dumps(report,indent=2))
    (out/"bench.json").write_text(json.dumps(report,indent=2)+"\n")
    if (report["completed"]!=args.slots or (args.slots==4096 and not report["terminal"]) or
        any(report["faults"]+report["errors"]) or motor.failure or not report.get("matches_wired",True) or
        any("fault=0 " not in s for s in report["radio"])):
        raise SystemExit("Bench run did not pass")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,default=sim.ROOT/"tests/Build/bench-model")
    p.add_argument("--slots",type=int,default=128)
    p.add_argument("--cell-us",type=int,default=75)
    p.add_argument("--overhead",type=int,default=200)
    p.add_argument("--loss",type=int,default=0,help="drop this many selected packets after first sample")
    p.add_argument("--drop",choices=("ack","data"),default="ack")
    p.add_argument("--stagger",type=int,default=0,help="microseconds between P1, P2 and G module startup")
    p.add_argument("--reference",type=Path)
    p.add_argument("--reuse",action="store_true")
    args=p.parse_args()
    if not 1<=args.slots<=4096 or args.cell_us<75 or args.cell_us%25 or args.stagger%25 or min(args.loss,args.overhead,args.stagger)<0:
        p.error("Invalid run parameters")
    run(args)
