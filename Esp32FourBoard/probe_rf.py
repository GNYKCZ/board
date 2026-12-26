#!/usr/bin/env python3
"""Active 250-300 packet multi-channel & multi-rate RF probe for 4-board ESP-NOW wireless Live52."""
import argparse
import re
import time
import serial

PORTS = {"G": "COM17", "P1": "COM18", "P2": "COM19"}
RATE_NAMES = {
    0: "MCS7_LGI(65M)",
    1: "MCS4_LGI(39M)",
    2: "11G_54M",
    3: "11G_24M",
    4: "11G_12M",
    5: "MCS4_SGI(43M)",
    6: "MCS5_LGI(52M)",
    7: "11G_48M",
    8: "11G_36M",
}


def open_port(port):
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = 0.08
    s.dtr = False
    s.rts = False
    s.open()
    s.reset_input_buffer()
    return s


def cmd(s, line, wait=0.25, until=None, max_wait=12.0):
    s.reset_input_buffer()
    s.write((line + "\n").encode())
    s.flush()
    t0 = time.monotonic()
    out = []
    while True:
        chunk = s.read(4096)
        if chunk:
            out.append(chunk.decode(errors="replace"))
            joined = "".join(out)
            if until and until in joined:
                break
        el = time.monotonic() - t0
        if until:
            if el >= max_wait:
                break
        elif el >= wait:
            break
    return "".join(out)


def parse_kv(text):
    return {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", text)}


def parse_peer_macfail(stats_text):
    m = re.search(r"link P[12]->G .*?macfail=(\d+)", stats_text)
    return int(m.group(1)) if m else 0


def set_rf(ser, ch, pwr, rate):
    for role in ("P1", "P2", "G"):
        cmd(ser[role], f"channel {ch}", wait=0.10)
        cmd(ser[role], f"power {pwr}", wait=0.08)
        cmd(ser[role], f"rate {rate}", wait=0.08)
        cmd(ser[role], "clearstats", wait=0.08)
    time.sleep(0.10)


def run_probe(ser, ch, pwr, rate, count, gap_ms):
    set_rf(ser, ch, pwr, rate)
    raw = cmd(ser["G"], f"probe {count} {gap_ms}", until="r2_p99=", max_wait=count * gap_ms / 1000.0 + 8.0)
    time.sleep(0.05)
    raw += ser["G"].read(4096).decode(errors="replace")
    line = ""
    for ln in raw.splitlines():
        if ln.startswith("PROBE "):
            line = ln
            break
    if not line:
        return None
    kv = parse_kv(line)
    p1_mf = parse_peer_macfail(cmd(ser["P1"], "stats", wait=0.20))
    p2_mf = parse_peer_macfail(cmd(ser["P2"], "stats", wait=0.20))
    kv["pmf1"] = p1_mf
    kv["pmf2"] = p2_mf
    kv["mf_tot"] = kv.get("mf1", 0) + kv.get("mf2", 0) + p1_mf + p2_mf
    kv["lost_tot"] = kv.get("lost1", 0) + kv.get("lost2", 0)
    return kv


def score_key(r):
    # Strictly prioritize 0 lost, minimal total macfail (all 4 directions),
    # minimal >6ms/>4ms spikes, then p99, then max, then p50.
    return (
        r["lost_tot"],
        r["mf_tot"],
        r["gt10"],
        r["gt6"],
        r["p99"],
        r["max"],
        r["p50"],
    )


def fmt_row(r):
    rn = RATE_NAMES.get(r["rate"], str(r["rate"]))
    return (
        f"ch={r['ch']:2d} rate={r['rate']}({rn:13s}) pwr={r['pwr']:2d} | "
        f"lost={r['lost_tot']:2d} mf={r['mf_tot']:3d} (G:{r['mf1']}/{r['mf2']} P:{r['pmf1']}/{r['pmf2']}) | "
        f"p50={r['p50']:4d} p95={r['p95']:4d} p99={r['p99']:5d} max={r['max']:5d} us | "
        f">4ms={r['gt4']:3d} >6ms={r['gt6']:2d} >10ms={r['gt10']:2d}"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--count", type=int, default=300, help="Packets per (ch, rate) combo (default 300)")
    ap.add_argument("--gap", type=int, default=10, help="Inter-probe gap in ms (default 10)")
    ap.add_argument("--power", type=int, default=78, help="TX power quarter-dBm (default 78)")
    ap.add_argument("--channels", default="1,3,5,6,8,9,10,11,12,13", help="Comma-separated channel list")
    ap.add_argument("--rates", default="1,5,6,2,7,8,3", help="Comma-separated rate IDs for stage-2 sweep")
    ap.add_argument("--base-rate", type=int, default=1, help="Base rate for stage-1 channel sweep")
    ap.add_argument("--top-ch", type=int, default=3, help="How many top channels enter stage-2 rate sweep")
    ap.add_argument("--lock", action="store_true", help="Commit winner to NVS and sync-reboot all 3 ESP32s")
    args = ap.parse_args()

    channels = [int(x) for x in args.channels.split(",") if x.strip()]
    rates = [int(x) for x in args.rates.split(",") if x.strip()]

    ser = {k: open_port(v) for k, v in PORTS.items()}
    try:
        print("=== Passive Wi-Fi Scan on G ===")
        scan_out = cmd(ser["G"], "scan", until="SCAN_END", max_wait=8.0)
        for ln in scan_out.splitlines():
            if ln.startswith("SCAN") or ln.startswith("  AP"):
                print(ln)

        print(f"\n=== Stage 1: Active Channel Sweep ({args.count} pkts, gap={args.gap}ms, pwr={args.power}, rate={args.base_rate}) ===")
        s1 = []
        for ch in channels:
            r = run_probe(ser, ch, args.power, args.base_rate, args.count, args.gap)
            if r:
                s1.append(r)
                print("  " + fmt_row(r), flush=True)
            else:
                print(f"  ch={ch:2d} PROBE FAILED", flush=True)

        s1.sort(key=score_key)
        top_chs = [r["ch"] for r in s1[: args.top_ch]]
        print(f"\nTop {len(top_chs)} channels from Stage 1: {top_chs}")

        print(f"\n=== Stage 2: Active Multi-Rate Sweep on {top_chs} ({args.count} pkts each) ===")
        all_res = list(s1)
        seen = {(r["ch"], r["rate"]) for r in s1}
        for ch in top_chs:
            for rate in rates:
                if (ch, rate) in seen:
                    continue
                seen.add((ch, rate))
                r = run_probe(ser, ch, args.power, rate, args.count, args.gap)
                if r:
                    all_res.append(r)
                    print("  " + fmt_row(r), flush=True)
                else:
                    print(f"  ch={ch:2d} rate={rate} PROBE FAILED", flush=True)

        all_res.sort(key=score_key)
        print("\n=== Ranked Top 10 Configurations ===")
        for idx, r in enumerate(all_res[:10], 1):
            print(f"  #{idx:2d} {fmt_row(r)}")

        win = all_res[0]
        print(f"\nWINNER: ch={win['ch']} rate={win['rate']} ({RATE_NAMES.get(win['rate'], win['rate'])}) pwr={win['pwr']}")

        if args.lock:
            print("\n=== Locking Winner into NVS & Sync-Rebooting P1, P2, G ===")
            set_rf(ser, win["ch"], win["pwr"], win["rate"])
            for role in ("P1", "P2", "G"):
                ser[role].write(b"reset\n")
                ser[role].flush()
                time.sleep(0.15)
            time.sleep(2.5)
            for role in ("G", "P1", "P2"):
                st = cmd(ser[role], "status", wait=0.35)
                for ln in st.splitlines():
                    if ln.startswith("FC4 "):
                        print(f"  {role}: {ln}")
    finally:
        for s in ser.values():
            s.close()


if __name__ == "__main__":
    main()
