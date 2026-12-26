"""Reset G/P1/P2 cleanly, wait for encrypted 3-way join & Live52 boot READY,
run one full 4096-step replay round, and capture full per-step latency + radio stats."""
import argparse
import csv
import json
import time
from pathlib import Path
import serial

PORTS = {"G": "COM17", "P1": "COM18", "P2": "COM19"}


def query(ser, cmd, wait=0.35):
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()
    t0 = time.time()
    buf = b""
    while time.time() - t0 < wait:
        n = ser.in_waiting
        if n:
            buf += ser.read(n)
            t0 = time.time()
            time.sleep(0.03)
        else:
            time.sleep(0.03)
    return buf.decode("utf-8", errors="replace").strip()


def query_retry(ser, cmd, wait=0.65, retries=4):
    marker = "FC4 role=" if cmd == "status" else ("rate_err=" if cmd == "stats" else "")
    out = ""
    for i in range(retries):
        if i == 0:
            ser.reset_input_buffer()
        ser.write((cmd + "\n").encode("ascii"))
        ser.flush()
        t0 = time.time()
        buf = b""
        while time.time() - t0 < wait:
            n = ser.in_waiting
            if n:
                buf += ser.read(n)
                t0 = time.time()
                time.sleep(0.04)
            else:
                time.sleep(0.04)
        cand = buf.decode("utf-8", errors="replace").strip()
        if cand:
            out = cand
        if out and (not marker or marker in out):
            return out
        time.sleep(0.4)
    return out


def open_port(dev):
    s = serial.Serial()
    s.port = dev
    s.baudrate = 115200
    s.timeout = 0.15
    s.write_timeout = 1.0
    s.dtr = False
    s.rts = False
    s.open()
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=110.0)
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--channel", type=int)
    ap.add_argument("--power", type=int)
    ap.add_argument("--rate", type=int)
    ap.add_argument("--period", type=int)
    ap.add_argument("--apply", type=int)
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    sers = {k: open_port(v) for k, v in PORTS.items()}
    try:
        if args.channel is not None or args.power is not None or args.rate is not None:
            for k, s in sers.items():
                if args.channel is not None:
                    print(k, query(s, f"channel {args.channel}", 0.25))
                if args.power is not None:
                    print(k, query(s, f"power {args.power}", 0.25))
                if args.rate is not None:
                    print(k, query(s, f"rate {args.rate}", 0.25))
            args.no_reset = False

        if not args.no_reset:
            for k in ("P1", "P2", "G"):
                sers[k].write(b"\nreset\n")
                sers[k].flush()
            time.sleep(2.5)
            # Re-open in case USB-CDC re-enumerated briefly
            for s in sers.values():
                try: s.close()
                except Exception: pass
            time.sleep(1.5)
            sers = {k: open_port(v) for k, v in PORTS.items()}

        # Wait up to 35s for online=1 AND G ready=1
        t0 = time.time()
        ready = False
        while time.time() - t0 < 35.0:
            st_g = query(sers["G"], "status", 0.35)
            if "online=1" in st_g and "m_rdy=1" in st_g:
                ready = True
                break
            if "fault=" in st_g and "fault=0" not in st_g:
                print("FAULT during startup:", st_g)
                break
            time.sleep(0.6)

        print("=== PRE-RUN STATUS ===")
        pre = {}
        for k, s in sers.items():
            st = query_retry(s, "status", 0.45)
            query(s, "clearstats", 0.2)
            pre[k] = st
            print(f"[{k}] {st}")
        if not ready:
            print("ABORT: G did not reach online=1 & ready=1")
            return 2

        print("\n=== STARTING 4096-STEP REPLAY ===")
        if args.period is not None:
            print(query(sers["G"], f"replay period {args.period}", 0.25))
        if args.apply is not None:
            print(query(sers["G"], f"replay apply {args.apply}", 0.25))
        start_out = query(sers["G"], "replay start", 0.35)
        print(start_out)

        t0 = time.time()
        done_line = ""
        buf = start_out + "\n"
        while time.time() - t0 < args.timeout:
            if "REPLAY_DONE" in buf:
                for line in buf.splitlines():
                    if "REPLAY_DONE" in line:
                        done_line = line
                break
            n = sers["G"].in_waiting
            if n:
                chunk = sers["G"].read(n).decode("utf-8", errors="replace")
                buf += chunk
                if "REPLAY_DONE" in buf:
                    for line in buf.splitlines():
                        if "REPLAY_DONE" in line:
                            done_line = line
                    break
            else:
                # Poll every ~2s if no unsolicited line yet
                if int((time.time() - t0) * 10) % 50 == 0:
                    pass
                time.sleep(0.1)
        print("DONE:", done_line or "(timed out waiting for REPLAY_DONE)")
        time.sleep(0.5)

        summary = query(sers["G"], "replay info", 0.5)
        print("\n=== REPLAY SUMMARY ===")
        print(summary)

        print("\n=== POST-RUN STATUS & RADIO STATS ===")
        post = {}
        stats = {}
        for k, s in sers.items():
            post[k] = query_retry(s, "status", 0.45)
            stats[k] = query_retry(s, "stats", 0.55)
            print(f"[{k}] {post[k]}\n{stats[k]}")
        phase = query_retry(sers["G"], "replay phase", 0.6)
        trace = query_retry(sers["G"], "trace", 0.8)
        if phase:
            (out / "phase.txt").write_text(phase + "\n", encoding="utf-8")
        if trace:
            (out / "trace_G.txt").write_text(trace + "\n", encoding="utf-8")

        # Dump all recorded steps
        rows = []
        n_steps = 0
        for tok in summary.split():
            if tok.startswith("steps="):
                n_steps = int(tok.split("=")[1].split("/")[0])
        for start in range(0, n_steps, 200):
            cnt = min(200, n_steps - start)
            resp = query(sers["G"], f"replay dump {start} {cnt}", 0.4)
            for line in resp.splitlines():
                if line.startswith("R "):
                    parts = line.split()
                    if len(parts) == 5:
                        rows.append((int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4])))
        with (out / "steps.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["step", "cmd_us", "confirm_us", "flags"])
            w.writerows(rows)
        (out / "report.json").write_text(
            json.dumps({"pre": pre, "done": done_line, "summary": summary, "post": post, "stats": stats, "dumped": len(rows)}, indent=2) + "\n",
            encoding="utf-8",
        )
        print(f"\nSaved {len(rows)} step records to {out / 'steps.csv'}")
        return 0
    finally:
        for s in sers.values():
            try: s.close()
            except Exception: pass


if __name__ == "__main__":
    raise SystemExit(main())
