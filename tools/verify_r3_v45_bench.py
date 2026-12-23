"""End-to-end Stage 2A real-board Bench qualification for Research 3 v4.5.

Runs on four physical STM32F103C8T6 boards (G/P1/P2/M) with NO PA5 press:
  1. Complete 4096-step no-motor Bench run + live52_budget check + exact 4096/4096 oracle match
  2. 15-second idle-wait start stability test (for Stage 2B PA5 readiness)
  3. 4 cryptographic tamper/missing-frame tests (Gate 1, Gate 2 MAC, Gate 2 alpha, R5 missing)
  4. 2 real physical single-board hardware NRST disconnect tests (P1 and P2)
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import flash_r3_v45 as F
import live52_budget as B


def rotl32(v, n):
    return ((v << n) | (v >> (32 - n))) & 0xFFFFFFFF


def qr(s, a, b, c, d):
    s[a] = (s[a] + s[b]) & 0xFFFFFFFF; s[d] = rotl32(s[d] ^ s[a], 16)
    s[c] = (s[c] + s[d]) & 0xFFFFFFFF; s[b] = rotl32(s[b] ^ s[c], 12)
    s[a] = (s[a] + s[b]) & 0xFFFFFFFF; s[d] = rotl32(s[d] ^ s[a], 8)
    s[c] = (s[c] + s[d]) & 0xFFFFFFFF; s[b] = rotl32(s[b] ^ s[c], 7)


def chacha20_block(key32, nonce12, counter):
    state = list(struct.unpack("<4I", b"expand 32-byte k"))
    state += list(struct.unpack("<8I", key32))
    state += [counter & 0xFFFFFFFF]
    state += list(struct.unpack("<3I", nonce12))
    w = state[:]
    for _ in range(10):
        qr(w, 0, 4, 8, 12); qr(w, 1, 5, 9, 13); qr(w, 2, 6, 10, 14); qr(w, 3, 7, 11, 15)
        qr(w, 0, 5, 10, 15); qr(w, 1, 6, 11, 12); qr(w, 2, 7, 8, 13); qr(w, 3, 4, 9, 14)
    return struct.pack("<16I", *[(w[i] + state[i]) & 0xFFFFFFFF for i in range(16)])


def trunc_div(a, b):
    return -((-a) // b) if a < 0 else (a // b)


def rr_away_zero(x, shift):
    half = 1 << (shift - 1)
    return ((x + half) >> shift) if x >= 0 else -((-x + half) >> shift)


def c_center_S(v):
    r = v % 65536
    return r - 65536 if r >= 32768 else r


def mr_drive_pwm(u_q32, supply_mv):
    limit = 12 * (1 << 32)
    if u_q32 > limit:
        u_q32 = limit
    elif u_q32 < -limit:
        u_q32 = -limit
    pwm = trunc_div(u_q32 * 7200000, supply_mv << 32)
    return max(-6900, min(6900, pwm))


def fmt_fixed3(v):
    sign = "-" if v < 0 else ""
    av = abs(v)
    return f"{sign}{av // 1000}.{av % 1000:03d}"


def trace_scale_q16(val_q16, factor):
    p = val_q16 * factor
    return trunc_div(p + (-32768 if p < 0 else 32768), 65536)


def build_reference_rows():
    fix = json.loads((ROOT / "Build/r3_v45/fixture.json").read_text(encoding="ascii"))
    M_obs = fix["M_obs"]
    R_u = fix["R_u"]
    L_q30 = [fix["L_q30"][0][0], fix["L_q30"][1][0]]
    key_mask = bytes.fromhex(fix["key_mask"])
    pv = (ROOT / "motor/REMOTE/public_vectors_ip570.h").read_text(encoding="ascii", errors="ignore")
    mo = re.search(r"mr_public_y\s*\[\s*24\s*\]\s*\[\s*2\s*\]\s*=\s*\{(.*?)\};", pv, re.S)
    nums = [int(x) for x in re.findall(r"-?\d+", mo.group(1))]
    mr_y = [(nums[2 * i], nums[2 * i + 1]) for i in range(24)]
    supply_mv = (1354 * 36300 + 2048) // 4096
    x_obs = [0, 0]
    a_q16 = 0
    out = []
    for row_idx in range(4096):
        step = row_idx + 1
        y = [0, 0] if row_idx == 0 else [trunc_div(mr_y[row_idx % 24][0], 8), trunc_div(mr_y[row_idx % 24][1], 8)]
        s = [x_obs[0], x_obs[1], a_q16, y[0], y[1]]
        y_obs = [sum(M_obs[r][c] * s[c] for c in range(5)) for r in range(2)]
        u_q32 = sum(R_u[c] * s[c] for c in range(5))
        pwm = mr_drive_pwm(u_q32, supply_mv)
        applied_q32 = trunc_div(pwm * supply_mv * (1 << 32), 7200000)
        voltage = pwm * supply_mv
        deci_mv = trunc_div(voltage + (-360 if voltage < 0 else 360), 720)
        mm = trace_scale_q16(y[0], 1000000)
        deg = trace_scale_q16(y[1], 5729578)
        out.append(f"{step},{fmt_fixed3(mm)},{fmt_fixed3(deg)},{fmt_fixed3(deci_mv)}")
        if step < 4096:
            nonce = b"R3" + bytes([3, 0]) + struct.pack("<Q", step)
            blk = chacha20_block(key_mask, nonce, 1)
            ell = [struct.unpack_from("<H", blk, 2 * j)[0] - 32768 for j in range(2)]
            d_q16 = [rr_away_zero(L_q30[j] * (applied_q32 - u_q32), 46) for j in range(2)]
            a_q16 = rr_away_zero(applied_q32, 16)
            x_obs = [(y_obs[j] + ell[j] - c_center_S(y_obs[j] + ell[j])) // 65536 + d_q16[j] for j in range(2)]
    return out


def parse_kv(line):
    return {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", line)}


def reset_and_ready(g, m, p1, p2):
    p1.dtr = False; p2.dtr = False; m.dtr = False
    F.swd_run("-Rst")
    time.sleep(0.3)
    for s in (m, p1, p2):
        s.rts = True
    time.sleep(0.09)
    for s in (m, p1, p2):
        s.rts = False
    g.reset_input_buffer(); p1.reset_input_buffer(); p2.reset_input_buffer()
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        raw = g.readline()
        if raw and b"FOUR BOARDS READY" in raw:
            time.sleep(0.15)
            return
    raise RuntimeError(f"Did not reach FOUR BOARDS READY; P1={p1.read_all()!r} P2={p2.read_all()!r}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path(r"E:\secure\tmp\r3_v45_bench_final"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    ref_rows = build_reference_rows()

    F.check_ports()
    with F.open_uart("COM20", 0.04) as g, F.open_uart("COM14", 0.04) as m, \
         F.open_uart("COM12", 0.04) as p1, F.open_uart("COM10", 0.04) as p2:

        # 1. Complete 4096-step Bench run
        print("\n=== PART 1: Full 4096-step No-Motor Bench Run ===", flush=True)
        reset_and_ready(g, m, p1, p2)
        mv_pre = F.ask(m, "V", "MT V ", 0.8)
        gm_pre = F.ask(g, "m", "MOTOR start=", 0.8)
        gv_pre = F.ask(g, "v", "R3 phase=", 0.8)
        assert "bench=1" in mv_pre and "ready=1" in gm_pre and "phase=3" in gv_pre

        g.reset_input_buffer(); p1.reset_input_buffer(); p2.reset_input_buffer()
        m.write(b"!")
        start = last = time.monotonic()
        first_t = None
        rows = []
        with (args.out / "trace.log").open("w", encoding="ascii", errors="replace") as tf:
            while time.monotonic() - start < 105.0:
                raw = g.readline()
                if raw:
                    s = raw.decode("ascii", "replace").strip()
                    if s:
                        tf.write(s + "\n")
                        if re.match(r"^\d+,", s):
                            r = int(s.split(",")[0])
                            rows.append(s)
                            last = time.monotonic()
                            if first_t is None:
                                first_t = last
                            if r <= 3 or r % 1024 == 0 or r == 4096:
                                print(f"  ROW {s}", flush=True)
                            if r == 4096:
                                break
                        elif s.startswith("F ") or "FAIL" in s:
                            raise RuntimeError(f"Bench run failed: {s}")
                elif first_t and time.monotonic() - last > 3.5:
                    raise RuntimeError("Bench run timed out mid-run")
        time.sleep(0.5)
        summary_lines = []
        for lbl, dev, cmd, mark in [
            ("G m", g, "m", "MOTOR start="),
            ("G v", g, "v", "R3 phase="),
            ("G j", g, "j", "RT "),
            ("G r", g, "r", "RF "),
            ("M J", m, "J", "MT RT "),
            ("M V", m, "V", "MT V "),
        ]:
            ln = F.ask(dev, cmd, mark, 1.0)
            print(f"  {lbl}: {ln}", flush=True)
            summary_lines.append(ln)
        (args.out / "summary.log").write_text("\n".join(summary_lines) + "\n", encoding="ascii")

        for nm, dev, cmd in [("G_t", g, b"t"), ("M_T", m, b"T")]:
            dev.reset_input_buffer(); dev.write(cmd); time.sleep(0.35)
            txt = dev.read_all().decode("ascii", "replace").strip()
            print(f"  {nm}: {txt}", flush=True)
            (args.out / f"{nm}.log").write_text(txt + "\n", encoding="ascii")

        B.check(B.record(args.out / "summary.log", "RT "),
                B.record(args.out / "summary.log", "MT RT "), shared=True)
        assert rows == ref_rows, "Trace mismatch vs exact R3 v4.5 oracle!"
        digest = hashlib.sha256(("\n".join(rows) + "\n").encode("ascii")).hexdigest()
        print(f"PASS PART 1: 4096/4096 exact match ({last - first_t:.3f}s), SHA256={digest}", flush=True)

        # 2. 15-second idle-wait readiness test
        print("\n=== PART 2: 15s Idle-Wait Readiness Check ===", flush=True)
        reset_and_ready(g, m, p1, p2)
        time.sleep(15.0)
        g.reset_input_buffer(); p1.reset_input_buffer(); p2.reset_input_buffer()
        m.write(b"!")
        ok = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.5 and len(ok) < 25:
            raw = g.readline()
            if raw:
                s = raw.decode("ascii", "replace").strip()
                if re.match(r"^\d+,", s):
                    ok.append(int(s.split(",")[0]))
        assert ok == list(range(1, 26)), f"15s idle failed: {ok}"
        print(f"PASS PART 2: 15s idle -> steps 1..{ok[-1]} clean", flush=True)

        # 3. 4 Cryptographic Tamper & Missing-Frame Tests (step 50)
        cases = [
            ("1", 9,  "Gate 1 state-prefix sigma^F tamper (R3_ERR_GATE1=-9)"),
            ("2", 10, "Gate 2 truncation MAC sigma^O tamper (R3_ERR_GATE2_MAC=-10)"),
            ("3", 11, "Gate 2 output alpha check tamper (R3_ERR_GATE2_ALPHA=-11)"),
            ("4", 7,  "Round 5 missing peer frame (R3_ERR_MISSING_PEER=-7)"),
        ]
        for ch, want_err, desc in cases:
            print(f"\n=== PART 3.{ch}: {desc} ===", flush=True)
            reset_and_ready(g, m, p1, p2)
            assert f"tamper={ch}" in F.ask(g, ch, "R3 phase=", 0.8)
            g.reset_input_buffer(); p1.reset_input_buffer(); p2.reset_input_buffer()
            m.write(b"!")
            t0 = time.monotonic()
            while time.monotonic() - t0 < 5.0:
                raw = g.readline()
                if raw and (raw.startswith(b"F ") or b"FAIL" in raw):
                    break
            time.sleep(0.25)
            gv = F.ask(g, "v", "R3 phase=", 0.8)
            gm = F.ask(g, "m", "MOTOR start=", 0.8)
            mj = F.ask(m, "J", "MT RT ", 0.8)
            kv, km, kmj = parse_kv(gv), parse_kv(gm), parse_kv(mj)
            print(f"  G v: {gv}", flush=True)
            print(f"  M J: {mj} | P1={p1.read_all().decode('ascii','replace').strip()} | P2={p2.read_all().decode('ascii','replace').strip()}", flush=True)
            assert kv["phase"] == 9 and kv["err"] == want_err and kv["fault_step"] == 50
            assert kv["delivered"] == 49 and km["count"] == 49 and kmj["n"] == 49
            print(f"PASS PART 3.{ch}: ABORT step=50 err=-{want_err} delivered=49 M_n=49 (0 bad cmds)", flush=True)

        # 4. 2 Physical Hardware Board Disconnect Tests (P1 and P2 NRST)
        for idx, (victim, vser) in enumerate([("P1", p1), ("P2", p2)], start=1):
            print(f"\n=== PART 4.{idx}: Physical {victim} Hardware Disconnect (NRST) ===", flush=True)
            reset_and_ready(g, m, p1, p2)
            g.reset_input_buffer(); p1.reset_input_buffer(); p2.reset_input_buffer()
            m.write(b"!")
            killed = False
            t0 = time.monotonic()
            while time.monotonic() - t0 < 5.0:
                raw = g.readline()
                if raw:
                    s = raw.decode("ascii", "replace").strip()
                    if not killed and re.match(r"^\d+,", s) and int(s.split(",")[0]) >= 35:
                        vser.rts = True
                        killed = True
                        print(f"  Held {victim} NRST after row {s.split(',')[0]}", flush=True)
                    elif s.startswith("F ") or "FAIL" in s:
                        break
            time.sleep(0.3)
            gv = F.ask(g, "v", "R3 phase=", 0.8)
            gm = F.ask(g, "m", "MOTOR start=", 0.8)
            mj = F.ask(m, "J", "MT RT ", 0.8)
            honest = (p2 if victim == "P1" else p1).read_all().decode("ascii", "replace").strip()
            vser.rts = False
            kv, km, kmj = parse_kv(gv), parse_kv(gm), parse_kv(mj)
            print(f"  G v: {gv}", flush=True)
            print(f"  G m: {gm} | M J: {mj}", flush=True)
            print(f"  Honest peer: {honest}", flush=True)
            assert kv["phase"] == 9, f"Expected R3_GW_ABORTED(9), got {kv}"
            assert kv["err"] in (2, 7), f"Expected MISSING_PEER(7)/CRC(2), got {kv}"
            assert km["count"] <= kv["delivered"] and kmj["n"] <= kv["delivered"]
            assert kv["delivered"] < kv["fault_step"]
            print(f"PASS PART 4.{idx}: physical {victim} disconnect -> ABORT step={kv['fault_step']} err=-{kv['err']} delivered={kv['delivered']} M_n={kmj['n']} (0 bad cmds)", flush=True)

    print("\n=== ALL STAGE 2A REAL-BOARD GATES PASSED 100%! ===", flush=True)


if __name__ == "__main__":
    main()
