# Last modified: 2026-11-07 22:01:13 UTC+8.
"""Reproduce the drive firmware recurrence and sweep sample-to-PWM latency."""
import csv
from functools import lru_cache
import json
import math
from pathlib import Path
import random
import sys

BOARD = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent / "Build/ip570-drive/closed-loop-delay"
sys.dont_write_bytecode = True
sys.path.insert(0, str(BOARD / "tests"))
from archive_gateway_records import drive_applied_q32, drive_correction, drive_pwm, round_signed
from m127_reference import bounded_masks

MODEL = json.loads((BOARD / "tests/ip570_voltage_model.json").read_text())
SESSION = json.loads((BOARD / "Gateway/TEST/three_session_ip570_drive.json").read_text())
MATRIX = MODEL["matrix_q16"]
PREARM = SESSION["prearm_predict_q16"]
MASK_KEY = bytes.fromhex(SESSION["mask_key"])
P = MODEL["vendor_parameters"]
ML = P["m"] * P["l"]
ROD = P["J"] + P["m"] * P["l"] ** 2
MASS = P["M"] + P["m"] + P["I"] / P["r"] ** 2
FORCE = P["Km"] / (2 * P["R"] * P["r"])
DAMPING = FORCE * P["Ke"] / P["r"]
AC = MODEL["matrices"]["Ac"]
BC = [row[0] for row in MODEL["matrices"]["Bc"]]
PERIOD_US = 20000
ACK_AFTER_PWM_US = 350   # Assumed tail to M's acknowledgment transaction.
BLANK_US = 50           # Representative wait to the next 10 kHz PWM boundary.
ADC_CENTER_US = 100     # Representative effective time of the angle average.
Q16, Q32 = 1 << 16, 1 << 32


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def derivative(x, voltage, drive_scale):
    _, v, angle, omega = x
    sine, coupling = math.sin(angle), ML * math.cos(angle)
    rhs_x = FORCE * voltage * drive_scale - DAMPING * v + ML * sine * omega**2
    rhs_a = ML * P["g"] * sine
    determinant = MASS * ROD - coupling**2
    return (v, (ROD * rhs_x - coupling * rhs_a) / determinant,
            omega, (MASS * rhs_a - coupling * rhs_x) / determinant)


def integrate(x, duration_us, rhs, max_step_us):
    if duration_us <= 0:
        return x
    steps = math.ceil(duration_us / max_step_us)
    h = duration_us * 1e-6 / steps
    for _ in range(steps):
        a = rhs(x)
        b = rhs([v + h / 2 * d for v, d in zip(x, a)])
        c = rhs([v + h / 2 * d for v, d in zip(x, b)])
        d = rhs([v + h * dv for v, dv in zip(x, c)])
        x = [v + h / 6 * (da + 2 * db + 2 * dc + dd)
             for v, da, db, dc, dd in zip(x, a, b, c, d)]
    return x


@lru_cache(maxsize=None)
def input_response(duration_us):
    return integrate([0.] * 4, duration_us, lambda x: [dot(a, x) + b for a, b in zip(AC, BC)], 100)


def round_half(value):
    return math.floor(value + .5)


def measurement(x, angle, adc_offset):
    # A count-limited encoder and potentiometer at the calibrated nominal scale.
    # The angle sample is an average represented by its effective center time.
    enc = round_half(x / (7126872 / (1e6 * Q16)))
    adc = 3100 - round_half(angle / (100541688 / (1e6 * Q16))) + adc_offset
    return [round_half(enc * 7126872 / 1e6), round_half((3100 - adc) * 100541688 / 1e6)]


@lru_cache(maxsize=None)
def noise_words(i):
    return [item[1] for item in bounded_masks(MASK_KEY, SESSION["first_step"] + i)]


def simulate(deg, delay_us, *, rate=0., supply_v=12., release="first_pwm", compensate=False,
             travel_guard=True, adc_noise=False, drive_scale=1., max_step_us=500,
             scheduled=False, fixed_controller=False, carrier_blank_us=BLANK_US):
    """Angle/rate at preview or at early button release, as specified by release."""
    voltage = 0.
    x = [0., 0., math.radians(deg), rate]
    rng = random.Random(570)
    advance = lambda s, u, t: integrate(s, t, lambda z: derivative(z, u, drive_scale), max_step_us)
    offset = lambda: rng.choice((-1, 0, 0, 0, 1)) if adc_noise else 0
    early = {"button_30ms": 10000, "button_40ms": 20000}.get(release, 0)
    if early:
        before = measurement(x[0], x[2], 0)
        x = advance(x, 0., early)
    preview = measurement(x[0], x[2], offset())
    # At rest, the difference history is zero. For rate trials use the
    # steady-rate estimate the prearm filter would see from preceding motion.
    v_preview, omega_preview = (20 * (preview[0] - before[0]), 20 * (preview[1] - before[1])) if early else (0, round_half(rate * Q16))
    preview_state = [preview[0], v_preview, preview[1], omega_preview]
    aligned = (preview_state if scheduled and release == "first_sample"
               else [round_signed(dot(row, preview_state), 16) for row in PREARM])
    estimate = aligned
    matrix = MATRIX
    if fixed_controller:
        j = SESSION["observer_j_q16"]
        position_angle = aligned[::2]
        estimate = [aligned[1] - round_signed(dot(j[0], position_angle), 16),
                    aligned[3] - round_signed(dot(j[1], position_angle), 16), 0, 0]
        matrix = SESSION["matrix_q16"]
    if release == "preview" or early:
        x = advance(x, 0., PERIOD_US)
    elif release == "10ms_early":
        x = advance(x, 0., 10000)
    elif release not in ("first_pwm", "first_sample"):
        raise ValueError(release)
    adc_supply = round_half(supply_v * 1000 * 4096 / 36300)
    supply_mv = (adc_supply * 36300 + 2048) // 4096
    peak_pos = abs(x[0])
    peak_angle = abs(x[2])
    saturated = 0
    rows = []
    status = "no_settle"
    settle_ms = None
    trip_offset_us = 0
    for i in range(300):
        delay = delay_us[i % len(delay_us)] if isinstance(delay_us, tuple) else delay_us
        blank = min(carrier_blank_us, delay)
        held = i == 0 and release == "first_pwm"
        angle_sample = x if held else advance(x, voltage, min(ADC_CENTER_US, delay))
        y = measurement(x[0], angle_sample[2], offset())
        row = dict(round=i + 1, sample_ms=20 * i, delay_ms=delay / 1000,
                   position_mm=x[0] * 1000, angle_deg=math.degrees(x[2]),
                   velocity_mm_s=x[1] * 1000, omega_deg_s=math.degrees(x[3]),
                   sensor_position_mm=y[0] * 1000 / Q16, sensor_angle_deg=math.degrees(y[1] / Q16),
                   estimate_position_mm=(y[0] if fixed_controller else estimate[0]) * 1000 / Q16,
                   estimate_angle_deg=math.degrees((y[1] if fixed_controller else estimate[2]) / Q16),
                   request_v=None, applied_v=None, pwm=None, trip="")
        rows.append(row)
        if not 7000 <= supply_mv <= 14000:
            status = "supply"
        elif travel_guard and abs(y[0]) > 6554:
            status = "travel"
        elif abs(y[1]) > 22876:
            status = "run_angle"
        elif i == 0 and abs(y[1]) > 11438:
            status = "takeover_angle"
        if status != "no_settle":
            row["trip"] = status
            break
        values = [dot(a, estimate + y) for a in matrix]
        request = values[4]
        row["request_v"] = request / Q32
        if abs(request) > 128 * Q32:
            status = row["trip"] = "numeric"
            break
        pwm = drive_pwm(request, supply_mv)
        applied_q32 = drive_applied_q32(pwm, supply_mv)
        new_voltage = applied_q32 / Q32
        ack_deadline = 12000 if scheduled else 9000
        if delay + ACK_AFTER_PWM_US >= ack_deadline:
            status = row["trip"] = "deadline"
            trip_offset_us = ack_deadline
            if delay < trip_offset_us:
                # PWM can briefly be active before the ACK deadline trips.
                row.update(applied_v=new_voltage, pwm=pwm)
                if not held:
                    x = advance(x, voltage, delay - blank)
                    x = advance(x, 0., blank)
                x = advance(x, new_voltage, trip_offset_us - delay)
                peak_pos = max(peak_pos, abs(x[0]))
                peak_angle = max(peak_angle, abs(x[2]))
            break
        row.update(applied_v=new_voltage, pwm=pwm)
        saturated += abs(request) > (23 << 31) or abs(request) * 7200000 > (6900 * supply_mv << 32)
        estimate = [(value + n + 32768) // Q16 for value, n in zip(values, noise_words(i))]
        gain = SESSION["drive_correction_q30"] if fixed_controller else None
        correction = drive_correction(request, pwm, supply_mv, gain_q30=gain,
                                      pending_r=estimate[2] if fixed_controller else None)
        estimate = [x + d for x, d in zip(estimate, correction)]
        if compensate and delay:
            # Correct the residual caused by holding old PWM and by the blank
            # interval. B(s) is the voltage step response over the last s.
            full = input_response(PERIOD_US)
            before_blank = input_response(PERIOD_US - delay + blank)
            after = input_response(PERIOD_US - delay)
            for j in range(4):
                residual = (full[j] - before_blank[j]) * voltage - (full[j] - after[j]) * new_voltage
                estimate[j] += round_half(residual * Q16)
        if not held:
            x = advance(x, voltage, delay - blank)
            peak_pos = max(peak_pos, abs(x[0]))
            peak_angle = max(peak_angle, abs(x[2]))
            x = advance(x, 0., blank)
            peak_pos = max(peak_pos, abs(x[0]))
            peak_angle = max(peak_angle, abs(x[2]))
        x = advance(x, new_voltage, PERIOD_US - delay)
        peak_pos = max(peak_pos, abs(x[0]))
        peak_angle = max(peak_angle, abs(x[2]))
        voltage = new_voltage
    if status == "no_settle":
        outside = [row["sample_ms"] for row in rows if abs(row["angle_deg"]) > 1 or
                   abs(row["position_mm"]) > 10 or abs(row["velocity_mm_s"]) > 30 or
                   abs(row["omega_deg_s"]) > 5]
        settle_ms = (max(outside) + 20) if outside else 0
        if settle_ms <= rows[-1]["sample_ms"] - 1000:
            status = "settled"
        else:
            settle_ms = None
    delays = delay_us if isinstance(delay_us, tuple) else (delay_us,)
    result = dict(initial_deg=deg, initial_rate_rad_s=rate, delay_ms=[d / 1000 for d in delays],
                  supply_mv=supply_mv, release=release, delay_compensated=compensate,
                  travel_guard=travel_guard, adc_noise=adc_noise, drive_scale=drive_scale,
                  status=status, first_sample_deg=rows[0]["sensor_angle_deg"],
                  peak_position_mm=peak_pos * 1000, peak_angle_deg=math.degrees(peak_angle),
                  max_requested_v=max((abs(row["request_v"]) for row in rows if row["request_v"] is not None), default=None),
                  max_applied_v=max((abs(row["applied_v"]) for row in rows if row["applied_v"] is not None), default=None),
                  saturation_rounds=saturated, settled_ms=settle_ms,
                  trip_round=rows[-1]["round"] if rows[-1]["trip"] else None,
                  trip_ms=rows[-1]["sample_ms"] + trip_offset_us / 1000 if rows[-1]["trip"] else None,
                  trip_angle_deg=rows[-1]["sensor_angle_deg"] if rows[-1]["trip"] else None)
    return result, rows


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    summary, traces = {}, {}

    def add(label, angle, delay, **kwargs):
        summary[label], traces[label] = simulate(angle, delay, **kwargs)

    for angle in (2, 5, 7, 8, 9, 9.9, 10):
        for delay in (0, 4000, 5500, 6500, 8000, 8500, 8750):
            add(f"a{angle}-d{delay}", angle, delay)
    for angle in (7, 8, 9, 9.9):
        for delay in (0, 5500, 6500, 8000, 8500):
            for correction in (False, True):
                add(f"diagnostic-a{angle}-d{delay}-c{int(correction)}", angle, delay,
                    compensate=correction, travel_guard=False)
    for angle in (8, 9.9):
        for delay in (5500, 6500, 8000):
            add(f"comp-a{angle}-d{delay}", angle, delay, compensate=True)
        for supply in (7, 10, 12):
            add(f"supply-a{angle}-v{supply}", angle, 6500, supply_v=supply)
        for mode in ("first_sample", "10ms_early", "preview", "button_30ms", "button_40ms"):
            add(f"release-a{angle}-{mode}", angle, 6500, release=mode)
        for rate in (-.2, .2):
            add(f"moving-a{angle}-w{rate}", angle, 6500, rate=rate, release="preview")
        add(f"jitter-a{angle}", angle, (5200, 6400, 7900, 5800, 8200), adc_noise=True)
        add(f"drive-loss-a{angle}", angle, 6500, drive_scale=.9)
    for angle in (8, 9.9):
        reference, _ = simulate(angle, 6500, travel_guard=False, max_step_us=250)
        base = summary[f"diagnostic-a{angle}-d6500-c0"]
        assert reference["status"] == base["status"]
        assert abs(reference["peak_position_mm"] - base["peak_position_mm"]) < .1
    for calculated, expected in zip(input_response(PERIOD_US), MODEL["matrices"]["Bp"]):
        assert abs(calculated - expected[0]) < 1e-9
    for label in ("a2-d6500", "a5-d6500", "a8-d6500", "a9.9-d6500", "a10-d6500",
                  "a9.9-d0", "a9.9-d8750", "diagnostic-a9.9-d6500-c0", "diagnostic-a9.9-d6500-c1"):
        print(label, summary[label])
    (OUT / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    with (OUT / "trajectory.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=["case", *next(iter(traces.values()))[0]])
        writer.writeheader()
        for label, rows in traces.items():
            writer.writerows(dict(case=label, **row) for row in rows)


def fixed_delay_comparison():
    cases = {
        "legacy_10ms": (10000, False, 0, "first_sample"),
        "reduced_10ms": (10000, True, 0, "first_sample"),
        "reduced_carrier_50us": (10050, True, 50, "first_sample"),
        "reduced_carrier_100us": (10100, True, 100, "first_sample"),
        "reduced_preview_carrier_50us": (10050, True, 50, "preview"),
    }
    for label, (delay, reduced, blank, release) in cases.items():
        result, rows = simulate(-4.13, delay, scheduled=True, fixed_controller=reduced,
                                carrier_blank_us=blank, release=release, travel_guard=False,
                                max_step_us=250)
        peak = max(row["angle_deg"] for row in rows)
        last_outside = max(row["sample_ms"] for row in rows if abs(row["angle_deg"]) > .2)
        first_pwm = rows[0]["pwm"]
        reversal = next(row["round"] for row in rows if row["pwm"] * first_pwm < 0)
        assert result["status"] == "settled" and last_outside < 5000
        print(f"{label}: peak {peak:+.3f} deg, ±0.2 deg at {(last_outside + 20)/1000:.3f} s, "
              f"travel {result['peak_position_mm']:.2f} mm, first reversal round {reversal}")


if __name__ == "__main__":
    if sys.argv[1:] == ["--fixed-10ms"]:
        fixed_delay_comparison()
    else:
        main()
