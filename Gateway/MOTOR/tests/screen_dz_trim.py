"""Analyse and screen an IP570 dead-zone supplement for the zero-offset goal.

Three independent layers:

A. Static parking band. The three-state recurrence has a fixed point for every
   constant applied voltage. Solving ``request(y) = applied`` gives the
   parking map y(V); ``dy/dV`` is the static stiffness the loop offers against
   the measured static-friction hold voltage. This layer is model-free apart
   from the controller coefficients.
B. Linear transient. Same candidate matrix, no static friction: peak position,
   peak angle, settling and command headroom.
C. Static-friction screen. The calibrated and nominal nonlinear models with the
   measured breakaway band, with and without the supplement. These models do
   not contain pole-pivot friction, so they cannot reproduce the observed
   45 s hold; they only bracket angle and travel safety.

Usage:
  python -B Gateway/MOTOR/tests/screen_dz_trim.py --out results/....json
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

BOARD = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(BOARD / "tests"), str(BOARD / "Gateway/MOTOR")]
from analyze_adc_tuning import simulate  # noqa: E402
from ip570_fixed_delay import build_fixed_delay, with_effective_motor  # noqa: E402

# Supplement configuration. Units: Q16 metres, Q16 radians, Q32 volts.
DZ_ENTER_Q16 = 328        # 5.0 mm: look for a stuck cart above this error
DZ_EXIT_Q16 = 164         # 2.5 mm: release band
DZ_LIMIT_Q16 = 5243       # 80 mm: outside this the loop is already moving
DZ_ANGLE_Q16 = 2288       # 2 degrees
DZ_QUIET_Q16 = 15         # two encoder counts across the history window
DZ_MOVED_Q16 = 7          # one encoder count between two ticks ends a burst
DZ_PROGRESS_Q16 = 66      # 1 mm of progress resets the attempt counter
DZ_UNLOCK_Q16 = 131       # 2 mm of change re-arms a locked supplement
DZ_DWELL = 10             # 200 ms of confirmed stillness before a burst
DZ_PULSE = 6              # burst cap; a detected motion ends it earlier
DZ_COOLDOWN = 15          # 300 ms between bursts
DZ_ATTEMPTS = 2           # stop after two bursts without motion
DZ_BREAKAWAY_POS_Q32 = int(2.6 * 2**32)
DZ_BREAKAWAY_NEG_Q32 = int(3.1 * 2**32)
DZ_TRIM_MAX_Q32 = 3 << 31
HELD_POS_V, HELD_NEG_V = 1.718, 2.479   # 170706: 80 ms hold without travel


class Supplement:
    """Integer dead-zone supplement; mirrors the planned firmware block."""

    def __init__(self, mask):
        self.mask = np.asarray(mask, dtype=bool)
        total = len(self.mask)
        self.dwell = np.zeros(total, dtype=np.int64)
        self.active = np.zeros(total, dtype=np.int64)
        self.cooldown = np.zeros(total, dtype=np.int64)
        self.attempts = np.zeros(total, dtype=np.int64)
        self.attempt_position = np.zeros(total, dtype=np.int64)
        self.history = None
        self.bursts = np.zeros(total, dtype=np.int64)
        self.duty = np.zeros(total, dtype=np.int64)
        self.peak = np.zeros(total)
        self.locked = np.zeros(total, dtype=bool)

    def __call__(self, request, yq):
        # simulate() already hands over Q16 measurements.
        y16 = np.asarray(yq, dtype=np.int64)
        if self.history is None:
            self.history = np.repeat(y16[:, :1], 4, axis=1)
        else:
            self.history = np.concatenate((self.history[:, 1:], y16[:, :1]), axis=1)
        trim = np.zeros(len(request), dtype=np.int64)
        for row in range(len(request)):
            if not self.mask[row]:
                continue
            trim[row] = self._step(row, int(round(request[row] * 2**32)),
                                   int(y16[row, 0]), int(y16[row, 1]))
            if trim[row]:
                self.duty[row] += 1
                self.peak[row] = max(self.peak[row], abs(trim[row]) / 2**32)
        return request + trim / 2**32

    def _step(self, row, u_q32, position_q16, angle_q16):
        e = position_q16
        ae = abs(e)
        quiet = int(np.max(np.abs(e - self.history[row])))
        moved = abs(int(self.history[row][3]) - int(self.history[row][2])) >= DZ_MOVED_Q16
        direction = 1 if u_q32 > 0 else -1
        breakaway = DZ_BREAKAWAY_POS_Q32 if direction > 0 else DZ_BREAKAWAY_NEG_Q32
        lift = min(breakaway - abs(u_q32), DZ_TRIM_MAX_Q32)
        if lift <= 0:
            lift = 0
        if self.active[row]:
            leaves = (ae < DZ_EXIT_Q16 or ae > DZ_LIMIT_Q16 or abs(angle_q16) > DZ_ANGLE_Q16
                      or (u_q32 > 0 and u_q32 >= breakaway)
                      or (u_q32 < 0 and u_q32 <= -breakaway))
            if moved:
                # The cart answered; stop pushing and give the loop control back.
                self._finish(row, ae, moved=True)
                return 0
            if leaves:
                self._finish(row, ae, moved=False)
                return 0
            trim = direction * lift
            self.active[row] -= 1
            if self.active[row] == 0:
                self._finish(row, ae, moved=False)
            return trim
        if self.cooldown[row]:
            self.cooldown[row] -= 1
            return 0
        inside = (DZ_ENTER_Q16 <= ae <= DZ_LIMIT_Q16 and abs(angle_q16) <= DZ_ANGLE_Q16
                  and abs(u_q32) < breakaway and quiet <= DZ_QUIET_Q16
                  and self.attempts[row] < DZ_ATTEMPTS)
        if not inside:
            self.dwell[row] = 0
            if ae < DZ_EXIT_Q16:
                self.attempts[row] = 0
            elif (self.attempts[row] >= DZ_ATTEMPTS
                  and abs(ae - self.attempt_position[row]) >= DZ_UNLOCK_Q16):
                self.attempts[row] = 0
                self.locked[row] = False
            return 0
        self.dwell[row] += 1
        if self.dwell[row] < DZ_DWELL:
            return 0
        self.dwell[row] = 0
        self.active[row] = DZ_PULSE - 1
        self.attempt_position[row] = ae
        self.bursts[row] += 1
        return direction * lift

    def _finish(self, row, ae, *, moved):
        self.active[row] = 0
        self.cooldown[row] = DZ_COOLDOWN
        if moved or ae < DZ_EXIT_Q16:
            self.attempts[row] = 0
            self.locked[row] = False
        elif ae > self.attempt_position[row] - DZ_PROGRESS_Q16:
            self.attempts[row] += 1
            if self.attempts[row] >= DZ_ATTEMPTS:
                self.locked[row] = True


def candidate_specs():
    return [
        ("baseline_s6", (22000, 800, 3, 6, (48, 60)), False),
        ("s6_dz", (22000, 800, 3, 6, (48, 60)), True),
        ("s6_dz_qx30000", (30000, 800, 3, 6, (48, 60)), True),
        ("s6_dz_qx44000", (44000, 800, 3, 6, (48, 60)), True),
        ("s6_dz_qth2000", (22000, 2000, 3, 6, (48, 60)), True),
        ("s6_dz_qth2000_qx30000", (30000, 2000, 3, 6, (48, 60)), True),
        ("s3_dz", (22000, 800, 3, 3, (48, 60)), True),
        ("s9_dz", (22000, 800, 3, 9, (48, 60)), True),
        ("s6_dz_obs4050", (22000, 800, 3, 6, (40, 50)), True),
        ("s6_dz_obs5660", (22000, 800, 3, 6, (56, 60)), True),
        ("s6_dz_r2", (22000, 800, 2, 6, (48, 60)), True),
        ("s6_dz_r5", (22000, 800, 5, 6, (48, 60)), True),
    ]


def designs(plant):
    out = []
    for name, (qx, qa, r, s, decay), supplement_on in candidate_specs():
        design = build_fixed_delay(plant, lqr_q=(qx, 0, qa, 0, 0), lqr_r=r,
                                   voltage_change_weight=s, observer_decay=decay)
        out.append(dict(design, name=name, supplement=supplement_on,
                        weights=dict(qx=qx, q_theta=qa, r=r, s=s,
                                     observer_decay=list(decay))))
    return out


def parking_map(design):
    """Exact static map of the three-state recurrence.

    At a fixed point the observer rows give ``state = S (b_r V + b_y y + b_a a)``
    and the request row gives ``u = c_state state + c_r V + c_y y + c_a a``.
    Requiring ``u = V`` yields the linear parking law ``y = (V (1-p) - s a) / q``.
    """
    rows = np.asarray(design["matrix_q16"], dtype=np.float64) / 65536
    kept = rows[[0, 1, 2, 4]][:, [0, 1, 2, 4, 5]]
    a = kept[:2, :2]
    b_r, b_y, b_a = kept[:2, 2], kept[:2, 3], kept[:2, 4]
    c_state, c_r, c_y, c_a = kept[2, :2], kept[2, 2], kept[2, 3], kept[2, 4]
    inverse = np.linalg.inv(np.eye(2) - a)
    drive = c_state @ inverse
    p = float(drive @ b_r + c_r)
    q = float(drive @ b_y + c_y)
    s = float(drive @ b_a + c_a)
    return dict(voltage_to_park_mm_per_v=float((1.0 - p) / q * 1000.0),
                request_per_mm=float(q / 1000.0),
                angle_to_park_mm_per_deg=float(-s / q * 1000.0 * np.pi / 180.0),
                self_consistency=[p, q, s])


def linear_transient(designs_, plant, seconds=12.0):
    cases = [(f"x{position:+d}mm", position / 1000.0, .6, 0., 12., 1., 0., 0., 1., 0., 0., 0)
             for position in (0, 20, -20, 47, -46)]
    supplement = Supplement([d["supplement"] for d in designs_ for _ in cases])
    _, traces = simulate(designs_, plant, nonlinear=True, seconds=seconds, cases=cases,
                         capture_model=None, adc15=True, supplement=supplement)
    series = np.asarray(traces).reshape(-1, len(designs_), len(cases), 6)
    time = series[:, 0, 0, 0]
    out = {}
    for index, design in enumerate(designs_):
        values = series[:, index]
        x_mm, angle = values[:, :, 1] * 1000, np.rad2deg(values[:, :, 3])
        per_case = []
        for case, row in enumerate(cases):
            inside = (np.abs(x_mm[:, case]) <= 10) & (np.abs(angle[:, case]) <= .5)
            continuous = np.logical_and.accumulate(inside[::-1])[::-1]
            settle = float(time[np.flatnonzero(continuous)[0]]) if continuous.any() else None
            if settle is not None and (time[-1] - settle) < 5.0:
                settle = None
            per_case.append(dict(
                name=row[0], peak_position_mm=float(np.abs(x_mm[:, case]).max()),
                peak_angle_deg=float(np.abs(angle[:, case]).max()),
                peak_command_v=float(np.abs(values[:, case, 5]).max()),
                settle_s=settle,
                tail_p95_mm=float(np.quantile(np.abs(x_mm[-100:, case]), .95)),
                sustained=bool(settle is not None and (time[-1] - settle) >= 5.0)))
        entry = dict(weights=design["weights"], supplement=design["supplement"],
                     radius=design["quantized_closed_loop_radius"], cases=per_case)
        if design["supplement"]:
            base = index * len(cases)
            entry["supplement"] = dict(
                bursts=[int(supplement.bursts[base + k]) for k in range(len(cases))],
                active_steps=[int(supplement.duty[base + k]) for k in range(len(cases))],
                peak_v=round(float(supplement.peak[base:base + len(cases)].max()), 3),
                locked=[bool(v) for v in supplement.locked[base:base + len(cases)]])
        out[design["name"]] = entry
    return out


def friction_screen(designs_, plant, capture_model, seconds=30.0):
    cases = []
    for breakaway in (1.8, 2.2):
        cases += [
            (f"park+47.4/{breakaway}", .0474, 0., 0., 12., 1., 0., 0., 1., 0., breakaway, 0),
            (f"park-46.1/{breakaway}", -.0461, 0., 0., 12., 1., 0., 0., 1., 0., breakaway, 0),
            (f"start0/{breakaway}", 0., .6, 0., 12., 1., 0., 0., 1., 0., breakaway, 0),
            (f"bias+0.3/{breakaway}", .0474, 0., 0., 12., 1., 0., .3, 1., 0., breakaway, 0),
        ]
    cases.append(("spike/2.2", 0., .6, 0., 12., 1., 0., 0., 1., 0., 2.2, 300))
    supplement = Supplement([d["supplement"] for d in designs_ for _ in cases])
    _, traces = simulate(designs_, plant, nonlinear=True, seconds=seconds, cases=cases,
                         capture_model=capture_model, adc15=True, supplement=supplement)
    series = np.asarray(traces).reshape(-1, len(designs_), len(cases), 6)
    time = series[:, 0, 0, 0]
    out = {}
    for index, design in enumerate(designs_):
        values = series[:, index]
        x_mm, angle = values[:, :, 1] * 1000, np.rad2deg(values[:, :, 3])
        per_case = []
        for case, row in enumerate(cases):
            inside = (np.abs(x_mm[:, case]) <= 10) & (np.abs(angle[:, case]) <= .5)
            continuous = np.logical_and.accumulate(inside[::-1])[::-1]
            settle = float(time[np.flatnonzero(continuous)[0]]) if continuous.any() else None
            if settle is not None and (time[-1] - settle) < 5.0:
                settle = None
            per_case.append(dict(
                name=row[0], failed=bool(np.abs(angle[:, case]).max() > 20
                                         or np.abs(x_mm[:, case]).max() > 500),
                peak_angle_deg=float(np.abs(angle[:, case]).max()),
                tail_mean_mm=float(x_mm[-100:, case].mean()),
                tail_p95_mm=float(np.quantile(np.abs(x_mm[-100:, case]), .95)),
                tail_pp_mm=float(np.ptp(x_mm[-100:, case])),
                settle_s=settle,
                sustained=bool(settle is not None and (time[-1] - settle) >= 5.0)))
        entry = dict(weights=design["weights"], supplement=design["supplement"], cases=per_case)
        if design["supplement"]:
            base = index * len(cases)
            entry["bursts"] = [int(supplement.bursts[base + k]) for k in range(len(cases))]
        out[design["name"]] = entry
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--transient-seconds", type=float, default=12.)
    parser.add_argument("--friction-seconds", type=float, default=30.)
    parser.add_argument("--skip-models", default="")
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    factory = json.loads((BOARD / "tests/ip570_voltage_model.json").read_bytes())
    reference = json.loads((BOARD / "Gateway/TEST/three_session_ip570_drive.json").read_bytes())
    plant = with_effective_motor(factory, reference["effective_velocity_damping_per_s"],
                                 reference["effective_drive_accel_per_v"])
    calibration = json.loads((BOARD / "Gateway/MOTOR/tests/Build/ip570-drive/"
                              "capture-calibration.json").read_bytes())
    fitted = np.array([calibration["fitted"][key] for key in (
        "drive_accel_per_v", "velocity_decay_per_s", "angle_to_cart_accel", "sliding_accel",
        "gravity_rate_per_s2", "angular_decay_per_s", "cart_accel_to_angular")])
    candidates = designs(plant)
    report = dict(
        scope="Static parking band plus fixed-point and nonlinear screening. The nonlinear "
              "models carry cart friction only; pole-pivot friction is not modelled, so the "
              "observed 45 s hold cannot be reproduced and real-machine ranking still decides.",
        held_voltage=dict(positive_v=HELD_POS_V, negative_v=HELD_NEG_V),
        supplement=dict(enter_mm=DZ_ENTER_Q16 / 65.536, exit_mm=DZ_EXIT_Q16 / 65.536,
                        limit_mm=DZ_LIMIT_Q16 / 65.536,
                        angle_deg=round(DZ_ANGLE_Q16 * 180 / np.pi / 65536, 3),
                        quiet_counts=DZ_QUIET_Q16 / 7.12,
                        breakaway_pos_v=DZ_BREAKAWAY_POS_Q32 / 2**32,
                        breakaway_neg_v=DZ_BREAKAWAY_NEG_Q32 / 2**32,
                        dwell=DZ_DWELL, pulse=DZ_PULSE, cooldown=DZ_COOLDOWN,
                        attempts=DZ_ATTEMPTS), candidates={}, transient={}, friction={})
    for design in candidates:
        entry = dict(weights=design["weights"], supplement=design["supplement"],
                     radius=design["quantized_closed_loop_radius"],
                     lqr_q=design["lqr_q_diagonal"], gains=None)
        entry.update(parking_map(design))
        entry["parking_band_mm"] = dict(
            positive=entry["voltage_to_park_mm_per_v"] * HELD_POS_V,
            negative=-entry["voltage_to_park_mm_per_v"] * HELD_NEG_V,
            supplement_exit=DZ_EXIT_Q16 / 65.536)
        report["candidates"][design["name"]] = entry
    report["transient"] = linear_transient(candidates, plant, args.transient_seconds)
    for model in ("nominal", "fitted"):
        if model in args.skip_models:
            continue
        report["friction"][model] = friction_screen(
            candidates, plant, None if model == "nominal" else fitted, args.friction_seconds)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"{'candidate':30s} {'mm/V':>7s} {'band+':>7s} {'band-':>7s} {'radius':>8s} "
          f"{'peakV':>6s} {'peakDeg':>7s} {'settle':>7s}")
    for name, entry in report["candidates"].items():
        transient = report["transient"][name]["cases"]
        peak_v = max(c["peak_command_v"] for c in transient)
        peak_angle = max(c["peak_angle_deg"] for c in transient)
        settle = max((c["settle_s"] or 99) for c in transient)
        print(f"{name:30s} {entry['voltage_to_park_mm_per_v']:7.2f} "
              f"{entry['parking_band_mm']['positive']:7.1f} "
              f"{entry['parking_band_mm']['negative']:7.1f} {entry['radius']:8.4f} "
              f"{peak_v:6.2f} {peak_angle:7.2f} {settle:7.2f}")
    print(args.out.resolve())


if __name__ == "__main__":
    main()
