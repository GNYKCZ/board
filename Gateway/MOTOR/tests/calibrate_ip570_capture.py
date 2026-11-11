"""Fit and validate an effective IP570 model using consecutive four-board captures."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.optimize import least_squares
from scipy.signal import savgol_coeffs

BOARD = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(BOARD / "tests"), str(BOARD / "Gateway/MOTOR")]
from ip570_fixed_delay import build_fixed_delay, build_quiet_trial, with_effective_motor
from plot_full_trace import load_trace
from analyze_adc_tuning import capture_rhs, simulate

PERIOD_S = .020
APPLY_S = .010
HORIZON = 15
MAX_FIT_ANGLE_DEG = 3.8
COEFFICIENTS = (
    "drive_accel_per_v", "velocity_decay_per_s", "angle_to_cart_accel",
    "sliding_accel", "gravity_rate_per_s2", "angular_decay_per_s",
    "cart_accel_to_angular",
)
LIMITS = ([.03, .05, -10, 0, 20, 0, 1.5], [3, 40, 50, 4, 65, 12, 6])


def nominal_coefficients(plant):
    p = plant["vendor_parameters"]
    ac, bc = (np.asarray(plant["matrices"][name]) for name in ("Ac", "Bc"))
    coupling = p["m"] * p["l"] / (p["J"] + p["m"] * p["l"]**2)
    drive = bc[1, 0]
    return np.array([drive, -ac[1, 1], ac[1, 2], .55 * drive, coupling * p["g"], 0., coupling])


def capture(run, steps=None):
    trace = np.asarray(load_trace(run / "g-console.txt", 4096))[:steps]
    return trace[:, 1:3] / 65536, trace[:, 3] / 1000


def windows(measurement, applied, stride, minimum_travel=0., maximum_travel=np.inf):
    # Use only samples through t0 to estimate velocity. Subsequent measurements
    # are used for the window's score and motion class, never to advance it.
    derivative = savgol_coeffs(5, 2, deriv=1, delta=PERIOD_S, pos=4, use="dot")
    velocity = sliding_window_view(measurement, 5, axis=0) @ derivative
    starts = np.arange(10, len(measurement) - HORIZON, stride)
    observed = measurement[starts[:, None] + np.arange(HORIZON + 1)]
    travel = np.ptp(observed[:, :, 0], axis=1)
    choose = ((np.max(np.abs(observed[:, :, 1]), axis=1) <= np.deg2rad(MAX_FIT_ANGLE_DEG)) &
              (travel > minimum_travel) & (travel < maximum_travel))
    starts = starts[choose]
    initial = np.column_stack((measurement[starts, 0], velocity[starts - 4, 0],
                               measurement[starts, 1], velocity[starts - 4, 1]))
    voltage = applied[starts[:, None] + np.arange(-1, HORIZON)]
    return initial, voltage, observed[choose, 1:]


def replay(windows_, coefficients, horizon=HORIZON):
    initial, voltage, _ = windows_
    state = initial.copy()
    output = []
    for step in range(horizon):
        # The previous command stays on for the first 10 ms after sampling.
        for u, dt in ((voltage[:, step], APPLY_S), (voltage[:, step + 1], PERIOD_S - APPLY_S)):
            a = capture_rhs(state, u, coefficients)
            b = capture_rhs(state + dt / 2 * a, u, coefficients)
            c = capture_rhs(state + dt / 2 * b, u, coefficients)
            d = capture_rhs(state + dt * c, u, coefficients)
            state += dt / 6 * (a + 2 * b + 2 * c + d)
        output.append(state[:, [0, 2]].copy())
    return np.stack(output, axis=1)


def fit(train, nominal):
    fit_windows = tuple(np.concatenate(parts) for parts in zip(*train))
    if len(fit_windows[0]) < 40:
        raise ValueError("Too few moving windows to fit the capture model")

    def residual(coefficients):
        predicted = replay(fit_windows, coefficients, horizon=10)
        error = predicted[:, [2, 5, 9]] - fit_windows[2][:, [2, 5, 9]]
        return (error / [.001, np.deg2rad(.13)]).ravel()

    result = least_squares(residual, nominal, bounds=LIMITS, loss="soft_l1", max_nfev=75)
    if not result.success:
        raise ValueError(f"Capture model fit failed ({result.message})")
    return result.x, dict(windows=len(fit_windows[0]), evaluations=result.nfev,
                          active_bounds=[key for key, flag in zip(COEFFICIENTS, result.active_mask) if flag])


def errors(data, nominal, fitted):
    if not len(data[0]):
        return {"windows": 0}
    result = {"windows": len(data[0]), "horizon_ms": [100, 200, 300]}
    for label, coefficients in (("nominal", nominal), ("fitted", fitted)):
        error = (replay(data, coefficients) - data[2])[:, [4, 9, 14]] * [1000, 180 / np.pi]
        rms = np.sqrt(np.mean(error**2, axis=0))
        result[label] = dict(position_rmse_mm=rms[:, 0].tolist(), angle_rmse_deg=rms[:, 1].tolist())
    return result


def held_voltage(measurement, applied):
    # Four PWM intervals (80 ms) with at most two encoder counts of travel.
    position = sliding_window_view(measurement[:, 0], 6)
    voltage = sliding_window_view(applied[:-2], 4)
    still = np.ptp(position, axis=1) <= .000218
    return {
        label: float(np.max(np.min(voltage[still] * sign, axis=1), initial=0.))
        for label, sign in (("positive_v", 1), ("negative_magnitude_v", -1))
    }


def screen(plant, fitted):
    settings = {
        "s6": (22000, 800, 3, 6, (48, 60)),
        "qx38000": (38000, 800, 3, 6, (48, 60)),
        "s0": (22000, 800, 3, 0, (48, 60)),
        "vendor_aug": (18000, 6000, 3, 0, (48, 60)),
        "s0_observer52": (22000, 800, 3, 0, (52, 60)),
    }
    designs = [build_fixed_delay(plant, lqr_q=(qx, 0, qa, 0, 0), lqr_r=r,
                                 voltage_change_weight=s, observer_decay=decay)
               for qx, qa, r, s, decay in settings.values()]
    initial = [("start_s6", 0., .081), ("start_s0", 0., 1.832), ("start_vendor", 0., .601),
               ("left_20mm", -.020, 0.), ("right_20mm", .020, 0.), ("right_47mm", .0474, 0.)]
    cases = [(f"{name}/{breakaway}", x, angle, 0., 12.3, 1., .55, 0., 1., 0., breakaway, 0.)
             for name, x, angle in initial for breakaway in (1.4, 1.8, 2.0)]
    output = {}
    for label, model in (("nominal", None), ("fitted", fitted)):
        rows, traces = simulate(designs, plant, nonlinear=True, seconds=16, cases=cases,
                                capture_model=model, adc15=True)
        series = np.asarray(traces).reshape(-1, len(settings), len(cases), 6)
        results = {}
        for index, (name, run) in enumerate(zip(settings, rows)):
            values = series[:, index]
            x, theta = values[:, :, 1] * 1000, np.rad2deg(values[:, :, 3])
            case_results = []
            for i, case in enumerate(run["cases"]):
                inside = (np.abs(x[:, i]) <= 10) & (np.abs(theta[:, i]) <= .5)
                continuous = np.flatnonzero(np.logical_and.accumulate(inside[::-1])[::-1])
                settle = float(values[continuous[0], i, 0]) if len(continuous) >= 50 else None
                case_results.append(dict(name=case["name"], failed=case["failed"],
                                         peak_angle_deg=case["peak_angle_deg"],
                                         outside_fit_angle=case["peak_angle_deg"] > MAX_FIT_ANGLE_DEG,
                                         tail_position_p95_mm=float(np.quantile(np.abs(x[-40:, i]), .95)),
                                         tail_position_pp_mm=float(np.ptp(x[-40:, i])), settle_s=settle))
            results[name] = case_results
        output[label] = results
    return dict(settings={name: dict(qx=qx, q_theta=qa, r=r, s=s, observer_decay=decay)
                          for name, (qx, qa, r, s, decay) in settings.items()},
                duration_s=16, breakaway_v=[1.4, 1.8, 2.0], adc_samples=15,
                settle_rule="Within 10 mm and 0.5 degrees continuously to the end for at least 5 s.",
                low_speed_compensation=False, models=output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", nargs="+", required=True, type=Path, help="training run directories")
    parser.add_argument("--holdout", nargs="+", required=True, type=Path, help="validation run directories")
    parser.add_argument("--stationary-reference", type=Path, help="optional run with a stationary interval")
    parser.add_argument("--reference-steps", type=int, default=4096, help="limit the stationary reference prefix")
    parser.add_argument("--out", type=Path, default=Path(__file__).parent / "Build/ip570-drive/capture-calibration.json")
    parser.add_argument("--screen", action="store_true", help="compare controller candidates on both plant models")
    args = parser.parse_args()
    train_runs = [path.resolve() for path in args.train]
    holdout_runs = [path.resolve() for path in args.holdout]
    if set(train_runs) & set(holdout_runs) or len(set(train_runs)) != len(train_runs):
        parser.error("training runs must be distinct and disjoint from holdouts")
    if args.stationary_reference and args.stationary_reference.resolve() in train_runs:
        parser.error("stationary reference must be separate from training")
    if not 30 <= args.reference_steps <= 4096:
        parser.error("reference steps must be in [30, 4096]")

    factory = json.loads((BOARD / "tests/ip570_voltage_model.json").read_bytes())
    design = build_quiet_trial(factory)
    plant = with_effective_motor(factory, design["effective_velocity_damping_per_s"],
                                 design["effective_drive_accel_per_v"])
    nominal = nominal_coefficients(plant)
    train = [windows(*capture(run), stride=7, minimum_travel=.002) for run in train_runs]
    fitted, fitting = fit(train, nominal)
    report = dict(scope="Near-upright, closed-loop effective fit. Fixed recorded PWM input in validation. "
                        "Coefficients are not component constants or a new controller design model.",
                  training=[str(run) for run in train_runs], fitting=fitting, fit_angle_limit_deg=MAX_FIT_ANGLE_DEG,
                  nominal=dict(zip(COEFFICIENTS, nominal.tolist())),
                  fitted=dict(zip(COEFFICIENTS, fitted.tolist())), validation={})
    validation = [(run, None) for run in holdout_runs]
    if args.stationary_reference:
        validation.append((args.stationary_reference.resolve(), args.reference_steps))
    for run, limit in validation:
        measurement, applied = capture(run, limit)
        entry = dict(steps=len(measurement), held_voltage_80ms=held_voltage(measurement, applied))
        for label, bounds in (("moving", dict(minimum_travel=.002)),
                              ("near_stationary", dict(minimum_travel=-1., maximum_travel=.000218))):
            entry[label] = errors(windows(measurement, applied, stride=5, **bounds), nominal, fitted)
        report["validation"][str(run)] = entry
        print(run.name, json.dumps(entry), flush=True)
    if args.screen:
        report["screen"] = screen(plant, fitted)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(args.out.resolve())


if __name__ == "__main__":
    main()
