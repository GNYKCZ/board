# Last modified: 2026-11-08 12:21:33 UTC+8.
"""比较固定 LQR/观测器配置，包含 ADC 历史窗口和执行器模型误差。"""
import argparse
import csv
import itertools
import json
import re
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import expm
from scipy.signal import savgol_filter

BOARD = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(BOARD / "tests"))
from archive_gateway_records import drive_correction, parse_packet, round_signed
from ip570_fixed_delay import build_fixed_delay


def capture_rhs(state, applied, coefficients):
    """Effective near-upright dynamics in the capture's position/angle coordinates."""
    _, velocity, angle, omega = state.T
    drive, damping, angle_gain, sliding, gravity, angular_damping, coupling = coefficients
    sine = np.sin(angle)
    acceleration = drive * applied - damping * velocity + angle_gain * sine
    acceleration -= sliding * np.tanh(velocity / .01)
    angular_acceleration = gravity * sine - angular_damping * omega - coupling * acceleration
    return np.column_stack((velocity, acceleration, omega, angular_acceleration))


def simulate(designs, plant, *, nonlinear=False, seconds=12, step_us=500, cases=None,
             capture_model=None, adc15=False, supplement=None, correction_input=None,
             motor_calibration=None, negative_breakaway=None, trace_every=5):
    """Run matched sensitivity cases with the nominal or capture-calibrated dynamics.

    ``supplement`` is an optional callable ``supplement(request_v, yq)`` that
    returns a modified voltage command. It models a G-side nonlinear block
    (for example a dead-zone lift); the state recurrence and the drive
    correction keep using the plain LQR request, as the firmware does.

    ``correction_input`` optionally maps acknowledged terminal voltage into
    equivalent model input for offline actuator-consistency studies. It does
    not change physical plant excitation. None preserves the firmware model.
    """
    if step_us not in (250, 500, 1000, 2000):
        raise ValueError("Supported integration steps are 250, 500, 1000 and 2000 us")
    if capture_model is not None and not nonlinear:
        raise ValueError("The capture model requires the nonlinear simulation path")
    if motor_calibration is not None and (capture_model is not None or not nonlinear):
        raise ValueError("Motor calibration is a separate nonlinear nominal model, not an additive fitted-model correction")
    if trace_every < 1:
        raise ValueError("trace_every must be positive")
    h = step_us / 1e6
    if cases is None:
        cases = [
            ("nominal", 0., -4.13, 0., 12., 1., 0., 0., 0.),
            ("position", .10, 0., 0., 12., 1., 0., 0., 0.),
            ("moving", 0., -2., .20, 12., 1., 0., 0., 0.),
            ("noise", 0., 0., 0., 12., 1., 0., 0., 1.),
            ("friction", .10, -1., 0., 12., 1., 1.5, 0., 1.),
            ("weak_drive", 0., -4.13, 0., 10., .75, .5, 0., 1.),
            ("angle_bias", 0., -1., 0., 12., 1., .5, -.3, 1.),
            ("strong_drive", .08, 2., -.10, 14., 1.25, .5, 0., 1.),
        ]
    ncase, total = len(cases), len(designs) * len(cases)
    matrix = np.repeat(np.array([d["matrix_q16"] for d in designs], dtype=np.int64), ncase, axis=0)
    jgain = np.repeat(np.array([d["observer_j_q16"] for d in designs]), ncase, axis=0)
    filter_indices = np.array([i for i, design in enumerate(designs)
                               if "filter_beta" in design], dtype=int)
    filter_rows = (filter_indices[:, None] * ncase + np.arange(ncase)).ravel()
    filter_beta = np.repeat(np.array([designs[i]["filter_beta"] for i in filter_indices]), ncase, axis=0)
    history_indices = [i for i, design in enumerate(designs) if "bdf2_history_weights_q16" in design]
    history_rows = (np.asarray(history_indices, dtype=int)[:, None] * ncase + np.arange(ncase)).ravel()
    history_weights = np.repeat(np.array([designs[i]["bdf2_history_weights_q16"] for i in history_indices]),
                                ncase, axis=0)
    history_alpha = np.repeat(np.array([designs[i].get("bdf2_alpha_q16", 65536) / 65536
                                        for i in history_indices]), ncase)[:, None]
    correction = np.repeat(np.array([d["drive_correction_q30"] for d in designs]), ncase, axis=0)
    # Optional final fields are initial angular velocity, breakaway voltage
    # and a signed single-sample angle disturbance in ADC counts.
    config = np.tile(np.array([tuple(c[1:])+(0.,)*(12-len(c)) for c in cases]), (len(designs), 1))
    position, degrees, velocity, supply, gain, friction, bias, noise, omega, breakaway, spike = config.T
    use_stiction = np.any(breakaway)
    negative_hold = None if negative_breakaway is None else np.tile(np.asarray(negative_breakaway), len(designs))
    state = np.zeros((total, 4), dtype=np.int64)
    x = np.column_stack((position, velocity, np.radians(degrees), np.radians(omega)))
    past = np.repeat(x[None, :, :], 1500 // step_us + 2, axis=0)
    duty = np.zeros(total)
    adc_scale = 100541688 / 1e6 / 65536
    encoder_scale = 7126872 / 1e6 / 65536
    rng = np.random.default_rng(570)
    peak_position, peak_angle = abs(position).copy(), abs(degrees).copy()
    tail_position, tail_angle, tail_request = np.zeros(total), np.zeros(total), np.zeros(total)
    energy, roughness = np.zeros(total), np.zeros(total)
    previous_request = np.zeros(total)
    failed = np.zeros(total, dtype=bool)
    prior_applied = np.zeros(total)
    prior_near = np.zeros(total, dtype=bool)
    near_intervals = np.zeros(total, dtype=int)
    near_roughness = np.zeros(total)
    near_limit = np.zeros(total, dtype=int)
    near_steps = np.zeros(total, dtype=int)
    reversal = np.zeros(total, dtype=int)
    direction = np.zeros(total)
    limit_run = np.zeros(total, dtype=int)
    max_limit_run = np.zeros(total, dtype=int)
    tail_speed = np.zeros(total)
    traces = []
    ac, bc = (np.array(plant["matrices"][name]) for name in ("Ac", "Bc"))
    step_matrix = expm(np.block([[ac, bc], [np.zeros((1, 5))]]) * h)
    p = plant["vendor_parameters"]
    ml, rod = p["m"] * p["l"], p["J"] + p["m"] * p["l"]**2
    mass = p["M"] + p["m"] + p["I"] / p["r"]**2
    force, damping = p["Km"] / (2 * p["R"] * p["r"]), p["Km"] * p["Ke"] / (2 * p["R"] * p["r"]**2)

    if capture_model is None:
        def rhs(value, voltage):
            sine, coupling = np.sin(value[:, 2]), ml * np.cos(value[:, 2])
            cart = force * voltage - damping * value[:, 1] + ml * sine * value[:, 3]**2
            pole = ml * p["g"] * sine
            determinant = mass * rod - coupling**2
            return np.column_stack((value[:, 1], (rod * cart - coupling * pole) / determinant,
                                    value[:, 3], (mass * pole - coupling * cart) / determinant))

        breakaway_accel = bc[1, 0] * breakaway
    else:
        def rhs(value, voltage):
            return capture_rhs(value, voltage, capture_model)

        breakaway_accel = capture_model[0] * breakaway
        free_gravity, free_damping = capture_model[4:6]

    def signed_round(value, shift):
        return np.sign(value) * ((abs(value) + (1 << (shift - 1))) // (1 << shift))

    adc_interval, adc_phase, adc_count = (100, 40, 15) if adc15 else (150, 0, 10)
    boundary_extra_us = 6 if adc15 else 76
    for tick in range(int(seconds / .02)):
        time_us = tick * 20000
        # Conversion finishes 21 us after trigger, with sample hold around 20 us.
        trigger = ((time_us - 21 - adc_phase) // adc_interval) * adc_interval + adc_phase
        sample_times = trigger + 20 - np.arange(adc_count) * adc_interval
        adc_values = []
        for instant in sample_times:
            age = (time_us - instant) / step_us
            lo = int(age)
            alpha = past[-1 - lo, :, 2] * (1 - (age - lo)) + past[-2 - lo, :, 2] * (age - lo)
            raw = np.floor((alpha + np.radians(bias)) / adc_scale + .5)
            # 同一工况在所有参数候选下使用同一组测量扰动。
            disturbance = np.tile(rng.integers(-1, 2, ncase), len(designs))
            adc_values.append(raw + disturbance * noise)
        if adc15:
            adc = np.asarray(adc_values)
            angle_counts = (adc.sum(axis=0) - adc.max(axis=0) - adc.min(axis=0)) / 13
        else:
            angle_counts = np.floor(np.mean(adc_values, axis=0) + .5)
        if tick == 150:
            angle_counts += spike
        y = np.column_stack((np.floor(x[:, 0] / encoder_scale + .5) * encoder_scale,
                             angle_counts * adc_scale))
        yq = np.floor(y * 65536 + .5).astype(np.int64)
        if tick == 0:
            state[:, :2] = np.floor(x[:, [1, 3]] * 65536 + .5).astype(np.int64) - signed_round(
                np.einsum("nij,nj->ni", jgain, yq), 16)
            if filter_rows.size:
                # Seed filter memory so its first derivative matches the
                # assumed initial velocity, as with the observer comparison.
                initial_rate = x[filter_rows][:, [1, 3]]
                state[filter_rows, :2] = yq[filter_rows] - np.rint(
                    initial_rate / filter_beta * 65536).astype(np.int64)
            if history_rows.size:
                for delay in (1, 2):
                    travel_q16 = x[history_rows][:, [1, 3]] * (.02 * 65536)
                    previous_y = np.rint((yq[history_rows] -
                        travel_q16 * (delay + (1 - history_alpha) / history_alpha)) / history_alpha).astype(np.int64)
                    state[history_rows, delay - 1] = signed_round(
                        np.sum(history_weights * previous_y, axis=1), 16)
        raw = np.einsum("nij,nj->ni", matrix, np.column_stack((state, yq)))
        request = raw[:, 4] / 2**32
        if supplement is not None:
            request = np.asarray(supplement(request, yq), dtype=float)
        failed |= (abs(x[:, 2]) > np.radians(20)) | (abs(x[:, 0]) > .5) | (abs(request) > 128)
        request = np.clip(request, -128, 128)
        source = supply + .10 * np.sin(tick * .43)
        filtered_source = supply + .10 * np.sin(tick * .43 - .0055 / .02 * .43)
        supply_mv = np.floor(filtered_source * 1000 + .5)
        next_duty = np.sign(request) * np.minimum(6900, np.floor(np.minimum(abs(request), 11.5) * 7200000 / supply_mv)) / 7200
        applied_q32 = np.trunc(next_duty * supply_mv / 1000 * 2**32).astype(np.int64)
        applied = applied_q32 / 2**32
        near = (abs(y[:,1])<=np.radians(5)) & ~failed
        near_intervals += near & prior_near
        near_roughness += (applied-prior_applied)**2 * (near & prior_near)
        limited = abs(request)>np.minimum(11.5,6900/7200*supply_mv/1000)
        near_steps += near
        near_limit += near & limited
        new_direction = np.sign(applied) * (abs(applied)>=.5) * near
        reversal += (new_direction*direction<0) & prior_near
        direction = np.where(near & (new_direction==0), direction, new_direction)
        limit_run = np.where(limited & ~failed, limit_run+1, 0)
        max_limit_run = np.maximum(max_limit_run,limit_run)
        prior_applied, prior_near = applied, near
        # 固定且各候选一致的末位扰动，用于比较系数与测量窗口的影响。
        trunc_noise = np.tile(rng.integers(-32768, 32768, (ncase, 4)), (len(designs), 1))
        state = (raw[:, :4] + trunc_noise + 32768) // 65536
        # Optional offline actuator model: observer input can be effective
        # drive rather than terminal voltage. Default preserves all callers.
        observer_q32 = applied_q32 if correction_input is None else np.trunc(
            np.asarray(correction_input(applied), dtype=float) * 2**32).astype(np.int64)
        delta = signed_round(observer_q32 - raw[:, 4], 16)
        state += signed_round(correction * delta[:, None], 30)
        state[:, 2] = signed_round(observer_q32, 16)
        energy += request**2 * .02
        roughness += (request - previous_request)**2
        previous_request = request.copy()
        if tick >= int(seconds / .02) - 100:
            tail_position = np.maximum(tail_position, abs(x[:, 0]))
            tail_angle = np.maximum(tail_angle, abs(np.degrees(x[:, 2])))
            tail_request += request**2 / 100
            tail_speed += x[:,1]**2 / 100
        if nonlinear and tick % trace_every == 0:
            traces.append(np.column_stack((np.full(total, tick * .02), x, request)))
        for substep in range(20000 // step_us):
            # Approximate the PWM guard in the first integration interval.
            if substep == 10000 // step_us:
                active_duty = (1 - boundary_extra_us / step_us) * next_duty
            else:
                active_duty = duty if substep < 10000 // step_us else next_duty
            drive = active_duty * source * gain
            sliding = np.tanh(x[:, 1] / .01)
            actual = drive - friction * sliding if capture_model is None else drive
            if motor_calibration is not None:
                mc = motor_calibration
                directional_gain = np.where(drive >= 0, mc['drive_positive_m_s2_per_v'], mc['drive_negative_m_s2_per_v']) / bc[1, 0]
                kinetic = np.where(x[:, 1] >= 0, mc['kinetic_voltage_offset_positive_v'], mc['kinetic_voltage_offset_negative_v'])
                # Extension of the powered-from-rest fit to reversals: a
                # sensitivity assumption, not identified reversal dynamics.
                actual = directional_gain * (drive - kinetic * sliding)
            if nonlinear:
                # Sensitivity model only: hold the cart at low speed below
                # measured breakaway, while allowing the pole to keep moving.
                if use_stiction:
                    demand = rhs(x, drive)[:, 1]
                    if capture_model is not None:
                        demand += capture_model[3] * sliding
                    elif motor_calibration is not None:
                        demand = rhs(x, directional_gain * drive)[:, 1]
                    hold_accel = breakaway_accel
                    if negative_hold is not None:
                        base_drive = bc[1, 0] if capture_model is None else capture_model[0]
                        hold_accel = np.where(demand < 0, base_drive * negative_hold, breakaway_accel)
                    stuck = ((breakaway > 0) & (abs(x[:, 1]) < .003) &
                             (np.abs(demand) < hold_accel))
                    saved = x[stuck].copy()
                a = rhs(x, actual)
                b = rhs(x + h / 2 * a, actual)
                c = rhs(x + h / 2 * b, actual)
                d = rhs(x + h * c, actual)
                x += h / 6 * (a + 2*b + 2*c + d)
                if use_stiction:
                    if capture_model is None:
                        wdot = ml * p["g"] * np.sin(saved[:, 2]) / rod
                    else:
                        wdot = free_gravity * np.sin(saved[:, 2]) - free_damping * saved[:, 3]
                    x[stuck,0]=saved[:,0]
                    x[stuck,1]=0
                    x[stuck,2]=saved[:,2]+saved[:,3]*h+.5*wdot*h*h
                    x[stuck,3]=saved[:,3]+wdot*h
            else:
                x = x @ step_matrix[:4, :4].T + actual[:, None] * step_matrix[:4, 4]
            x = np.clip(x, -10, 10)
            past = np.concatenate((past[1:], x[None]), axis=0)
            peak_position = np.maximum(peak_position, abs(x[:, 0]))
            peak_angle = np.maximum(peak_angle, abs(np.degrees(x[:, 2])))
        duty = next_duty
    results = []
    for i, design in enumerate(designs):
        section = slice(i*ncase, (i+1)*ncase)
        score = float(np.sum(tail_position[section] * 1000 + tail_angle[section] * 10 +
                             np.sqrt(tail_request[section]) * 2) + 1e6 * np.sum(failed[section]))
        results.append({"q": design["lqr_q_diagonal"], "r": design["lqr_r"],
                            "decay": design["observer_decay_per_second"], "score": score,
                            "cases": [{"name": case[0], "failed": bool(failed[i*ncase+k]),
                                        "peak_position_mm": float(peak_position[i*ncase+k]*1000),
                                        "peak_angle_deg": float(peak_angle[i*ncase+k]),
                                        "tail_position_mm": float(tail_position[i*ncase+k]*1000),
                                        "tail_angle_deg": float(tail_angle[i*ncase+k]),
                                        "tail_voltage_rms": float(np.sqrt(tail_request[i*ncase+k])),
                                        "tail_speed_rms_mm_s": float(np.sqrt(tail_speed[i*ncase+k])*1000),
                                        "near_applied_step_rms_v": float(np.sqrt(near_roughness[i*ncase+k]/max(1,near_intervals[i*ncase+k]))),
                                        "near_steps": int(near_steps[i*ncase+k]),
                                        "near_limited_steps": int(near_limit[i*ncase+k]),
                                        "near_reversals": int(reversal[i*ncase+k]),
                                        "longest_limit_run": int(max_limit_run[i*ncase+k]),
                                        "voltage_change_rms": float(np.sqrt(roughness[i*ncase+k] / (seconds / .02)))}
                                   for k, case in enumerate(cases)]})
    return results, traces


def analyze_capture(run, session_path, console_path, plant):
    """用已施加的电压重放观测器，差分参考只用于诊断，不当作瞬时真值。"""
    session = json.loads(session_path.read_bytes())
    _, rows, summary = parse_packet((run / "g.packet").read_bytes(), session, transport_period_us=20000)
    y = np.array([[r["y0_q16"], r["y1_q16"]] for r in rows], dtype=np.int64)
    if len(rows) < 10:
        raise ValueError("Observer replay needs at least ten consecutive capture rows")
    reference = savgol_filter(y / 65536, 7, 2, deriv=1, delta=.02, axis=0)
    comparisons = []
    for decay in ((30, 25), (40, 35), (20, 16), (16, 12)):
        design = build_fixed_delay(plant, lqr_q=(6000, 0, 2000, 0, 0), observer_decay=decay)
        jgain, matrix = design["observer_j_q16"], design["matrix_q16"]
        state = [int(reference[0, i]*65536) - round_signed(
            sum(jgain[i][c]*int(y[0, c]) for c in range(2)), 16) for i in range(2)]
        state += [round_signed(rows[0]["applied_q32"], 16), 0]
        predicted = []
        for measurement, row in zip(y, rows):
            predicted.append([(state[i] + round_signed(
                sum(jgain[i][c]*int(measurement[c]) for c in range(2)), 16))/65536 for i in range(2)])
            raw = [sum(a*int(v) for a, v in zip(line, [*state, *measurement])) for line in matrix]
            state = [(v+32768)//65536 for v in raw[:4]]
            delta = drive_correction(raw[4], row["applied_pwm"], row["supply_mv"],
                                    gain_q30=design["drive_correction_q30"], pending_r=state[2])
            state = [a+d for a, d in zip(state, delta)]
        rmse = np.sqrt(np.mean((np.array(predicted)[8:]-reference[8:])**2, axis=0))
        comparisons.append({"decay": list(decay), "velocity_reference_rmse": rmse.tolist(),
                                "last_estimate": predicted[-1]})
    result = {"gateway_passed": summary["passed"], "manifest": session["manifest_sha256"],
                  "max_g_prepared_ms": summary["all_run_max_sample_to_prepared_ms"],
                  "command_us": [min(r["m_sample_to_command_us"] for r in rows),
                              max(r["m_sample_to_command_us"] for r in rows)],
                  "pwm_us": [min(r["m_sample_to_pwm_us"] for r in rows),
                          max(r["m_sample_to_pwm_us"] for r in rows)],
                  "observer_replay": comparisons,
                  "replay_scope": "24-row tail, initial velocity from smoothed differences; "
                               "eight-row transient excluded; reference is not measured true velocity."}
    if console_path:
        text = console_path.read_text(encoding="utf-8-sig")
        samples = [list(map(int, match.groups())) for match in re.finditer(
            r"done=(\d+) err=\d+ x_mm=(-?\d+) a_mdeg=(-?\d+) u_mV=(-?\d+)", text)]
        result["console_samples"] = len(samples)
        result["console_position_mm"] = [min(r[1] for r in samples), max(r[1] for r in samples)]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path(__file__).parent / "Build/ip570-drive/adc-tuning")
    parser.add_argument("--run", type=Path)
    parser.add_argument("--session", type=Path)
    parser.add_argument("--console", type=Path)
    args = parser.parse_args()
    plant = json.loads((BOARD / "tests/ip570_voltage_model.json").read_bytes())
    settings = list(itertools.product((3000, 6000, 12000, 24000),
                                      (0, 500), (1000, 2000, 4000),
                                      ((50, 40), (40, 35), (30, 25), (20, 16), (16, 12))))
    designs = [build_fixed_delay(plant, lqr_q=(qp, qv, qa, 0, 0), observer_decay=decay)
               for qp, qv, qa, decay in settings]
    results, _ = simulate(designs, plant)
    order = sorted(range(len(results)), key=lambda i: results[i]["score"])
    baseline = settings.index((6000, 0, 2000, (30, 25)))
    selected = build_fixed_delay(plant)
    selected_index = settings.index((*selected["lqr_q_diagonal"][:3],
                                     tuple(selected["observer_decay_per_second"])))
    comparison = [settings.index((6000, 0, 2000, decay)) for decay in ((40, 35), (20, 16), (16, 12))]
    comparison += [settings.index((12000, 0, 2000, decay)) for decay in ((30, 25), (20, 16))]
    finalists = list(dict.fromkeys([baseline, *order[:5], *comparison, selected_index]))
    nonlinear, traces = simulate([designs[i] for i in finalists], plant, nonlinear=True)
    args.out.mkdir(parents=True, exist_ok=True)
    report = {"scope": "Nominal nonlinear plant plus assumed friction, gain, angle bias and noise. "
                       "Sensitivity cases are not identified physical parameters.",
                  "selection": {key: selected[key] for key in ("lqr_q_diagonal", "lqr_r",
                                                              "observer_decay_per_second")},
                  "selection_reason": "Moderate position weight and stronger angle penalty reduce "
                                      "assumed-friction motion while limiting angle excursion.",
                  "baseline_index": baseline, "linear_search": results,
                  "nonlinear_finalists": nonlinear, "finalist_indices": finalists}
    if args.run:
        if not args.session:
            parser.error("--run requires the matching frozen --session")
        report["capture"] = analyze_capture(args.run, args.session, args.console, plant)
    (args.out / "sweep.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    with (args.out / "nonlinear.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("candidate", "case", "time_s", "p", "v", "alpha", "omega", "request_v"))
        for frame in traces:
            for row, values in enumerate(frame):
                writer.writerow((row // 8, row % 8, *values))
    for item in nonlinear:
        print(item["q"], item["decay"], round(item["score"], 2),
              [(c["name"], c["failed"], round(c["tail_position_mm"], 1)) for c in item["cases"]], flush=True)


if __name__ == "__main__":
    main()
