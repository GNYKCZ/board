"""Offline fixed-structure tuning of the three-state filtered-difference loop."""
import argparse
import json

import numpy as np
from scipy.linalg import expm
from scipy.optimize import differential_evolution

from analyze_adc_tuning import BOARD, simulate
from ip570_fixed_delay import with_effective_motor
from screen_vendor_difference import PERIOD, Q16, VENDOR_K, difference_design


OUT = BOARD / 'Gateway/MOTOR/tests/Build/ip570-drive/tuned-difference'


def load_models():
    pulse = BOARD.parent / 'board/Gateway/MOTOR/runs/motor-pulse-calibration/motor-calibration-analysis.json'
    upright = OUT.parent / 'capture-calibration.json'
    motor = json.loads(pulse.read_bytes())['powered_fit']['short_fit_parameters']
    fitted = json.loads(upright.read_bytes())['fitted']
    coeff = np.array([fitted[key] for key in ('drive_accel_per_v', 'velocity_decay_per_s',
                     'angle_to_cart_accel', 'sliding_accel', 'gravity_rate_per_s2',
                     'angular_decay_per_s', 'cart_accel_to_angular')])
    factory = json.loads((BOARD / 'tests/ip570_voltage_model.json').read_bytes())
    gains = [motor['drive_positive_m_s2_per_v'], motor['drive_negative_m_s2_per_v']]
    plant = with_effective_motor(factory, motor['damping_s_inv'], np.mean(gains))
    return plant, motor, coeff


def linear_models(plant, motor, fitted):
    nominal_a, nominal_b = (np.asarray(plant['matrices'][key]) for key in ('Ac', 'Bc'))
    drive, damping, angle, sliding, gravity, angular_damping, coupling = fitted
    models = []
    for direction in ('positive', 'negative'):
        gain = motor[f'drive_{direction}_m_s2_per_v']
        models.append((f'pulse-{direction}', nominal_a, nominal_b * (gain / nominal_b[1, 0])))
    # The smooth friction slope varies substantially with speed. Its full
    # near-zero slope is a sensitivity endpoint, separate from static hold.
    for fraction in (0., .25, 1.):
        dv = damping + fraction * sliding / .01
        a = np.array([[0., 1., 0., 0.], [0., -dv, angle, 0.], [0., 0., 0., 1.],
                      [0., coupling * dv, gravity - coupling * angle, -angular_damping]])
        models.append((f'upright-slope-{fraction}', a, np.array([[0.], [drive], [0.], [-coupling * drive]])))
    open_loops, inputs, labels = [], [], []
    for label, a, b in models:
        augmented = np.block([[a, b], [np.zeros((1, 5))]])
        period = expm(augmented * PERIOD)
        for delay in (.010, .0101):
            new = expm(augmented * (PERIOD - delay))[:4, 4]
            transition = np.zeros((7, 7))
            transition[:4, :4] = period[:4, :4]
            transition[:4, 6] = period[:4, 4] - new
            open_loops.append(transition)
            inputs.append(np.r_[new, 0., 0., 1.])
            labels.append(f'{label}/{delay*1000:g}ms')
    return np.array(open_loops), np.array(inputs), labels


def controller(parameters):
    """Scale the search variables and convert DC stiffness to signed kx."""
    alpha_x, alpha_theta, stiffness, kv, kt, kw, kr = parameters
    gain = [-stiffness * 100 * (1 + kr), -100 * kv, -100 * kt, -20 * kw, kr]
    return gain, [alpha_x, alpha_theta]


def radii(parameters, open_loops, inputs):
    # Order of states is x,v,theta,omega,p_x,p_theta,r. Quantize exactly
    # as difference_design does before computing the closed-loop poles.
    values = np.atleast_2d(parameters)
    ax, at, stiffness, kv, kt, kw, kr = values.T
    ax, at = 1 - np.rint((1 - np.array([ax, at])) * Q16) / Q16
    cx = np.rint(-100 * kv * ax / PERIOD * Q16) / Q16
    ct = np.rint(-20 * kw * at / PERIOD * Q16) / Q16
    dx = np.rint(100 * stiffness * (1 + kr) * Q16) / Q16 - cx
    dt = np.rint(100 * kt * Q16) / Q16 - ct
    output = np.array([dx, np.zeros_like(dx), dt, np.zeros_like(dx), cx, ct, -np.rint(kr * Q16) / Q16]).T
    loops = open_loops[None] + inputs[None, :, :, None] * output[:, None, None, :]
    loops[:, :, 4, 0] = ax[:, None]
    loops[:, :, 4, 4] = 1 - ax[:, None]
    loops[:, :, 5, 2] = at[:, None]
    loops[:, :, 5, 5] = 1 - at[:, None]
    return np.max(np.abs(np.linalg.eigvals(loops)), axis=-1)


def search(plant, motor, fitted, *, headroom=False):
    matrices, inputs, labels = linear_models(plant, motor, fitted)
    vendor = [.4, .4, -VENDOR_K[0] / 100, -VENDOR_K[1] / 100,
              -VENDOR_K[2] / 100, -VENDOR_K[3] / 20, 0.]
    candidates = []
    # Compare low effort seeds with candidates sized for 2.6 and 3.1 V
    # equivalent hold envelopes at a 5 mm error.
    stiffness_bands = (5.2, 6.2) if headroom else (.55, 1.5, 3.0, 5.2, 6.2)
    for lower in stiffness_bands:
        bounds = [(.10, .85), (.10, .85), (lower, max(lower * 1.15, .9)),
                  (.08, 7.), (.25, 18.), (.15, 9.), (-.75, .65)]
        if headroom:
            # At 61.55 mm and r=0, reserve 0.5 V below the nominal PWM
            # voltage ceiling. The exact limit below follows the chosen stiffness.
            bounds[-1] = (-.75, 11. / (.06155 * 100 * lower) - 1)
            bounds[1] = (.10, .95)
        seed = np.clip(vendor, *np.asarray(bounds).T)
        for trial, gain_weight in enumerate((0., .0004, .0015)):
            def score(population):
                rows = np.atleast_2d(population.T)
                rho = radii(rows, matrices, inputs).max(axis=1)
                # Penalize high-frequency differentiation effort so retained
                # designs explore different noise/stability compromises.
                effort = rows[:, 4] + rows[:, 5] * rows[:, 1] / PERIOD / 5
                voltage = 100 * rows[:, 2] * (1 + rows[:, 6]) * .06155
                excess = np.maximum(voltage - 11., 0.) if headroom else 0.
                return rho + gain_weight * effort + excess

            fit = differential_evolution(score, bounds, x0=seed, seed=570 + trial,
                                         maxiter=145, popsize=12, polish=False,
                                         vectorized=True, updating='deferred', tol=0)
            gain, alpha = controller(fit.x)
            if headroom and -gain[0] * .06155 > 11. + 1e-9:
                continue
            poles = radii(fit.x, matrices, inputs)[0]
            design = difference_design(f'dc{lower:g}-trial{trial}', gain, alpha)
            design.update(stiffness_v_per_m=float(-gain[0] / (1 + gain[4])),
                          model_radii=dict(zip(labels, poles.tolist())))
            candidates.append(design)
            print(design['name'], 'rho', round(max(poles), 5), 'alpha', alpha, flush=True)
    return candidates


def scenarios(holdout):
    if holdout:
        starts = [(0.023, -.18, .008, 11.), (-.043, .22, -.012, 13.),
                  (-.0062, 0., 0., 12.3), (0., -.85, 0., 11.4)]
        envelopes = [(0., 0.), (2.321, 2.265), (2.8, 2.55)]
    else:
        starts = [(x, a, 0., 12.) for x, a in ((.06155, 0.), (-.06155, 0.), (.0075, 0.), (0., .6))]
        envelopes = [(0., 0.), (2.6, 2.479), (3.1, 3.1)]
    cases, negative_hold = [], []
    for pos, neg in envelopes:
        for x, angle, v, supply in starts:
            cases.append((f'hold={pos}/{neg},x={x},angle={angle},v={v},supply={supply}',
                          x, angle, v, supply, 1., 0., 0., 1., 0., pos, 0.))
            negative_hold.append(neg)
    return cases, negative_hold


def evaluate(designs, plant, motor, fitted, *, seconds, holdout=False, step_us=500,
             case_set=None, tail_seconds=10, supplement=None, correction_input=None):
    cases, negative_hold = scenarios(holdout) if case_set is None else case_set
    results = {d['name']: [] for d in designs}
    for model, coeff in (('pulse-calibrated', None), ('upright-fitted', fitted)):
        stats, trace = simulate(designs, plant, nonlinear=True, seconds=seconds, step_us=step_us, cases=cases,
                                capture_model=coeff, adc15=True, motor_calibration=motor if coeff is None else None,
                                negative_breakaway=negative_hold, trace_every=1, supplement=supplement,
                                correction_input=correction_input)
        samples = np.asarray(trace).reshape(-1, len(designs), len(cases), 6)
        for i, design in enumerate(designs):
            for j, case in enumerate(cases):
                tail = samples[-round(tail_seconds / PERIOD):, i, j]
                position = tail[:, 1] * 1000
                theta = np.degrees(tail[:, 3])
                record = stats[i]['cases'][j]
                max_mm, max_deg = float(abs(position).max()), float(abs(theta).max())
                results[design['name']].append(dict(model=model, case=case[0], tail_max_mm=max_mm,
                    tail_p95_mm=float(np.quantile(abs(position), .95)), tail_pp_mm=float(np.ptp(position)),
                    tail_angle_deg=max_deg, peak_angle_deg=record['peak_angle_deg'], peak_mm=record['peak_position_mm'],
                    failed=record['failed'], passed=not record['failed'] and max_mm <= 5 and max_deg <= .5))
        print(model, seconds, 'seconds complete', flush=True)
    return results


def rank(records):
    return (sum(r['failed'] for r in records), max(r['tail_max_mm'] for r in records),
            max(r['tail_angle_deg'] for r in records))


def refine(candidates, short_screen, plant, motor, fitted):
    """Keep a search branch for each practical DC stiffness range."""
    matrices, inputs, labels = linear_models(plant, motor, fitted)
    bounds = [(40., 120.), (120., 300.), (300., 500.), (500., 750.)]
    branches = []
    for lower, upper in bounds:
        members = [d for d in candidates if lower <= d['stiffness_v_per_m'] < upper]
        if members:
            branches.append((lower, upper, min(members, key=lambda d: rank(short_screen[d['name']]))))
    rng = np.random.default_rng(3127)
    history = []
    for iteration, spread in enumerate((.24, .15, .09)):
        designs = []
        groups = []
        for group, (lower, upper, leader) in enumerate(branches):
            kx, kv, kt, kw, kr = leader['gain']
            seed = [*leader['alpha'], -kx / (100 * (1 + kr)), -kv / 100, -kt / 100, -kw / 20, kr]
            samples = seed + rng.normal(size=(350, 7)) * spread * np.maximum(abs(np.asarray(seed)), .2)
            samples = np.clip(samples, [.1, .1, lower / 100, .08, .25, .15, -.75],
                              [.85, .85, upper / 100, 7., 18., 9., .65])
            poles = radii(samples, matrices, inputs)
            feasible = np.flatnonzero(poles.max(axis=1) < 1)[:6]
            batch = [leader]
            for index in feasible:
                gain, alpha = controller(samples[index])
                design = difference_design(f'refine-{iteration}-{group}-{index}', gain, alpha)
                design.update(stiffness_v_per_m=float(-gain[0] / (1 + gain[4])),
                              model_radii=dict(zip(labels, poles[index].tolist())))
                batch.append(design)
            groups.append(batch)
            designs.extend(batch)
        results = evaluate(designs, plant, motor, fitted, seconds=20.)
        branches = [(lower, upper, min(batch, key=lambda d: rank(results[d['name']])))
                    for (lower, upper, _), batch in zip(branches, groups)]
        history.append(dict(candidates=designs, scores=results, winners=[d['name'] for _, _, d in branches]))
        print('Refinement', iteration, [(d['name'], rank(results[d['name']])) for _, _, d in branches], flush=True)
        (OUT / 'refinement.json').write_text(json.dumps(history, indent=2), encoding='utf-8')
    return [d for _, _, d in branches]


def compact_cases(*, blind=False):
    # Combine the distinct failure modes for search. The additional cases
    # below are read only after the final candidates have been selected.
    if blind:
        setups = [(0., 0., .032, -.72, -.011, 11.6), (0., 0., -.02, .43, .01, 12.7),
                  (2.43, 2.6, .0068, 0., 0., 12.4), (2.71, 2.4, -.0082, 0., 0., 11.8),
                  (2.71, 2.6, .047, .28, 0., 11.2), (3., 2.8, -.054, -.2, .007, 13.2)]
    else:
        setups = [(0., 0., 0., -.85, 0., 11.4), (0., 0., .06155, 0., 0., 12.),
                  (2.6, 2.479, .06155, 0., 0., 12.), (2.6, 2.479, -.06155, 0., 0., 12.),
                  (2.6, 2.479, .0075, 0., 0., 12.), (2.8, 2.55, -.0062, 0., 0., 12.3),
                  (3.1, 3.1, 0., .6, 0., 12.)]
    cases, negative = [], []
    for pos, neg, x, angle, v, supply in setups:
        label = f'hold={pos}/{neg},x={x},angle={angle},v={v},supply={supply}'
        cases.append((label, x, angle, v, supply, 1., 0., 0., 1., 0., pos, 0.))
        negative.append(neg)
    return cases, negative


def parameters_of(design):
    kx, kv, kt, kw, kr = design['gain']
    return np.array([*design['alpha'], -kx / (100 * (1 + kr)), -kv / 100, -kt / 100, -kw / 20, kr])


def trajectory_rank(records):
    """Worst normalized tail violation, with a separate whole-run guard."""
    return (sum(r['failed'] for r in records),
            max(max(r['tail_max_mm'] / 5., r['tail_angle_deg'] / .5) for r in records),
            max(r['peak_angle_deg'] for r in records))


def optimize_trajectories(plant, motor, fitted):
    models, inputs, labels = linear_models(plant, motor, fitted)
    report_paths = ('linear.json', 'headroom-linear.json')
    seeds = [d for name in report_paths for d in json.loads((OUT / name).read_bytes())
             if max(d['model_radii'].values()) < 1]
    refined = json.loads((OUT / 'refined-results.json').read_bytes())
    seeds.extend(refined['finalists'])
    rng = np.random.default_rng(715570)
    bands = ((.35, 1.2), (1.2, 2.6), (2.6, 5.2), (5.2, 7.5))
    parents = [[d for d in seeds if low <= d['stiffness_v_per_m'] / 100 < high] for low, high in bands]
    history = []
    for iteration, spread in enumerate((.32, .24, .17, .11, .07)):
        batches = []
        for branch, ((low, high), base) in enumerate(zip(bands, parents)):
            if not base:
                batches.append([])
                continue
            center = np.array([parameters_of(d) for d in base])
            center = center[rng.integers(len(center), size=1800)]
            samples = center + rng.normal(size=center.shape) * spread * np.maximum(abs(center), .16)
            samples = np.clip(samples, [.09, .10, low, .08, .25, .15, -.75],
                              [.88, .96, high, 7., 18., 9., .65])
            pole_sets = radii(samples, models, inputs)
            feasible = np.flatnonzero(pole_sets.max(axis=1) < 1)[:14]
            batch = list(base)
            for index in feasible:
                gain, alpha = controller(samples[index])
                design = difference_design(f'trajectory-{iteration}-{branch}-{index}', gain, alpha)
                design.update(stiffness_v_per_m=float(-gain[0] / (1 + gain[4])),
                              model_radii=dict(zip(labels, pole_sets[index].tolist())))
                batch.append(design)
            batches.append(batch)
        designs = [d for batch in batches for d in batch]
        scores = evaluate(designs, plant, motor, fitted, seconds=16., step_us=2000,
                          case_set=compact_cases(), tail_seconds=6.)
        parents = [sorted(batch, key=lambda d: trajectory_rank(scores[d['name']]))[:3] for batch in batches]
        leaders = [batch[0]['name'] for batch in parents if batch]
        history.append(dict(designs=designs, scores=scores, leaders=leaders))
        (OUT / 'trajectory-search.json').write_text(json.dumps(history, indent=2), encoding='utf-8')
        print('Trajectory search', iteration, [(name, trajectory_rank(scores[name])) for name in leaders], flush=True)

    # Re-rank after the 500 us evaluation before opening held-back cases.
    names = {d['name']: d for batch in parents for d in batch}
    prior = next(d for d in seeds if d['name'] == 'dc0.55-trial2')
    names[prior['name']] = prior
    precise = evaluate(list(names.values()), plant, motor, fitted, seconds=40., case_set=compact_cases())
    finalists = sorted(names.values(), key=lambda d: trajectory_rank(precise[d['name']]))[:4]
    if all(d['name'] != prior['name'] for d in finalists):
        finalists.append(prior)
    return finalists, precise


def quiet_equilibrium(design):
    """Analytical parked-position check at zero angle and no sensor noise."""
    row = np.array(design['matrix_q16'][4]) / Q16
    stiffness = (row[0] + row[4]) / (1. - row[2])
    return dict(stiffness_v_per_m=float(stiffness), voltage_at_5mm=float(.005 * stiffness),
                positive_park_bound_mm_at_2p6v=float(2600. / stiffness),
                negative_park_bound_mm_at_2p479v=float(2479. / stiffness))


def verify_quiet_starts(designs, plant, motor, fitted):
    # ADC held exactly at the mechanical upright reading. Preserve encoder
    # quantization, PWM rounding and the simulator's state truncation.
    cases = [(f'quiet/x={x}', x, 0., 0., 12., 1., 0., 0., 0., 0., 2.6, 0.)
             for x in (.006, -.006, .0075, -.0075)]
    return evaluate(designs, plant, motor, fitted, seconds=20.,
                    case_set=(cases, [2.479] * len(cases)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--resume-linear', action='store_true', help='reuse the retained linear candidates')
    parser.add_argument('--refine', action='store_true', help='refine retained candidates against nonlinear trajectories')
    parser.add_argument('--headroom', action='store_true', help='search high-stiffness designs with initial voltage headroom')
    parser.add_argument('--trajectory', action='store_true', help='directly tune against both nonlinear models')
    args = parser.parse_args()
    if args.headroom and args.refine:
        parser.error('--headroom and --refine select separate searches')
    OUT.mkdir(parents=True, exist_ok=True)
    plant, motor, fitted = load_models()
    if args.trajectory:
        finalists, precise = optimize_trajectories(plant, motor, fitted)
        report = dict(sample_ms=20, apply_ms=10, target_mm=5, finalists=finalists, precise=precise,
                      quiet_equilibria={d['name']: quiet_equilibrium(d) for d in finalists})
        report_file = OUT / 'trajectory-results.json'
        report['quiet_starts'] = verify_quiet_starts(finalists, plant, motor, fitted)
        for label, options in (('validation', {}), ('holdout', {'holdout': True}),
                               ('blind', {'case_set': compact_cases(blind=True)})):
            report[label] = evaluate(finalists, plant, motor, fitted, seconds=81.92, **options)
            report_file.write_text(json.dumps(report, indent=2), encoding='utf-8')
            print(label, [(d['name'], rank(report[label][d['name']])) for d in finalists], flush=True)
        return
    linear_file = OUT / ('headroom-linear.json' if args.headroom else 'linear.json')
    candidates = (json.loads(linear_file.read_bytes()) if args.resume_linear or args.refine
                  else search(plant, motor, fitted, headroom=args.headroom))
    if not (args.resume_linear or args.refine):
        linear_file.write_text(json.dumps(candidates, indent=2), encoding='utf-8')
    stable = [d for d in candidates if max(d['model_radii'].values()) < 1]
    if not stable:
        print('No candidate stable on the linear design models.')
        return
    report_file = OUT / ('headroom-results.json' if args.headroom else 'results.json')
    if args.refine:
        screening = json.loads(report_file.read_bytes())['short_screen']
        finalists = refine(stable, screening, plant, motor, fitted)
        report_file = OUT / 'refined-results.json'
    else:
        screening = evaluate(stable, plant, motor, fitted, seconds=30.)
        finalists = sorted(stable, key=lambda d: rank(screening[d['name']]))[:5]
    report = dict(sample_ms=20, apply_ms=10, target_mm=5, short_seconds=30, final_seconds=81.92,
                  stable_count=len(stable), short_screen=screening, finalists=finalists)
    report_file.write_text(json.dumps(report, indent=2), encoding='utf-8')
    report['validation'] = evaluate(finalists, plant, motor, fitted, seconds=81.92)
    report_file.write_text(json.dumps(report, indent=2), encoding='utf-8')
    report['holdout'] = evaluate(finalists, plant, motor, fitted, seconds=81.92, holdout=True)
    report_file.write_text(json.dumps(report, indent=2), encoding='utf-8')
    for design in sorted(finalists, key=lambda d: rank(report['validation'][d['name']])):
        name = design['name']
        print(name, 'validation', rank(report['validation'][name]), 'holdout', rank(report['holdout'][name]), flush=True)
    print(report_file)


if __name__ == '__main__':
    main()
