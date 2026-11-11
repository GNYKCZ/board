"""Jointly screen filtered feedback and stateless low-voltage assistance."""
import argparse
import json

import numpy as np
from scipy.optimize import differential_evolution

from screen_vendor_difference import PERIOD, VENDOR_K, difference_design
from tune_vendor_difference import (OUT, compact_cases, controller, evaluate, linear_models,
                                    load_models, parameters_of, radii, scenarios, trajectory_rank)


def trim_map(designs, case_count):
    targets = np.repeat([d['trim']['target_v'] for d in designs], case_count)
    knee = np.repeat([d['trim']['knee_v'] for d in designs], case_count)
    full_at = np.repeat([d['trim']['full_at_mm'] for d in designs], case_count)

    def apply(request, measurement_q16):
        position = abs(measurement_q16[:, 0]) / 65.536
        degrees = np.degrees(abs(measurement_q16[:, 1]) / 65536)
        # Smoothly blend the requested voltage up to the target, keeping
        # its sign. Near a reversal the correction approaches zero.
        position_gate = np.clip((position - 4.5) / (full_at - 4.5), 0., 1.)
        angle_gate = np.clip((.9 - degrees) / .6, 0., 1.)
        magnitude = abs(request)
        target = targets * np.interp(position, [4.5, 12., 15., 20.], [1.35, 1.45, 1.5, 1.6]) / 1.6
        lift = np.maximum(target - magnitude, 0.) * np.minimum(magnitude / knee, 1.)
        return request + np.sign(request) * lift * position_gate * angle_gate

    return apply


def case_set(stage):
    if stage == 'search':
        base, negative = compact_cases()
        # Distinguish a low-hold condition from the measured upright envelope.
        base = [base[i] for i in (0, 2, 3, 4, 6)]
        negative = [negative[i] for i in (0, 2, 3, 4, 6)]
    elif stage == 'validate':
        base, negative = scenarios(False)
    else:
        base, negative = compact_cases(blind=True)
    starts = [(7.5, 0., 1., 1.4), (-7.5, 0., 1., 1.4)]
    if stage == 'quiet':
        base, negative = [], []
        starts = [(x, 0., 0., hold) for x in (6., -6., 12., -12.) for hold in (1.4, 2.6)]
    for x, angle, noise, hold in starts:
        base.append((f'small/x={x}mm/hold={hold}V/noise={noise}', x / 1000., angle, 0.,
                     12., 1., 0., 0., noise, 0., hold, 0.))
        negative.append(hold)
    return base, negative


def run(designs, model, stage, seconds, step):
    cases = case_set(stage)
    return evaluate(designs, *model, seconds=seconds, step_us=step, case_set=cases,
                    supplement=trim_map(designs, len(cases[0])))


def pair(design, target, knee=.20, full_at=5.6):
    return dict(design, name=f'{design["name"]}/cap={target:.3f}/knee={knee:.3f}/full={full_at:.3f}',
                trim=dict(target_v=target, knee_v=knee, full_at_mm=full_at))


def angle_step_v(design):
    # Equivalent output change for one step of one averaged ADC count,
    # using the exact coefficient that multiplies the current angle.
    return abs(design['matrix_q16'][4][5]) / 65536 * np.deg2rad(.0879)


def score(design, records):
    failed, error, peak_angle = trajectory_rank(records)
    return failed, error + .12 * angle_step_v(design), peak_angle


def noise_limited_designs(matrices, inputs):
    designs = []
    for budget in (1., 1.5, 2.):
        for stiffness in ((.65, 1.2), (1.2, 2.), (2., 3.2)):
            bounds = [(.22, .65), (.25, .78), stiffness, (.08, 4.5), (.25, 14.), (.15, 5.), (-.75, .65)]
            low, high = np.asarray(bounds).T
            start = np.clip([.4, .4, .643, .517, 1.095, .978, 0.], low + 1e-8, high - 1e-8)

            def objective(population):
                rows = np.atleast_2d(population.T)
                angle_jump = (100 * rows[:, 4] + 20 * rows[:, 5] * rows[:, 1] / PERIOD) * np.deg2rad(.0879)
                return radii(rows, matrices, inputs).max(axis=1) + np.maximum(angle_jump - budget, 0.)

            fit = differential_evolution(objective, bounds, x0=start, seed=3127, maxiter=115,
                                         popsize=10, polish=False, vectorized=True, updating='deferred', tol=0)
            gain, alpha = controller(fit.x)
            design = difference_design(f'noise-{budget:g}-dc-{stiffness[0]:g}', gain, alpha)
            rho = float(radii(fit.x, matrices, inputs).max())
            if rho < 1 and angle_step_v(design) <= budget + 1e-5:
                designs.append(design)
            print(design['name'], 'rho', round(rho, 5), 'angle V/count', round(angle_step_v(design), 3), flush=True)
    return designs


def noise_study(models, matrices, inputs, base):
    designs = [pair(d, target) for d in noise_limited_designs(matrices, inputs) for target in (0., 1.2, 1.4, 1.6)]
    designs.extend(pair(base, target) for target in (0., 1.3, 1.6))
    screen = run(designs, models, 'search', 20., 1000)
    limited = [d for d in designs if not d['name'].startswith(base['name'])]
    shortlist = sorted(limited, key=lambda d: score(d, screen[d['name']]))[:3]
    finalists = shortlist + [pair(base, cap) for cap in (0., 1.3, 1.6)]
    finalists += [pair(dict(d, name=d['name'].split('/')[0]), 0.) for d in shortlist]
    finalists = list({d['name']: d for d in finalists}.values())
    report = dict(finalists=finalists, short_count=len(designs), short_screen=screen,
                  angle_step_v={d['name']: angle_step_v(d) for d in finalists})
    for stage in ('validate', 'blind'):
        report[stage] = run(finalists, models, stage, 81.92, 500)
        (OUT / 'trim-noise-limited.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        for d in finalists:
            rows = report[stage][d['name']]
            print(stage, d['name'], trajectory_rank(rows), sum(r['passed'] for r in rows), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--noise-limited', action='store_true', help='require bounded one-count angle voltage gain')
    args = parser.parse_args()
    models = load_models()
    matrices, inputs, _ = linear_models(*models)
    old = json.loads((OUT / 'trajectory-results.json').read_bytes())
    previous = old['finalists']
    base = next(d for d in previous if d['name'] == 'trajectory-2-1-300')
    if args.noise_limited:
        noise_study(models, matrices, inputs, base)
        return
    vendor = difference_design('vendor', VENDOR_K, (.4, .4))
    rng = np.random.default_rng(3127)
    seed_rows = np.array([parameters_of(d) for d in previous])
    seeds = seed_rows[rng.integers(len(seed_rows), size=6500)]
    samples = seeds + rng.normal(size=seeds.shape) * .25 * np.maximum(abs(seeds), .20)
    samples = np.clip(samples, [.18, .25, .45, .08, .25, .15, -.75], [.65, .78, 4., 7., 18., 9., .65])
    poles = radii(samples, matrices, inputs).max(axis=1)
    # Keep separate filter bands so the search covers original-style filters
    # and designs with a faster angle path. The previous winner is a control.
    picked = []
    for low, high in ((.25, .50), (.50, .65), (.65, .781)):
        hits = np.flatnonzero((poles < 1) & (samples[:, 1] >= low) & (samples[:, 1] < high))
        picked.extend(hits[:14])
    designs = [pair(base, 0.), pair(vendor, 0.)]
    for seed in (*previous, vendor):
        designs.extend(pair(seed, value) for value in (0., 1.3, 1.6, 2.85, 3.25))
    designs = list({d['name']: d for d in designs}.values())
    for index in picked:
        gain, alpha = controller(samples[index])
        d = difference_design(f'retune-{index}', gain, alpha)
        designs.extend(pair(d, cap, knee) for cap, knee in ((0., .2), (1.35, .15), (1.6, .35), (2.95, .20)))

    coarse = run(designs, models, 'search', 18., 2000)
    leaders = sorted(designs, key=lambda d: score(d, coarse[d['name']]))
    retained = leaders[:6]
    for lo, hi in ((0., .001), (1., 1.61), (2.6, 3.3)):
        retained += [d for d in leaders if lo <= d['trim']['target_v'] <= hi][:2]
    # Compare each selected controller with and without the same assistance.
    # Retain the previous feedback as a benchmark on the exact same scenarios.
    retained += [pair(dict(d, name=d['name'].split('/')[0]), 0.) for d in retained]
    retained += [pair(base, cap) for cap in (0., 1.3, 1.6, 2.85)]
    retained = list({d['name']: d for d in retained}.values())
    precise = run(retained, models, 'search', 32., 500)
    fine = sorted(retained, key=lambda d: score(d, precise[d['name']]))
    finalists = fine[:3]
    finalists += [d for d in fine if 1 <= d['trim']['target_v'] <= 1.61][:2]
    finalists += [d for d in fine if d['trim']['target_v'] >= 2.6][:1]
    finalists += [pair(base, cap) for cap in (0., 1.3, 1.6, 2.85)]
    finalists += [pair(dict(d, name=d['name'].split('/')[0]), 0.) for d in finalists]
    finalists = list({d['name']: d for d in finalists}.values())
    out = OUT / 'trim-joint-results.json'
    report = dict(scope='Offline nonlinear sensitivity. The cap scales a position-dependent voltage floor. '
                        'Actual applied input remains the third shared state. No integral, motion detector or pulse state.',
                  coarse_count=len(designs), precise_count=len(retained), finalists=finalists,
                  coarse_scores={d['name']: score(d, coarse[d['name']]) for d in designs}, precise=precise,
                  angle_step_v={d['name']: angle_step_v(d) for d in finalists})
    for stage, seconds in (('quiet', 20.), ('validate', 81.92), ('blind', 81.92)):
        report[stage] = run(finalists, models, stage, seconds, 500)
        out.write_text(json.dumps(report, indent=2), encoding='utf-8')
        for d in finalists:
            rows = report[stage][d['name']]
            print(stage, d['name'], trajectory_rank(rows), sum(r['passed'] for r in rows), flush=True)


if __name__ == '__main__':
    main()
