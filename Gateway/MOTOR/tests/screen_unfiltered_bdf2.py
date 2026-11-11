"""Offline three-point velocity feedback, with two weighted history states."""
import argparse
import json

import numpy as np
from scipy.optimize import differential_evolution

from screen_vendor_difference import Q16, VENDOR_K, feedback_gains
from tune_vendor_difference import OUT, evaluate, linear_models, load_models
from export_ip570_state3 import project
from ip570_fixed_delay import build_fixed_delay


def matrices(gains, alpha=1.):
    """Use quantized velocity gains consistently in both history and output."""
    k = np.rint(np.asarray(gains) * Q16).astype(np.int64)
    weight = np.rint(np.asarray(alpha) * Q16).astype(np.int64)
    pole = Q16 - weight
    result = np.zeros((*k.shape[:-1], 5, 6), dtype=np.int64)
    result[..., 0, 4] = k[..., 1]
    result[..., 0, 5] = k[..., 3]
    result[..., 0, 0] = pole
    result[..., 1, 0] = Q16
    result[..., 4, 0] = np.rint((100 - 75 * pole / Q16) * weight).astype(np.int64)
    result[..., 4, 1] = -25 * weight
    result[..., 4, 2] = -k[..., 4]
    result[..., 4, 4] = -k[..., 0] - np.rint(75 * (weight / Q16) * k[..., 1]).astype(np.int64)
    result[..., 4, 5] = -k[..., 2] - np.rint(75 * (weight / Q16) * k[..., 3]).astype(np.int64)
    result[..., 2, :] = result[..., 4, :]
    return result


def radii(gains, open_loop, inputs, alpha=1.):
    m = matrices(np.atleast_2d(gains), alpha) / Q16
    columns = [4, 3, 5, 3, 0, 1, 2]
    request = m[:, 4, columns]
    closed = open_loop[None] + inputs[None, :, :, None] * request[:, None, None, :]
    closed[:, :, 4:6, :] = m[:, None, :2, :][:, :, :, columns]
    return np.max(abs(np.linalg.eigvals(closed)), axis=-1)


def design(name, gain, radius, alpha=1.):
    m = matrices(gain, alpha)
    assert np.max(abs(m)) < 2**31 and np.array_equal(m[2], m[4])
    return dict(name=name, gain=(np.rint(np.asarray(gain) * Q16) / Q16).tolist(),
                matrix_q16=m.tolist(), joint_q16=m[np.ix_([0, 1, 2, 4], [0, 1, 2, 4, 5])].tolist(),
                bdf2_history_weights_q16=m[0, 4:].tolist(), observer_j_q16=[[0, 0], [0, 0]],
                bdf2_alpha_q16=int(round(alpha * Q16)),
                drive_correction_q30=[0, 0, 1 << 30, 0], lqr_q_diagonal=None, lqr_r=None,
                observer_decay_per_second=None, worst_linear_radius=float(radius),
                angle_step_v_per_adc_count=float(abs(m[4, 5]) / Q16 * np.deg2rad(.0879)))


def cases(holdout):
    starts = ((.02, -.22, .004, 11.6), (-.047, .27, -.007, 13.), (0., -.72, 0., 12.4)) if holdout else (
        (.0474, 0., 0., 12.), (-.0474, 0., 0., 12.), (0., .6, 0., 12.))
    holds = ((0., 0.), (1.4, 1.3), (2.321, 2.479)) if holdout else ((0., 0.), (1.2, 1.4), (2.6, 2.479))
    return ([(f'x={x}/a={a}/v={v}/supply={s}/hold={pos}/{neg}', x, a, v, s, 1., 0., 0., 1., 0., pos, 0.)
             for pos, neg in holds for x, a, v, s in starts], [neg for _, neg in holds for _ in starts])


def score(rows):
    return (sum(r['failed'] for r in rows),
            sum(r['peak_angle_deg'] > 3.8 for r in rows),
            max(r['tail_pp_mm'] for r in rows), max(r['tail_angle_deg'] for r in rows),
            max(r['tail_max_mm'] for r in rows))


def main(filtered=False):
    plant, motor, fitted = load_models()
    loops, inputs, _ = linear_models(plant, motor, fitted)
    designs = [] if filtered else [design('vendor-bdf2', VENDOR_K, radii(VENDOR_K, loops, inputs).max())]
    for weight in (() if filtered else (1., 3., 6., 12., 24., 48.)):
        lqr = build_fixed_delay(plant, lqr_q=(22000, 0, 800, 0, 0), lqr_r=3,
                                voltage_change_weight=weight, observer_decay=(48, 60))
        k = feedback_gains(lqr)
        designs.append(design(f'delayed-lqr-S{weight:g}', k, radii(k, loops, inputs).max()))
    # The robust search uses direct feedback gain optimization. It does not
    # imply the resulting gains are optimal for any single Riccati cost.
    scale = np.array([-100., -100., -100., -10., 1.])
    for budget in (.8, 1.2, 1.6, 2.):
        for stiffness in (((.08, .5), (.5, 1.2)) if filtered else ((.35, .85), (.85, 1.8))):
            bounds = [stiffness, (.08, 3.8), (.25, 8.), (.05, 5.), (-.75, .6)]
            if filtered:
                bounds.append((.18, .8))

            def objective(population):
                p = np.atleast_2d(population.T)
                k = p[:, :5] * scale
                alpha = p[:, 5] if filtered else 1.
                noise = abs(k[:, 2] + 75 * alpha * k[:, 3]) * np.deg2rad(.0879)
                return radii(k, loops, inputs, alpha).max(axis=1) + np.maximum(noise - budget, 0.)

            fit = differential_evolution(objective, bounds, seed=570, maxiter=115, popsize=10,
                                         vectorized=True, updating='deferred', polish=False, tol=0)
            k = fit.x[:5] * scale
            alpha = fit.x[5] if filtered else 1.
            designs.append(design(f'robust-{budget:g}-{stiffness[0]:g}', k, radii(k, loops, inputs, alpha).max(), alpha))
    for seed in (() if filtered else (3127, 570)):
        bounds = [(.005, 3.), (-1.5, 6.), (-1., 12.), (-3., 7.), (-.9, .85)]

        def widest(population):
            return radii(np.atleast_2d(population.T) * scale, loops, inputs).max(axis=1)

        fit = differential_evolution(widest, bounds, seed=seed, maxiter=250, popsize=16,
                                     vectorized=True, updating='deferred', polish=False, tol=0)
        k = fit.x * scale
        designs.append(design(f'wide-{seed}', k, radii(k, loops, inputs).max()))
    baseline = project()
    m = np.insert(np.asarray(baseline['matrix_q16']), 3, 0, axis=1)
    baseline.update(name='sealed-observer', matrix_q16=np.insert(m, 3, 0, axis=0).tolist(),
                    drive_correction_q30=[*baseline['drive_correction_q30'], 0])
    stable = [d for d in designs if d['worst_linear_radius'] < 1]
    out = OUT / ('one-pole-bdf2.json' if filtered else 'unfiltered-bdf2.json')
    report = dict(sample_ms=20, apply_ms=10, candidates=designs, stable_count=len(stable))
    out.write_text(json.dumps(report, indent=2), encoding='utf-8')
    print([(d['name'], round(d['worst_linear_radius'], 5)) for d in designs], flush=True)
    # An unstable linear endpoint is not promoted to a hardware candidate.
    # Retain its closed-loop trace as a diagnostic if none pass the gate.
    pool = stable or sorted(designs, key=lambda d: d['worst_linear_radius'])[:4]
    shortlist = [baseline, *pool]
    report['screen'] = evaluate(shortlist, plant, motor, fitted, seconds=26., step_us=1000, case_set=cases(False))
    finalists = sorted(pool, key=lambda d: score(report['screen'][d['name']]))[:3]
    report['finalists'] = [d['name'] for d in finalists]
    for label, holdout in (('validation', False), ('holdout', True)):
        report[label] = evaluate([baseline, *finalists], plant, motor, fitted, seconds=81.92, case_set=cases(holdout))
        out.write_text(json.dumps(report, indent=2), encoding='utf-8')
        print(label, [(n, score(r)) for n, r in report[label].items()], flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--one-pole', action='store_true')
    main(filtered=parser.parse_args().one_pole)
