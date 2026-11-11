"""Compare vendor-derived filtered differences with the sealed observer."""
import argparse
import json

import numpy as np
from scipy.linalg import expm

from analyze_adc_tuning import BOARD, simulate
from export_ip570_state3 import project
from ip570_fixed_delay import build_fixed_delay, with_effective_motor


VENDOR_K = (-64.3246, -51.7069, -109.4812, -19.5620, 0.)
Q16 = 65536
PERIOD = .02


def difference_design(name, gain, alpha, q=None):
    """Build a 4x5 joint matrix in the simulator's padded 5x6 layout."""
    memory = np.rint((1 - np.asarray(alpha)) * Q16).astype(np.int64)
    beta = (Q16 - memory) / (Q16 * PERIOD)
    kx, kv, kt, kw, kr = gain
    row = np.rint(np.array([kv * beta[0], kw * beta[1], -kr, 0., 0., 0.]) * Q16).astype(np.int64)
    # Preserve the exact DC position/angle coefficients after quantization.
    row[4] = round(-kx * Q16) - row[0]
    row[5] = round(-kt * Q16) - row[1]
    matrix = np.zeros((5, 6), dtype=np.int64)
    matrix[0, [0, 4]] = [memory[0], Q16 - memory[0]]
    matrix[1, [1, 5]] = [memory[1], Q16 - memory[1]]
    matrix[2] = matrix[4] = row
    if np.max(np.abs(matrix)) > (1 << 31) - 1:
        raise ValueError(f'{name}: coefficient exceeds signed Q16 range')
    return dict(name=name, gain=list(gain), alpha=list(alpha), filter_beta=beta.tolist(),
                matrix_q16=matrix.tolist(), observer_j_q16=[[0, 0], [0, 0]],
                drive_correction_q30=[0, 0, 1 << 30, 0], lqr_q_diagonal=q,
                lqr_r=3 if q else None, observer_decay_per_second=None)


def feedback_gains(design):
    row = np.asarray(design['matrix_q16'])[4] / Q16
    velocity_gain = -row[:2]
    measured_gain = -row[4:] - velocity_gain @ (np.asarray(design['observer_j_q16']) / Q16)
    return [measured_gain[0], velocity_gain[0], measured_gain[1], velocity_gain[1], -row[2]]


def nominal_radius(design, plant):
    ac, bc, ap, bp, cp = (np.asarray(plant['matrices'][key]) for key in ('Ac', 'Bc', 'Ap', 'Bp', 'Cp'))
    new = expm(np.block([[ac, bc], [np.zeros((1, 5))]]) * .01)[:4, 4:]
    old = bp - new
    m = np.asarray(design['matrix_q16']) / Q16
    r = np.array([[0., 0., 1., 0.]])
    loop = np.block([[ap + new @ m[4:, 4:] @ cp, new @ m[4:, :4] + old @ r],
                     [m[:4, 4:] @ cp, m[:4, :4]]])
    return float(np.max(np.abs(np.linalg.eigvals(loop))))


def main(*, same_feedback=False):
    pulse = BOARD.parent / 'board/Gateway/MOTOR/runs/motor-pulse-calibration/motor-calibration-analysis.json'
    upright = BOARD / 'Gateway/MOTOR/tests/Build/ip570-drive/capture-calibration.json'
    factory = json.loads((BOARD / 'tests/ip570_voltage_model.json').read_bytes())
    mc = json.loads(pulse.read_bytes())['powered_fit']['short_fit_parameters']
    gain = (mc['drive_positive_m_s2_per_v'] + mc['drive_negative_m_s2_per_v']) / 2
    plant = with_effective_motor(factory, mc['damping_s_inv'], gain)
    fit = json.loads(upright.read_bytes())['fitted']
    coeff = np.array([fit[key] for key in ('drive_accel_per_v', 'velocity_decay_per_s',
                     'angle_to_cart_accel', 'sliding_accel', 'gravity_rate_per_s2',
                     'angular_decay_per_s', 'cart_accel_to_angular')])

    # Take the exact existing observer matrix from the sealed session.
    baseline = project()
    baseline['matrix_q16'] = np.insert(np.asarray(baseline['matrix_q16']), 3, 0, axis=1)
    baseline['matrix_q16'] = np.insert(baseline['matrix_q16'], 3, 0, axis=0).tolist()
    baseline['drive_correction_q30'] = [*baseline['drive_correction_q30'], 0]
    baseline['name'] = 'sealed-observer-no-trim'
    designs = [baseline, difference_design('vendor-K-alpha-.4', VENDOR_K, (.4, .4))]
    if same_feedback:
        designs.append(difference_design('sealed-K-filter-alpha-.4', feedback_gains(baseline), (.4, .4)))
    else:
        for scale in (.75, 1., 1.25):
            for alpha in ((.25, .25), (.4, .25), (.55, .4)):
                designs.append(difference_design(f'vendor-x{scale}-alpha-{alpha}',
                                                 np.asarray(VENDOR_K) * scale, alpha))
        for qx in (18000, 100000, 500000, 2000000, 8000000, 24000000):
            q = [qx, 0, 6000, 0, 0]  # Vendor Q/R ratio at qx=18000.
            delayed = build_fixed_delay(plant, lqr_q=q, lqr_r=3, voltage_change_weight=6,
                                        observer_decay=(48, 60))
            for alpha in ((.25, .25), (.4, .4), (.55, .4)):
                designs.append(difference_design(f'delayed-qx-{qx}-alpha-{alpha}', feedback_gains(delayed), alpha, q))

    cases, negative_hold = [], []
    for tag, positive, negative in (('sliding-only', 0., 0.), ('upright-hold', 2.6, 2.479),
                                    ('upright-stress', 3.1, 3.1)):
        for x, angle in ((.06155, 0.), (-.06155, 0.), (.0075, 0.), (0., .6)):
            cases.append((f'{tag}/x{x}/angle{angle}', x, angle, 0., 12., 1., 0., 0., 1., 0., positive, 0.))
            negative_hold.append(negative)

    # Publish only the numerical configuration, not the session's share material.
    specs = []
    for design in designs:
        spec = {key: design[key] for key in ('name', 'matrix_q16', 'drive_correction_q30')}
        spec.update({key: design[key] for key in ('gain', 'alpha', 'filter_beta', 'lqr_q_diagonal') if key in design})
        spec['nominal_radius'] = nominal_radius(design, plant)
        specs.append(spec)
    out = BOARD / 'Gateway/MOTOR/tests/Build/ip570-drive/vendor-difference-screen.json'
    if same_feedback:
        out = out.with_name('vendor-difference-same-feedback.json')
    report = dict(scope='Offline sensitivities, zero initial velocity, 3127 upright zero, no supplementary voltage. '
                        'Upright static thresholds are sensitivity envelopes. No pivot friction model.',
                  steps=4096, sample_ms=20, apply_ms=10, specs=specs, models={})
    for model, fitted in (('pulse-calibrated', None), ('upright-fitted', coeff)):
        stats, trace = simulate(designs, plant, nonlinear=True, seconds=81.92, cases=cases,
                                capture_model=fitted, adc15=True, motor_calibration=mc if fitted is None else None,
                                negative_breakaway=negative_hold, trace_every=1)
        values = np.asarray(trace).reshape(4096, len(designs), len(cases), 6)
        results = []
        for i, design in enumerate(designs):
            records = []
            for j, case in enumerate(cases):
                tail = values[-500:, i, j]
                x_mm = 1000 * tail[:, 1]
                angle_deg = np.degrees(tail[:, 3])
                row = stats[i]['cases'][j]
                records.append(dict(case=case[0], max_abs_mm=float(abs(x_mm).max()),
                                    p95_abs_mm=float(np.quantile(abs(x_mm), .95)),
                                    pp_mm=float(np.ptp(x_mm)), mean_mm=float(x_mm.mean()),
                                    max_abs_angle_deg=float(abs(angle_deg).max()),
                                    peak_mm=row['peak_position_mm'], peak_angle_deg=row['peak_angle_deg'],
                                    failed=row['failed'], passed=bool(not row['failed'] and
                                    abs(x_mm).max() <= 5 and abs(angle_deg).max() <= .5)))
            results.append(records)
        report['models'][model] = results
        out.write_text(json.dumps(report, indent=2), encoding='utf-8')
        print(model, 'complete', flush=True)
    print(out)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--same-feedback', action='store_true', help='isolate the estimator change at sealed gains')
    main(same_feedback=parser.parse_args().same_feedback)
