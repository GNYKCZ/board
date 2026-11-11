"""Evaluate signed input-voltage maps at the point before PWM conversion."""
import json

import numpy as np

from tune_vendor_difference import OUT, evaluate, load_models, trajectory_rank


def map_functions(designs, case_count):
    """Vectorized signed forward map and optional inverse on applied PWM volts."""
    def transform(values, inverse):
        result = np.empty_like(values)
        for index, design in enumerate(designs):
            section = slice(index * case_count, (index + 1) * case_count)
            signed = values[section]
            magnitude = abs(signed)
            if inverse and design['feedback'] == 'pwm-voltage':
                result[section] = signed
                continue
            entry = design['map']
            if entry['label'] == 'literal-steps':
                extra = np.select([magnitude < 1, magnitude < 2], [1.2, 1.], default=0.)
                result[section] = np.sign(signed) * (magnitude + extra)
                continue
            requested = np.array(entry['requested_v'])
            mapped = magnitude.copy()
            # The map is the identity beyond its last knot. Partition by
            # sign because both physical knot arrays must remain monotonic.
            for side, mask in (('negative', signed < 0), ('positive', signed >= 0)):
                if np.any(mask):
                    knots = entry[f'{side}_v']
                    inside = mask & (magnitude < requested[-1])
                    x, y = (knots, requested) if inverse else (requested, knots)
                    mapped[inside] = np.interp(magnitude[inside], x, y)
            result[section] = np.sign(signed) * mapped
        return result

    return lambda u, _y: transform(u, False), lambda v: transform(v, True)


def build_maps(motor):
    requested = np.array([0., .2, .5, 1., 1.5, 2., 3., 4., 5.])
    results = []
    for label, weights in (
        ('identity', [0.] * 9),
        ('conservative', [0., .10, .35, .70, .70, .50, .20, 0., 0.]),
        ('calibrated', [0., .12, .50, 1., 1., .85, .45, .15, 0.]),
        ('earlier-knee', [0., .25, .75, 1., 1., .85, .45, .15, 0.]),
    ):
        sides = {f'{direction}_v': (requested + np.asarray(weights) *
                 motor[f'kinetic_voltage_offset_{direction}_v']).tolist()
                 for direction in ('positive', 'negative')}
        assert all(np.all(np.diff(knots) > 0) for knots in sides.values())
        results.append(dict(label=label, requested_v=requested.tolist(), **sides))
    results.append(dict(label='literal-steps'))
    return results


def scenarios(holdout):
    if holdout:
        starts = [(6.8, 0., 0., 11.8), (-8.2, 0., 0., 12.4), (34., -.6, -.006, 12.6),
                  (-42., .4, .012, 11.5), (0., -.85, 0., 12.)]
        holds = [(0., 0., 1.), (1.25, 1.35, 0.), (2.321, 2.479, 0.), (2.6, 2.6, 1.)]
    else:
        starts = [(6., 0., 0., 12.), (-12., 0., 0., 12.), (47.4, 0., 0., 12.), (0., .6, 0., 12.)]
        holds = [(0., 0., 1.), (1.2, 1.4, 0.), (2.6, 2.479, 0.)]
    cases, negative = [], []
    for p, n, noise in holds:
        for x, theta, velocity, supply in starts:
            cases.append((f'hold={p:g}/{n:g};noise={noise:g};x={x:g};theta={theta:g}', x / 1000, theta,
                          velocity, supply, 1., 0., 0., noise, 0., p, 0.))
            negative.append(n)
    return cases, negative


def run(designs, models, seconds, step, holdout=False):
    cases = scenarios(holdout)
    command, correction = map_functions(designs, len(cases[0]))
    return evaluate(designs, *models, seconds=seconds, step_us=step, case_set=cases,
                    supplement=command, correction_input=correction)


def main():
    models = load_models()
    maps = build_maps(models[1])
    trajectory = json.loads((OUT / 'trajectory-results.json').read_bytes())['finalists']
    limited = json.loads((OUT / 'trim-noise-limited.json').read_bytes())['finalists']
    controllers = [next(d for d in trajectory if d['name'] == name)
                   for name in ('trajectory-2-1-300', 'dc0.55-trial2')]
    controllers.append(next(d for d in limited if d['name'].startswith('noise-1-dc-2/cap=0.000')))
    designs = []
    for controller in controllers:
        for curve in maps:
            modes = ('pwm-voltage', 'inverse-map') if curve['label'] not in ('identity', 'literal-steps') else ('pwm-voltage',)
            for feedback in modes:
                name = '/'.join((controller['name'].split('/')[0], curve['label'], feedback))
                designs.append(dict(controller, name=name, map=curve, feedback=feedback))
    out = OUT / 'input-voltage-map.json'
    short = run(designs, models, 20., 1000)
    finalists = [d for d in designs if d['map']['label'] == 'identity']
    for mode in ('pwm-voltage', 'inverse-map'):
        pool = [d for d in designs if d['feedback'] == mode and d['map']['label'] != 'identity']
        finalists.extend(sorted(pool, key=lambda d: trajectory_rank(short[d['name']]))[:2])
    base_name = controllers[0]['name']
    finalists.extend(d for d in designs if d['name'] in (f'{base_name}/calibrated/pwm-voltage',
                     f'{base_name}/calibrated/inverse-map', f'{base_name}/literal-steps/pwm-voltage'))
    matched_names = {d['name'].removesuffix('/inverse-map') + '/pwm-voltage'
                     for d in finalists if d['feedback'] == 'inverse-map'}
    finalists.extend(d for d in designs if d['name'] in matched_names)
    finalists = list({d['name']: d for d in finalists}.values())
    report = dict(scope='Offline sensitivity with the measured voltage convention PWM*Vbus/7200. '
                        'Piecewise taper and low-voltage ramp are engineering choices. '
                        'Inverse-map estimates an equivalent input from applied PWM voltage; it cannot measure force.',
                  maps=maps, finalists=finalists, short=short)
    for stage in ('validation', 'holdout'):
        report[stage] = run(finalists, models, 81.92, 500, holdout=stage == 'holdout')
        out.write_text(json.dumps(report, indent=2), encoding='utf-8')
        for name, rows in report[stage].items():
            print(stage, name, trajectory_rank(rows), sum(r['passed'] for r in rows), flush=True)
    print(out)


if __name__ == '__main__':
    main()
