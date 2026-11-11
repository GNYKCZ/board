"""Screen a finite M-side start boost with actual PWM-voltage feedback."""
import json

import numpy as np

from screen_input_voltage_map import scenarios
from tune_vendor_difference import OUT, evaluate, load_models, trajectory_rank


MAX_RISE_V = .15
MAX_TICKS = 6
TICK_S = .02


class StartTrim:
    def __init__(self, specs, count):
        self.specs = {key: np.repeat([d['start_trim'][key] for d in specs], count)
                      for key in ('floor_v', 'target_v', 'fade_speed', 'end_speed')}
        self.rearm_mm = np.repeat([d['start_trim'].get('rearm_mm', 0.) for d in specs], count)
        self.require_progress = np.repeat([d['start_trim'].get('require_progress', False) for d in specs], count)
        self.burst_budget = np.repeat([d['start_trim'].get('burst_budget', MAX_TICKS * 4096) for d in specs], count)
        size = count * len(specs)
        self.age = np.zeros(size, dtype=int)
        self.direction = np.zeros(size)
        self.trim = np.zeros(size)
        self.quiet = np.zeros(size, dtype=int)
        self.disabled_ticks = np.zeros(size, dtype=int)
        self.locked = np.zeros(size, dtype=bool)
        self.start_position = np.zeros(size, dtype=int)
        self.previous = None
        self.count = np.zeros(size, dtype=int)
        self.max_trim_v = np.zeros(size)
        self.max_rise_v = np.zeros(size)
        self.previous_trim = np.zeros(size)
        self.run_length = np.zeros(size, dtype=int)
        self.max_run_length = np.zeros(size, dtype=int)

    def __call__(self, request, measurements):
        position = measurements[:, 0]
        if self.previous is None:
            self.previous = [position.copy(), position.copy()]
        speed = abs(position - self.previous[0]) / (65.536 * 2 * TICK_S)
        self.previous = [self.previous[1], position.copy()]
        amplitude = abs(request)
        angle_deg = np.degrees(abs(measurements[:, 1]) / 65536)
        magnitude = abs(position) / 65.536
        sign = np.sign(request)
        p = self.specs
        in_gate = ((magnitude > 5.) & (magnitude < 80.) & (angle_deg <= .5) &
                   (amplitude >= p['floor_v']) & (amplitude < p['target_v']))
        # A timeout may not immediately start another pulse. Require 100 ms
        # of zero/small request or being back inside the position tolerance.
        displaced = abs(position - self.start_position) / 65.536 >= self.rearm_mm
        reset = ((amplitude < p['floor_v']) & displaced) | (magnitude <= 5.)
        progress = (abs(self.start_position) - abs(position)) / 65.536 >= self.rearm_mm
        settled_progress = progress & (speed <= p['fade_speed']) & (abs(request) < p['target_v'])
        reset = np.where(self.require_progress, settled_progress, reset)
        self.disabled_ticks = np.where(reset, np.minimum(5, self.disabled_ticks + 1), 0)
        self.locked &= self.disabled_ticks < 5
        active = self.age > 0
        eligible = in_gate & (speed <= p['fade_speed']) & ~self.locked & ~active & (self.count < self.burst_budget)
        self.quiet = np.where(eligible, self.quiet + 1, 0)
        start = self.quiet >= 5
        self.start_position = np.where(start, position, self.start_position)
        self.direction = np.where(start, sign, self.direction)
        self.count += start
        self.locked |= start
        going = (active | start) & in_gate & (self.direction == sign) & (speed < p['end_speed'])
        fade = np.clip((p['end_speed'] - speed) / (p['end_speed'] - p['fade_speed']), 0., 1.)
        headroom = np.maximum(0., p['target_v'] - amplitude)
        limit = np.minimum(headroom, MAX_RISE_V * MAX_TICKS * fade)
        # If a speed rise has begun, the remaining boost can only fall.
        ramp = np.where(speed > p['fade_speed'], self.trim, self.trim + MAX_RISE_V)
        new_trim = np.where(going, np.minimum(ramp, limit), 0.)
        age = np.where(new_trim > 0., self.age + 1, 0)
        self.age = np.where(age >= MAX_TICKS, 0, age)
        self.trim = np.where(self.age > 0, new_trim, 0.)
        self.max_trim_v = np.maximum(self.max_trim_v, new_trim)
        self.max_rise_v = np.maximum(self.max_rise_v, new_trim - self.previous_trim)
        self.previous_trim = new_trim
        self.run_length = np.where(new_trim > 0., self.run_length + 1, 0)
        self.max_run_length = np.maximum(self.max_run_length, self.run_length)
        return request + sign * new_trim


def pair(design, floor, target, fade, end):
    return dict(design, name=f'{design["name"].split("/")[0]}/min={floor:g}/target={target:g}/fade={fade:g}-{end:g}',
                start_trim=dict(floor_v=floor, target_v=target, fade_speed=fade, end_speed=end))


def run(designs, models, cases, seconds, step_us):
    count = len(cases[0])
    first = StartTrim(designs, count)
    second = StartTrim(designs, count)
    # evaluate runs the nominal and upright model consecutively. Each model
    # gets independent actuator history on its first sample.
    tick = 0
    steps = int(seconds / TICK_S)

    def apply(u, y):
        nonlocal tick
        state = first if tick < steps else second
        tick += 1
        return state(u, y)

    rows = evaluate(designs, *models, seconds=seconds, step_us=step_us, case_set=cases, supplement=apply)
    assert tick == 2 * steps
    for index, design in enumerate(designs):
        for model_index, state in enumerate((first, second)):
            for j in range(count):
                i = index * count + j
                record = rows[design['name']][model_index * count + j]
                record.update(bursts=int(state.count[i]), peak_trim_v=float(state.max_trim_v[i]),
                              peak_rise_v=float(state.max_rise_v[i]), max_ticks=int(state.max_run_length[i]))
                assert record['peak_rise_v'] <= MAX_RISE_V + 1e-12 and record['max_ticks'] <= MAX_TICKS
    return rows


def main():
    models = load_models()
    reference = json.loads((OUT / 'input-voltage-map.json').read_bytes())['finalists']
    base = next(d for d in reference if d['name'] == 'trajectory-2-1-300/identity/pwm-voltage')
    cases = scenarios(False)
    designs = [pair(base, floor, cap, fade, end)
               for floor in (.25, .4, .55) for cap in (1.4, 1.6, 2., 2.8)
               for fade, end in ((5.4, 10.9), (5.4, 16.3), (8.2, 19.))]
    baseline = pair(base, .4, 0., 5.4, 16.3)
    short = run(designs + [baseline], models, cases, 20., 1000)
    finalists = [baseline]
    for target in (1.4, 1.6, 2., 2.8):
        pool = [d for d in designs if d['start_trim']['target_v'] == target]
        finalists.append(min(pool, key=lambda d: trajectory_rank(short[d['name']])))
    seed = pair(base, .4, 1.6, 5.4, 16.3)
    finalists = list({d['name']: d for d in (*finalists, seed)}.values())
    report = dict(sample_ms=20, max_rise_v=MAX_RISE_V, max_ticks=MAX_TICKS,
                  short_count=len(designs) + 1, finalists=finalists, short=short)
    out = OUT / 'bounded-start-trim.json'
    for label, selected in (('validation', cases), ('holdout', scenarios(True))):
        report[label] = run(finalists, models, selected, 81.92, 500)
        out.write_text(json.dumps(report, indent=2), encoding='utf-8')
        for d in finalists:
            rows = report[label][d['name']]
            print(label, d['name'], trajectory_rank(rows), 'pass', sum(r['passed'] for r in rows), flush=True)


if __name__ == '__main__':
    main()
