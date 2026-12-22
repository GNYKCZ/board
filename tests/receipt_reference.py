"""Paired replay with the same inputs, zero initial state and truncation offsets."""
from decimal import Decimal
from random import Random
import subprocess

from live52_receipt import coefficients, reduced_matrix

SCALE = 65536


def dot(row, values):
    return sum(a * b for a, b in zip(row, values, strict=True))


def check_algebra():
    rows, gain = coefficients()
    reduced = reduced_matrix(rows, gain)
    rng = Random(52)
    for _ in range(1024):
        z1, z2, prior, position, angle, applied = [rng.randint(-800000, 800000) for _ in range(6)]
        state = [z1 + gain[0]*prior, z2 + gain[1]*prior, prior]
        w1, w2, w3, request = [dot(row, [*state, position, angle]) for row in rows]
        result = [dot(row, [z1, z2, prior, position, angle]) for row in reduced]
        assert request == result[2]
        for w, l, z in zip([w1, w2, w3], gain, [*result[:2], 0]):
            assert w + l*(applied*SCALE - request) == z + l*applied*SCALE
    print('PASS 1024 exact receipt transformations')


def nearest(value, divisor):
    magnitude = (abs(value) + divisor//2)//divisor
    return -magnitude if value < 0 else magnitude


def read_trace(path):
    samples = []
    for line in path.read_text(encoding="ascii").splitlines():
        if not line or line.startswith("G "):
            continue
        row, position, angle, voltage = line.split(",")
        if int(row) != len(samples)+1:
            raise ValueError(f"{path}: discontinuous samples")
        # G prints mm, degrees x 100 and V x 10, each to three decimals.
        raw = [int(Decimal(x)*1000) for x in (position, angle, voltage)]
        samples.append([nearest(x*SCALE, scale) for x, scale in zip(raw, (1000000, 5729578, 10000))])
    if len(samples) != 4096:
        raise ValueError(f"{path}: expected 4096 samples")
    return samples


def compare(exe, path, reference=None):
    rows, gain = coefficients()
    samples = read_trace(path)
    payload = "".join(f"{p} {angle} {a}\n" for p, angle, a in samples)
    result = subprocess.run([exe, "trace"], input=payload, text=True, capture_output=True, check=True)
    if reference:
        base = subprocess.run([reference, "trace"], input=payload, text=True, capture_output=True, check=True)
        assert result.stdout == base.stdout, f"{path}: compact output or truncation masks differ"
        print(f"PASS {path.parent.name} compact vs receipt, 4096 identical requests and mask pairs")
    records = result.stdout.splitlines()
    assert records.pop().startswith("PASS 4096 outputs")
    state = [0, 0, 0]
    errors = []
    for (position, angle, applied), record in zip(samples, records, strict=True):
        actual, r1, r2 = map(int, record.split())
        w1, w2, _, request = [dot(row, [*state, position, angle]) for row in rows]
        delta = nearest(applied*SCALE - request, SCALE)
        state = [(w+r)//SCALE + nearest(l.numerator*delta, l.denominator)
                 for w, r, l in zip((w1, w2), (r1, r2), gain[:2])]
        state.append(applied)
        errors.append(abs(request-actual)*1000/SCALE**2)
    print(f"{path.parent.name} 4096 paired requests, mean abs {sum(errors)/len(errors):.5f} mV, "
          f"max abs {max(errors):.5f} mV at row {errors.index(max(errors))+1}")
