"""Verify the local linear model certificate using exact rational inequalities."""
from fractions import Fraction as F
from itertools import product
from math import ceil, floor, isqrt
from pathlib import Path
import sys

import numpy as np
from scipy.linalg import eigvalsh, solve_discrete_lyapunov

REPO = Path(__file__).resolve().parents[1] / "secure_pid_hvac"
sys.path.insert(0, str(REPO / "src"))
from secure_control.scenarios.cart_pole.observer import load_cart_pole_observer_design


def exact(matrix):
    return np.vectorize(lambda x: F(float(x)), otypes=[object])(matrix)


def ldl(matrix):
    n = len(matrix)
    lower = np.eye(n, dtype=object)
    diagonal = []
    for i in range(n):
        pivot = matrix[i, i] - sum(lower[i, k]**2 * diagonal[k] for k in range(i))
        if pivot <= 0:
            raise ValueError("matrix is not positive definite")
        diagonal.append(pivot)
        for j in range(i+1, n):
            lower[j, i] = (matrix[j, i] - sum(lower[j, k]*lower[i, k]*diagonal[k]
                                             for k in range(i))) / pivot
    return lower, diagonal


def project(row, factors):
    lower, diagonal = factors
    y = []
    for i, value in enumerate(row):
        y.append(value - sum(lower[i, k]*y[k] for k in range(i)))
    return sum(value**2 / d for value, d in zip(y, diagonal, strict=True))


def sqrt_up(value, scale=10**9):
    scaled = value * scale**2
    root = isqrt(ceil(scaled))
    return F(root + (root**2 < scaled), scale)


def certify(design, ell, *, radius=F(17, 10)):
    s = 1 << ell
    a, l, c = [exact(x) for x in (design.A, design.L, -design.K)]
    ap, bp, cp = [exact(x) for x in (design.Ap, design.Bp, design.Cp)]
    quantize = np.vectorize(lambda x: F(floor(s*x + F(1, 2)), s), otypes=[object])
    aq, lq, cq = map(quantize, (a, l, c))
    nominal = np.block([[ap, bp@c], [l@cp, a]])
    closed = np.block([[ap, bp@cq], [lq@cp, aq]])
    alpha = F(986, 1000)
    estimate = np.asarray(closed, dtype=float)
    p0 = solve_discrete_lyapunov((estimate / float(alpha)).T, np.eye(8))
    # 浮点仅用于搜索。将候选 P 冻结成有理数后，以下用精确 LDL 验证。
    p = exact(np.rint((p0 + p0.T) * 2**23) / 2**24)
    factors = ldl(p)
    ldl(alpha**2 * p - closed.T@p@closed)
    noise = np.block([[np.zeros((4, 6), dtype=int)],
                      [lq * F(1, 2*s), np.eye(4, dtype=int) * F(3, 2*s)]])
    beta = sqrt_up(max(w @ p @ w for w in (noise @ signs for signs in product((-1, 1), repeat=6))))
    projection = lambda row: sqrt_up(project(row, factors))
    output = np.r_[np.zeros(4, dtype=int), cq[0]]
    physical = np.vstack((np.eye(8, dtype=int)[:4], output))
    limits = list(map(F, (*design.balance.safe_abs, design.plant.max_applied_force_n)))
    safe = alpha*radius + beta <= radius and all(
        radius * projection(row) <= limit for row, limit in zip(physical, limits, strict=True))
    raw = max(ceil(radius*projection(row)*s*s + sum(map(abs, lq[i]))*s/2)
              for i, row in enumerate(closed[4:]))
    raw_output = ceil(radius * projection(output) * s*s)
    kappa = raw.bit_length() + 1
    # 输出累加器另需在中心模区间；给出保守的位长下界。
    bits = max(kappa + 64 + 2, raw_output.bit_length() + 2)
    delta_matrix = (closed-nominal).T @ p @ (closed-nominal)
    approx = eigvalsh(np.asarray(delta_matrix, dtype=float), np.asarray(p, dtype=float))[-1]
    delta = F(ceil(10**6 * np.sqrt(approx)) + 1, 10**6)
    ldl(delta**2*p - delta_matrix)
    nominal_inside = True
    try:
        ldl(p - nominal.T@p@nominal)
    except ValueError:
        nominal_inside = False
    error = (beta + delta*radius) / (1-alpha)
    bounds = [float(error * projection(row)) for row in np.eye(8, dtype=int)[[0, 2]]]
    x0 = exact(np.asarray(design.plant.initial_state))
    z0 = np.r_[x0, quantize(x0)]
    print(f"ell={ell} alpha={float(alpha):.3f} beta<={float(beta):.9f} "
          f"delta<={float(delta):.6f} R={float(radius):.1f} invariant={safe} "
          f"nominal_invariant={nominal_inside} default_inside={z0@p@z0 <= radius**2} "
          f"default_initial_norm<={float(sqrt_up(z0@p@z0)):.6f}")
    print(f"  raw_state<={raw} raw_output<={raw_output} kappa>={kappa} q_bits>={bits} "
          f"error_position<={bounds[0]:.8f} m error_angle<={bounds[1]:.8f} rad")
    return safe, nominal_inside, bits


if __name__ == "__main__":
    design = load_cart_pole_observer_design(REPO / "configs/cart_pole_observer.yaml")
    outcomes = [certify(design, ell) for ell in (16, 14, 12)]
    assert outcomes == [(True, True, 99), (True, True, 95), (False, True, 91)]
