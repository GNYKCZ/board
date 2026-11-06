"""Compare the Q16 sampled-data cart-pole model at 20 and 25 ms."""
from dataclasses import replace
from fractions import Fraction

import numpy as np
from scipy.linalg import expm

from verify_quantized_stability import REPO, certify, load_cart_pole_observer_design
from secure_control.scenarios.cart_pole.observer import build_cart_pole_observer_design


def delayed_closed_loop(design, delay_s):
    # z = [plant state, observer state, previous applied command].
    # The actuator holds the old command until the new command arrives.
    scale = 1 << 16
    aq, lq, cq = (np.floor(scale * a + 0.5) / scale for a in (design.A, design.L, -design.K))
    zoh = np.block([[design.Ac, design.Bc], [np.zeros((1, 5))]])
    new_input = expm(zoh * (design.plant.sample_period_s - delay_s))[:4, 4:]
    return np.block([
        [design.Ap, new_input @ cq, design.Bp - new_input],
        [lq @ design.Cp, aq, np.zeros((4, 1))],
        [np.zeros((1, 4)), cq, np.zeros((1, 1))],
    ])


def spectral_radius(matrix):
    return float(np.max(np.abs(np.linalg.eigvals(matrix))))


if __name__ == "__main__":
    current = load_cart_pole_observer_design(REPO / "configs/cart_pole_observer.yaml")
    for period_ms, radius in [(20, Fraction(17, 10)), (25, Fraction(16, 10))]:
        design = build_cart_pole_observer_design(
            replace(current.plant, sample_period_s=period_ms / 1000), current.balance, current.config
        )
        print(f"{period_ms} ms Q16, no added delay:")
        assert certify(design, 16, radius=radius) == (True, True, 99)
        for delay_ms in (0, 8, 10, 12, 15, period_ms):
            print(f"  constant delay {delay_ms:2} ms: rho={spectral_radius(delayed_closed_loop(design, delay_ms / 1000)):.8f}")
        sweep = (spectral_radius(delayed_closed_loop(design, quarter_ms / 4000))
                 for quarter_ms in range(period_ms * 4 + 1))
        maximum = max(sweep)
        print(f"  fixed delay sweep in 0.25 ms increments: max rho={maximum:.8f}")
        assert maximum < 1
