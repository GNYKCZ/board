"""Offline source audit: reproduce the IP570 manual's nominal voltage-input model.

Research only: does not generate deployment configuration or modify firmware.
"""
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete, place_poles


def analyze():
    m, M, l, J = 0.0923, 0.1945, 0.1950, 0.0029
    g, resistance, radius = 9.8, 3.75, 0.018
    km, ke, inertia = 0.183, 0.232, 7.083e-6
    equivalent = m * J + (J + m * l**2) * (M + inertia / radius**2)
    ac = np.array([
        [0, 1, 0, 0],
        [0, -km * ke * (J + m * l**2) / (equivalent * resistance * radius**2),
         -m**2 * l**2 * g / equivalent, 0],
        [0, 0, 0, 1],
        [0, m * l * km * ke / (equivalent * resistance * radius**2),
         m * g * l * (M + m + inertia / radius**2) / equivalent, 0],
    ])
    bc = np.array([[0], [km * (J + m * l**2) / (equivalent * resistance * radius)],
                   [0], [-m * l * km / (equivalent * resistance * radius)]])
    cp = np.array([[1., 0, 0, 0], [0, 0, 1., 0]])

    def spectral_radius(matrix):
        return float(np.max(np.abs(np.linalg.eigvals(matrix))))

    result = {
        "scope": "nominal linear, ideal voltage actuator, no sampling-to-actuation delay; not hardware acceptance",
        "source": "WHEELTEC linear cart-pole research manual, printed page 11",
        "parameters": dict(m_kg=m, M_kg=M, l_m=l, J_kg_m2=J, g_m_s2=g,
                           resistance_ohm=resistance, pulley_radius_m=radius,
                           Km=km, Ke=ke, pulley_inertia_kg_m2=inertia),
        "Ac": ac.tolist(), "Bc": bc.tolist(), "Cp": cp.tolist(), "periods": [],
    }
    for period in (0.020, 0.025):
        ap, bp, _, _, _ = cont2discrete((ac, bc, cp, np.zeros((2, 1))), period)
        p = solve_discrete_are(ap, bp, np.diag([12000., 0., 2000., 0.]), np.eye(1))
        gain = np.linalg.solve(np.eye(1) + bp.T @ p @ bp, bp.T @ p @ ap)
        observer = place_poles(ap.T, cp.T, np.exp(-np.array([12, 14, 16, 18]) * period),
                               rtol=1e-10, maxiter=200).gain_matrix.T
        controller_a = ap - bp @ gain - observer @ cp
        augmented = np.block([[ap, -bp @ gain], [observer @ cp, controller_a]])
        result["periods"].append({
            "sample_period_s": period, "Ap": ap.tolist(), "Bp": bp.tolist(),
            "K": gain.tolist(), "L": observer.tolist(),
            "controller_A": controller_a.tolist(), "controller_B": observer.tolist(),
            "controller_C": (-gain).tolist(), "controller_D": [[0., 0.]],
            "feedback_radius": spectral_radius(ap - bp @ gain),
            "observer_radius": spectral_radius(ap - observer @ cp),
            "augmented_radius": spectral_radius(augmented),
            "controller_radius": spectral_radius(controller_a),
            "source_code_gain_feedback_radius": spectral_radius(
                ap - bp @ np.array([[-64.3246, -51.7069, -109.4812, -19.5620]])),
        })
    return result


if __name__ == "__main__":
    report = analyze()
    output = Path(__file__).parent / "Build" / "client_analysis" / "vendor_model_analysis.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for entry in report["periods"]:
        print(entry["sample_period_s"], "K", entry["K"],
              "feedback/observer/augmented/controller radii",
              *(entry[k] for k in ("feedback_radius", "observer_radius", "augmented_radius", "controller_radius")))
