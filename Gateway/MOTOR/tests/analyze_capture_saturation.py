# Last modified: 2026-11-07 13:50:09 UTC+8.
"""Estimate capture travel with a reconstructed nonlinear IP570 plant.

Run with the workspace NumPy/SciPy environment. This evaluates a proposed
saturation feedback path; it does not execute firmware or change its limits.
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

BOARD = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent / "Build/ip570-drive/capture-saturation"


def analyze():
    model = json.loads((BOARD / "tests/ip570_voltage_model.json").read_text())
    session = json.loads((BOARD / "Gateway/TEST/three_session_ip570_drive.json").read_text())
    p = model["vendor_parameters"]
    rod = p["J"] + p["m"] * p["l"] ** 2
    moving = p["M"] + p["I"] / p["r"] ** 2
    ml = p["m"] * p["l"]
    matrix = np.array(model["matrix_q16"]) / 65536
    bp = np.array(model["matrices"]["Bp"]).ravel()
    cp = np.array(model["matrices"]["Cp"])
    # Historical two-sample scheme, kept explicit for the comparison report.
    startup = np.zeros((5,6)); startup[0,4] = startup[2,5] = 1
    difference = startup.copy()
    difference[1,0], difference[1,4] = -50,50
    difference[3,2], difference[3,5] = -50,50

    def derivative(x, voltage):
        force = p["Km"] / (2*p["R"]*p["r"]) * voltage
        force -= p["Km"]*p["Ke"] / (2*p["R"]*p["r"]**2) * x[1]
        mass = [[moving+p["m"], ml*math.cos(x[2])],
                [ml*math.cos(x[2]), rod]]
        rhs = [force+ml*math.sin(x[2])*x[3]**2,
               ml*p["g"]*math.sin(x[2])]
        acceleration = np.linalg.solve(mass, rhs)
        return np.array([x[1], acceleration[0], x[3], acceleration[1]])

    # Check that the reconstructed nonlinear plant agrees with the local
    # voltage model at the upright equilibrium, including coordinate signs.
    epsilon = 1e-6
    jacobian = np.column_stack([
        (derivative(np.eye(4)[i]*epsilon, 0)-
         derivative(-np.eye(4)[i]*epsilon, 0))/(2*epsilon)
        for i in range(4)])
    voltage_jacobian = (derivative(np.zeros(4), epsilon)-
                        derivative(np.zeros(4), -epsilon))/(2*epsilon)
    np.testing.assert_allclose(jacobian, model["matrices"]["Ac"], atol=1e-7, rtol=0)
    np.testing.assert_allclose(voltage_jacobian,
                               np.array(model["matrices"]["Bc"]).ravel(), atol=1e-7, rtol=0)

    def advance(x, voltage, duration):
        return solve_ivp(lambda _, state: derivative(state, voltage),
                         (0, duration), x, rtol=1e-8, atol=1e-10).y[:, -1]

    results = []
    OUT.mkdir(parents=True, exist_ok=True)
    for feedback in (False, True):
        for degrees, rate in ((5, 0), (5, .2), (10, 0), (10, .2)):
            x = np.array([0., 0., math.radians(degrees), rate])
            estimate = np.zeros(4)
            previous = 0.
            trajectory = []
            for step in range(500):
                measurements = cp @ x
                coefficients = startup if step == 0 else difference if step == 1 else matrix
                computed = coefficients @ np.r_[estimate, measurements]
                requested = float(computed[4])
                applied = math.trunc(np.clip(requested, -11.5, 11.5)*600)/600
                estimate = computed[:4].copy()
                if feedback:
                    estimate += bp*(applied-requested)
                trajectory.append(dict(step=step, sample_ms=step*20,
                    position_mm=float(x[0]*1000), angle_deg=math.degrees(x[2]),
                    requested_v=requested, applied_v=applied))
                x = advance(x, previous, .008)
                x = advance(x, applied, .012)
                previous = applied
                if abs(x[2]) > math.radians(60):
                    break
            name = f"angle-{degrees}-rate-{rate}-feedback-{int(feedback)}"
            (OUT/(name+".json")).write_text(json.dumps(trajectory, indent=2)+"\n")
            results.append(dict(initial_deg=degrees, initial_rate_rad_s=rate,
                applied_voltage_feedback=feedback,
                peak_requested_v=max(abs(r["requested_v"]) for r in trajectory),
                saturation_steps=sum(abs(r["requested_v"])>11.5 for r in trajectory),
                peak_position_mm=max(abs(r["position_mm"]) for r in trajectory),
                peak_angle_deg=max(abs(r["angle_deg"]) for r in trajectory),
                final_position_mm=float(x[0]*1000), final_angle_deg=math.degrees(x[2])))
    summary = dict(scope="Reconstructed nonlinear nominal plant; Q16 controller coefficients; "
                   "two-sample initialization; fixed 8 ms delay; 12 V supply and PWM quantization. "
                   "Travel and admission stops are omitted to measure required travel. "
                   "No ADC noise, field randomized rounding, dry friction or motor inductance. "
                   "Applied-input correction is a proposed observer path, not current firmware.",
                   upright_jacobian_checked=True, results=results)
    (OUT/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    analyze()
