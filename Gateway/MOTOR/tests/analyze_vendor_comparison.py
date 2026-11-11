# Last modified: 2026-11-07 13:50:09 UTC+8.
"""Compare vendor feedback, observer preparation and LQR effort weights.

Analysis only: common reconstructed nominal plant, 12 V/6900 PWM saturation.
The observer uses proposed actual-input correction. No firmware is modified.
"""
import json
import math
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm, solve_discrete_are

BOARD = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent / "Build/ip570-drive/vendor-comparison"


def analyze():
    model = json.loads((BOARD / "tests/ip570_voltage_model.json").read_text())
    session = json.loads((BOARD / "Gateway/TEST/three_session_ip570_drive.json").read_text())
    p = model["vendor_parameters"]
    rod = p["J"]+p["m"]*p["l"]**2
    moving = p["M"]+p["I"]/p["r"]**2
    ml = p["m"]*p["l"]
    ap, bp, cp, gain = (np.array(model["matrices"][name]) for name in ("Ap", "Bp", "Cp", "L"))
    original_k = np.array(model["matrices"]["K"]).ravel()
    # Historical two-sample scheme, kept explicit for the comparison report.
    startup = np.zeros((5,6)); startup[0,4] = startup[2,5] = 1
    difference = startup.copy()
    difference[1,0], difference[1,4] = -50,50
    difference[3,2], difference[3,5] = -50,50

    def derivative(x, voltage):
        force = p["Km"]/(2*p["R"]*p["r"])*voltage
        force -= p["Km"]*p["Ke"]/(2*p["R"]*p["r"]**2)*x[1]
        accel = np.linalg.solve([[moving+p["m"], ml*math.cos(x[2])],
                                [ml*math.cos(x[2]), rod]],
                               [force+ml*math.sin(x[2])*x[3]**2,
                                ml*p["g"]*math.sin(x[2])])
        return np.array([x[1], accel[0], x[3], accel[1]])

    def advance(x, voltage, seconds):
        if not seconds:
            return x
        return solve_ivp(lambda _, z: derivative(z, voltage), (0, seconds), x,
                         rtol=1e-8, atol=1e-10).y[:, -1]

    def run(degrees, kind, delay, k=original_k):
        x = np.array([0., 0., math.radians(degrees), 0.])
        estimate = x.copy() if kind == "observer_prepared" else np.zeros(4)
        previous_y = cp@x
        speeds = np.zeros(2)
        old_voltage = 0.
        coefficients = np.block([[ap-bp@k.reshape(1,4)-gain@cp, gain],
                                 [-k.reshape(1,4), np.zeros((1,2))]])
        coefficients = np.floor(coefficients*65536+.5)/65536
        rows = []
        for step in range(300):
            y = cp@x
            if kind == "vendor_prepared":
                # Vendor derivative history has settled before the button.
                speeds = .4*(y-previous_y)/.020+.6*speeds
                previous_y = y.copy()
                requested = float(-k@np.array([y[0], speeds[0], y[1], speeds[1]]))
            else:
                selected = (startup if step == 0 else difference) if kind == "observer_two_free_samples" and step < 2 else coefficients
                computed = selected@np.r_[estimate, y]
                requested = float(computed[4])
            voltage = math.trunc(np.clip(requested, -11.5, 11.5)*600)/600
            if kind != "vendor_prepared":
                estimate = computed[:4]+bp.ravel()*(voltage-requested)
            rows.append(dict(position_mm=float(x[0]*1000), requested_v=requested))
            x = advance(x, old_voltage, delay)
            x = advance(x, voltage, .020-delay)
            old_voltage = voltage
        return dict(initial_deg=degrees, controller=kind, delay_ms=round(delay*1000),
                    peak_position_mm=max(abs(row["position_mm"]) for row in rows),
                    peak_requested_v=max(abs(row["requested_v"]) for row in rows),
                    final_angle_deg=math.degrees(x[2]))

    comparison = [run(degrees, kind, delay) for degrees in (.5, 1, 5, 10)
                  for kind, delay in (("vendor_prepared", 0), ("vendor_prepared", .008),
                                      ("observer_prepared", .008),
                                      ("observer_two_free_samples", .008))]
    tuning = []
    augmented = np.zeros((5,5))
    augmented[:4,:4] = model["matrices"]["Ac"]
    augmented[:4,4:] = model["matrices"]["Bc"]
    new_input = expm(augmented*.012)[:4,4:]
    for effort_weight in (1, 2, 4):
        penalty = solve_discrete_are(ap, bp, np.diag([6000, 0, 2000, 0]), [[effort_weight]])
        k = np.linalg.solve(np.array([[effort_weight]])+bp.T@penalty@bp,
                            bp.T@penalty@ap).ravel()
        aq = np.floor((ap-bp@k.reshape(1,4)-gain@cp)*65536+.5)/65536
        bq = np.floor(gain*65536+.5)/65536
        cq = np.floor(-k.reshape(1,4)*65536+.5)/65536
        linear_transition = np.block([[ap, new_input@cq, bp-new_input],
                                      [bq@cp, aq, np.zeros((4,1))],
                                      [np.zeros((1,4)), cq, np.zeros((1,1))]])
        radius = float(max(abs(np.linalg.eigvals(linear_transition))))
        tuning.append(dict(R=effort_weight, K=k.tolist(), nominal_8ms_radius=radius,
                           one_degree=run(1, "observer_prepared", .008, k),
                           ten_degrees=run(10, "observer_prepared", .008, k)))
    summary = dict(scope="Nominal nonlinear plant; zero initial velocities; 12 V supply; "
                   "11.5 V saturation and PWM quantization. Prepared modes assume correct "
                   "state/history at release; two-free-samples mode releases before initialization. "
                   "Observer uses proposed actual-input correction, not current firmware. "
                   "No ADC noise, finite-field rounding or actual startup handshake timing.",
                   K=original_k.tolist(), comparison=comparison, tuning=tuning,
                   one_adc_count_angle_deg=.0879,
                   one_adc_count_velocity_term_v=abs(original_k[3])*math.radians(.0879)/.020)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    analyze()
