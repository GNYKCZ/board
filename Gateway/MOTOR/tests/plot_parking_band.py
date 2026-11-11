"""Plot the static parking band and the static-friction trap screen.

Reads the screen JSON written by Gateway/MOTOR/tests/screen_dz_trim.py and
writes docs-facing figures next to it. No hardware access.
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BOARD = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(BOARD / "tests")]
from ip570_fixed_delay import build_fixed_delay, with_effective_motor  # noqa: E402

SCREEN = Path(sys.argv[1]) if len(sys.argv) > 1 else (
    BOARD / "Gateway/MOTOR/tests/Build/ip570-drive/screen-deadzone/screen.json")
OUT = SCREEN.parent

factory = json.loads((BOARD / "tests/ip570_voltage_model.json").read_bytes())
reference = json.loads((BOARD / "Gateway/TEST/three_session_ip570_drive.json").read_bytes())
plant = with_effective_motor(factory, reference["effective_velocity_damping_per_s"],
                             reference["effective_drive_accel_per_v"])


def parking(design):
    rows = np.asarray(design["matrix_q16"], dtype=np.float64) / 65536
    kept = rows[[0, 1, 2, 4]][:, [0, 1, 2, 4, 5]]
    a, b_r, b_y = kept[:2, :2], kept[:2, 2], kept[:2, 3]
    c_state, c_r, c_y = kept[2, :2], kept[2, 2], kept[2, 3]
    drive = c_state @ np.linalg.inv(np.eye(2) - a)
    p, q = float(drive @ b_r + c_r), float(drive @ b_y + c_y)
    slope = (1.0 - p) / q
    voltage = np.linspace(-3.0, 3.0, 121)
    return voltage, voltage * slope * 1000.0, slope * 1000.0


specs = [
    ("sealed Qx=22000 S=6", (22000, 800, 3, 6, (48, 60)), "C0"),
    ("Qx=30000", (30000, 800, 3, 6, (48, 60)), "C1"),
    ("Qx=44000", (44000, 800, 3, 6, (48, 60)), "C2"),
    ("observer 56/60", (22000, 800, 3, 6, (56, 60)), "C3"),
]
figure, (left, right) = plt.subplots(1, 2, figsize=(11.5, 4.6), layout="constrained")
for label, (qx, qa, r, s, decay), colour in specs:
    design = build_fixed_delay(plant, lqr_q=(qx, 0, qa, 0, 0), lqr_r=r,
                               voltage_change_weight=s, observer_decay=decay)
    voltage, position, slope = parking(design)
    left.plot(voltage, position, color=colour, lw=1.6, label=f"{label}: {slope:.1f} mm/V")
left.axhspan(-77.7, 53.9, color="0.85", zorder=0)
left.axhline(47.4, color="k", ls="--", lw=.9)
left.annotate("measured park +47.4 mm", (1.57, 47.4), textcoords="offset points",
              xytext=(-6, 8), ha="right", fontsize=8)
left.axvline(1.718, color="C3", lw=.8, ls=":")
left.axvline(-2.479, color="C3", lw=.8, ls=":")
left.annotate("held +1.72 V", (1.718, -160), rotation=90, fontsize=7, ha="right", va="bottom")
left.annotate("held -2.48 V", (-2.479, -160), rotation=90, fontsize=7, ha="left", va="bottom")
left.set_xlabel("sustained applied voltage (V)")
left.set_ylabel("self-consistent park position (mm)")
left.set_title("A. Linear parking law: y = V / stiffness")
left.grid(alpha=.25)
left.legend(fontsize=7, loc="upper left", framealpha=.95)
left.set_xlim(-3, 3)

report = json.loads(SCREEN.read_text())
cases = [case["name"] for case in report["friction"]["nominal"]["baseline_s6"]["cases"]
             if "park+47.4/" in case["name"]]
names = ["baseline_s6", "s6_dz", "s6_dz_qx44000", "s6_dz_obs5660"]
width = 0.2
for offset, name in enumerate(names):
    entry = report["friction"]["nominal"][name]
    values = {(case["name"]): case for case in entry["cases"]}
    means = [values[case]["tail_mean_mm"] for case in cases]
    p95 = [values[case]["tail_p95_mm"] for case in cases]
    x = np.arange(len(cases)) + (offset - 1.5) * width
    right.bar(x - width / 4, means, width / 2, color=f"C{offset}", label=f"{name} tail mean")
    right.bar(x + width / 4, p95, width / 2, color=f"C{offset}", alpha=.45)
right.set_ylim(-13, 52)
right.axhline(10, color="C3", ls="--", lw=.9)
right.axhline(-10, color="C3", ls="--", lw=.9)
right.set_xticks(np.arange(len(cases)))
right.set_xticklabels([case.replace("park+47.4/", "breakaway ")
                       for case in cases], fontsize=8)
right.set_ylabel("last 2 s of a 40 s run (mm)")
right.set_title("B. Static-friction trap, nominal model (solid mean, faint P95)")
right.grid(axis="y", alpha=.25)
right.legend(fontsize=6, ncol=2, loc="upper center", framealpha=.95)

figure.suptitle("IP570 steady position offset: parking band and dead-zone supplement", fontsize=10)
for extension in ("png", "svg"):
    figure.savefig(OUT / f"parking-band.{extension}", dpi=220)
print(OUT / "parking-band.png")
