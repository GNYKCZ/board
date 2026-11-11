"""Plot a complete IP570 CSV4, low-speed CSV5 or dead-zone CSV5 capture."""
import argparse
import math
from pathlib import Path
import re
from statistics import mean, pstdev


def load_trace(path, steps, *, include_compensation=False):
    """Return legacy Q16/Q16/mV units for raw and scaled display logs."""
    pattern = re.compile(r"(\d+),(-?\d+),(-?\d+),(-?\d+)(?:,(-?\d+))?")
    display = re.compile(r"(\d+),(-?\d+\.\d{3}),(-?\d+\.\d{3}),(-?\d+\.\d{3})")
    rows = []
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if match := pattern.fullmatch(line):
            fields = match.groups() if include_compensation else match.groups()[:4]
            rows.append(tuple(int(value) for value in fields if value is not None))
        elif match := display.fullmatch(line):
            step, mm, deg100, volt10 = match.groups()
            rows.append((int(step), round(float(mm) * 65536 / 1000),
                         round(math.radians(float(deg100) / 100) * 65536),
                         float(volt10) * 100))
    if [row[0] for row in rows] != list(range(1, steps + 1)):
        raise ValueError(f"Expected one consecutive CSV4 or CSV5 run of {steps} steps, found {len(rows)} rows. "
                         "Check the G firmware, start capture before PA5, and inspect G LOG GAP.")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("console", type=Path)
    parser.add_argument("--steps", type=int, default=4096)
    args = parser.parse_args()
    if args.steps < 2:
        parser.error("--steps must be at least 2")
    rows = load_trace(args.console, args.steps, include_compensation=True)
    if any(len(row) != len(rows[0]) for row in rows):
        raise ValueError("G console mixes CSV4 and CSV5 rows")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    step, pos, angle, voltage, *compensation = zip(*rows)
    time = [(value - 1) * .020 for value in step]
    signals = ([value * 1000 / 65536 for value in pos],
               [math.degrees(value / 65536) for value in angle],
               [value / 1000 for value in voltage])
    labels = ("Cart position (mm)", "Pendulum angle (deg)", "Equivalent applied voltage (V)")
    count = min(len(rows), 500)
    if compensation:
        signals += ([value / 1000 for value in compensation[0]],)
        labels += ("Supplement voltage (V)",)
    figure, axes = plt.subplots(len(signals), 2, figsize=(11, 7 if not compensation else 9),
                               sharex="col", layout="constrained")
    figure.suptitle(f"IP570 closed-loop measurements · {len(rows)} steps at nominal 20 ms")
    for (full, tail), series, label in zip(axes, signals, labels):
        full.plot(time, series, lw=.8)
        tail.plot(time[-count:], series[-count:], lw=.9)
        full.axhline(0, color="0.5", ls="--", lw=.6)
        full.set_ylabel(label)
        for axis in (full, tail):
            axis.grid(axis="y", alpha=.25)
    axes[0, 0].set_title("Full run")
    axes[0, 1].set_title(f"Last {count} steps (independent vertical scales)")
    for axis in axes[-1]:
        axis.set_xlabel("Nominal time from first sample (s)")

    out = args.console.parent / "report"
    out.mkdir(exist_ok=True)
    for extension in ("png", "svg"):
        figure.savefig(out / f"full-motion.{extension}", dpi=240)
    for label, series in zip(labels, signals):
        tail = series[-count:]
        print(f"{label}, last {count}: mean={mean(tail):.5g}, "
              f"peak-to-peak={max(tail)-min(tail):.5g}, centered RMS={pstdev(tail):.5g}")
    print(out.resolve())


if __name__ == "__main__":
    main()
