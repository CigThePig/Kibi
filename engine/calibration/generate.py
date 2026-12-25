"""Synthetic data only. Sum delayed step responses, independent of Kibi's estimator."""
import csv
from pathlib import Path
from math import sin

ROOT = Path(__file__).resolve().parents[2] / "reference/kibi-25cm/calibration"


def fixture(name, changes, length, *, pulse=0):
    # Each tuple is a sample index, requested angle and assumed directional bias.
    start = changes[0][1] + 0.6
    with (ROOT / name).open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["time_s", "command_deg", "observed_deg"])
        for i in range(length):
            command = next(v for k, v, b in reversed(changes) if k <= i)
            angle = start
            for (_, old, a), (k, new, b) in zip(changes, changes[1:]):
                angle += (new+b-old-a) * (1 - 0.65**max(0, i-k-3))
            # A brief unmodelled displacement in the held-out trial only.
            angle += pulse * max(0, 1-abs(i-44)/3)
            writer.writerow([f"{i/100:.2f}", command, f"{angle+0.008*sin(i*1.7):.7f}"])


if __name__ == "__main__":
    fixture("calibration.csv", [(0, 90, 0), (6, 112, -0.25), (24, 94, 0.25),
            (45, 119, -0.25), (65, 95, 0.25), (87, 98, -0.25)], 104)
    fixture("wave.csv", [(0, 94, 0), (5, 103, -0.25), (16, 120, -0.25),
            (50, 108, 0.25), (68, 118, -0.25), (85, 96, 0.25)], 106, pulse=2.3)
