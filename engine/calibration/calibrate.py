"""Kibi one-axis identification and held-out replay. Offline, no hardware I/O."""
import argparse
import csv
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
from statistics import fmean

import sweep


@dataclass(frozen=True)
class Trace:
    time: tuple
    command: tuple
    angle: tuple

    def __post_init__(self):
        if len(self.time) < 3 or not len(self.time) == len(self.command) == len(self.angle):
            raise ValueError("Need at least three complete synchronized rows")
        for column in (self.time, self.command, self.angle):
            if not all(map(math.isfinite, column)):
                raise ValueError("Non-finite sample")
        if self.time[0] != 0 or self.dt <= 0 or any(
            not math.isclose(t, i*self.dt, rel_tol=0, abs_tol=self.dt*1e-5)
            for i, t in enumerate(self.time)
        ):
            raise ValueError("Need uniform timestamps in seconds starting at zero")
        if any(abs(v) > 180 for col in (self.command, self.angle) for v in col):
            raise ValueError("Expected single-turn shoulder angles in degrees")

    @property
    def dt(self):
        return self.time[1]


def read_trace(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        rows = csv.reader(stream)
        if next(rows, []) != ["time_s", "command_deg", "observed_deg"]:
            raise ValueError("Expected time_s,command_deg,observed_deg")
        values = []
        for row in rows:
            if len(row) != 3:
                raise ValueError(f"Incomplete or extra data at line {rows.line_num}")
            values.append(tuple(map(float, row)))
        if not values:
            raise ValueError("Empty trace")
        return Trace(*zip(*values))


def demands(commands, delay):
    """Command at t[k] drives the interval starting at k + delay."""
    direction = 0
    for k in range(len(commands)-1):
        j = max(0, k-delay)
        if j and commands[j] != commands[j-1]:
            direction = 1 if commands[j] > commands[j-1] else -1
        yield commands[j], direction


@dataclass(frozen=True)
class Model:
    delay_samples: int
    response_fraction: float
    zero_offset_deg: float
    direction_term_deg: float

    def predict(self, commands, initial):
        result = [initial]
        for target, sign in demands(commands, self.delay_samples):
            goal = target + self.zero_offset_deg + sign*self.direction_term_deg
            result.append(result[-1] + self.response_fraction*(goal-result[-1]))
        return result


def rmse(prediction, observed):
    return math.sqrt(fmean((a-b)**2 for a, b in zip(prediction[1:], observed[1:], strict=True)))


def fit(trace, max_delay=8):
    """Estimate one shared slope and a separate intercept per travel direction."""
    if not 0 <= max_delay <= len(trace.time)-8:
        raise ValueError("Insufficient calibration samples for delay search")
    candidates = []
    for delay in range(max_delay+1):
        groups = {-1: [], 1: []}
        for k, (target, direction) in enumerate(demands(trace.command, delay)):
            if direction:
                groups[direction].append((target-trace.angle[k], trace.angle[k+1]-trace.angle[k]))
        if any(len(rows) < 3 for rows in groups.values()):
            continue
        means = {s: tuple(map(fmean, zip(*rows))) for s, rows in groups.items()}
        centered = [(x-means[s][0], y-means[s][1])
                    for s, rows in groups.items() for x, y in rows]
        variance = sum(x*x for x, y in centered)
        if variance < 1e-10:
            continue
        gain = sum(x*y for x, y in centered) / variance
        if not 0 < gain <= 1+1e-10:
            continue
        gain = min(1.0, gain)
        offsets = {s: y/gain-x for s, (x, y) in means.items()}
        candidate = Model(delay, gain, (offsets[1]+offsets[-1])/2, (offsets[1]-offsets[-1])/2)
        error = rmse(candidate.predict(trace.command, trace.angle[0]), trace.angle)
        candidates.append((error, candidate))
    if not candidates:
        raise ValueError("Need varied motion in both directions and a stable response")
    return min(candidates, key=lambda item: item[0])[1]


def margins(trace, angles):
    # Only evaluate a peak in the domain of the original corner calculation.
    peak = max(angles)
    result = {"peak_deg": peak, "at_s": trace.time[angles.index(peak)]}
    if min(angles) < 0 or not 90 <= peak <= 150:
        return {**result, "geometry": "unknown"}
    for edge, overhang in (sweep.TRIAL, sweep.RAISED):
        limit = sweep.angle_at(edge, overhang, sweep.MIN_GAP)
        first = next((t for t, a in zip(trace.time, angles, strict=True) if a > limit), None)
        result[f"edge_{edge}_mm"] = {
            "gap_at_peak_mm": sweep.gap(edge, overhang, peak-sweep.TARGET),
            "first_sample_below_margin_s": first,
        }
    return result


def compare(training, wave, max_delay=8):
    if not math.isclose(training.dt, wave.dt, rel_tol=1e-6):
        raise ValueError("Sample intervals differ")
    if training.command == wave.command:
        raise ValueError("Reserve a different motion for evaluation")
    model = fit(training, max_delay)
    rollout = model.predict(wave.command, wave.angle[0])
    worst = max(range(1, len(rollout)), key=lambda i: abs(rollout[i]-wave.angle[i]))
    return {
        "model": asdict(model), "sample_period_s": wave.dt, "delay_s": wave.dt*model.delay_samples,
        "delay_at_search_limit": model.delay_samples == max_delay,
        "calibration_rmse_deg": rmse(model.predict(training.command, training.angle[0]), training.angle),
        "held_out_rmse_deg": rmse(rollout, wave.angle),
        "instant_command_rmse_deg": rmse(wave.command, wave.angle),
        "worst_error_deg": abs(rollout[worst]-wave.angle[worst]), "worst_at_s": wave.time[worst],
        "predicted": margins(wave, rollout), "observed_input": margins(wave, wave.angle),
        "physical_clearance": "unknown",
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path)
    parser.add_argument("holdout", type=Path)
    parser.add_argument("--max-delay", type=int, default=8, help="Upper search limit in samples")
    args = parser.parse_args()
    paths = (args.calibration, args.holdout)
    try:
        report = compare(*map(read_trace, paths), max_delay=args.max_delay)
        report["input_sha256"] = [hashlib.sha256(p.read_bytes()).hexdigest() for p in paths]
        report["evidence"] = "offline calculation on supplied traces, origin unverified"
        print(json.dumps(report, indent=2, allow_nan=False))
    except (ValueError, OSError, csv.Error) as exc:
        parser.error(str(exc))
