"""Full arm and head gestures on a 10 ms grid. Angles are linear between frames."""
from dataclasses import dataclass, replace
import json
import math
import random

import numpy as np

import study as _paths    # puts the shoulder and wave modules on the path
import calibrate


@dataclass(frozen=True)
class Gesture:
    name: str
    time: np.ndarray
    command: np.ndarray
    tracks: dict            # source name -> arm angle
    landmark: float
    pulses: tuple           # (seconds after the landmark, sign)
    recorded_s: float       # anything later is an extrapolated tail
    arm_peaks: tuple        # frames of the predicted peak in each raise


def frame(t):
    i = round(t*100)
    if abs(i/100-t) > 1e-9:
        raise ValueError(f"{t} s is not on the 10 ms motion grid")
    return i


def build(name, trace, model, study, pulses, last_delay_s):
    """The predictor receives commands and the first observed angle. Nothing else."""
    top = max(trace.command)
    if not math.isclose(trace.dt, .01, abs_tol=1e-9) or top != study.target:
        raise ValueError("Expected a 100 Hz gesture that reaches the full commanded raise")
    landmark = trace.time[trace.command.index(top)]+study.spec["policy"]["landmark_after_top_command_s"]
    pulses = tuple((p["after_landmark_s"], p["sign"]) for p in pulses)
    end = landmark+pulses[-1][0]+last_delay_s+study.spec["stress"]["timing_error_s"]+study.half
    count = max(len(trace.time), frame(round(end, 9))+1)
    tail = count-len(trace.time)
    command = trace.command+(trace.command[-1],)*tail
    tracks = {"prediction": np.array(model.predict(command, trace.angle[0])),
              "synthetic": np.array(trace.angle+(trace.angle[-1],)*tail)}
    peaks = arm_peaks(command, tracks["prediction"], model.delay_samples)
    return Gesture(name, np.arange(count)/100, np.array(command), tracks, round(landmark, 9),
                   pulses, trace.time[-1], peaks)


def arm_peaks(command, prediction, lag):
    """The highest predicted frame of every commanded plateau that stands above its neighbours."""
    starts = [0]+[i for i in range(1, len(command)) if command[i] != command[i-1]]
    levels = [command[i] for i in starts]
    ends = starts[1:]+[len(command)]
    found = []
    for i in range(1, len(starts)-1):
        if levels[i] > levels[i-1] and levels[i] > levels[i+1]:
            stop = min(len(prediction), ends[i]+lag+1)
            found.append(starts[i]+int(np.argmax(prediction[starts[i]:stop])))
    return tuple(found)


def base_yaw(gesture, half, shift_s):
    """Unit head motion. Every pulse must rise from zero, reach its peak and return."""
    t = gesture.time
    total = np.zeros(len(t))
    for after, sign in gesture.pulses:
        peak = round(gesture.landmark+after+shift_s, 9)
        for knot in (peak-half, peak, peak+half):
            if not 0 <= frame(round(knot, 9)) < len(t):
                raise ValueError(f"The head turn is clipped at {knot:.3f} s")
        total += sign*np.maximum(0, 1-abs(t-peak)/half)
    return total


def require_full_turn(gesture, yaw, turn):
    """A guard on finished data. Reject any head motion that lost amplitude or its return."""
    signs = [s for _, s in gesture.pulses]
    want = (turn if 1 in signs else 0., -turn if -1 in signs else 0.)
    if (abs(yaw[0]) > 1e-6 or abs(yaw[-1]) > 1e-6
            or abs(yaw.max()-want[0]) > 1e-6 or abs(yaw.min()-want[1]) > 1e-6):
        raise ValueError("Truncated or reduced head turn")


def bump(gesture, centres, amount, half):
    t = gesture.time
    if not amount:
        return np.zeros(len(t))
    return amount*np.max([np.maximum(0, 1-abs(t-c)/half) for c in centres], 0)


def motion(gesture, study, delay_ms, source, timing=0., yaw_error=0., overshoot=None):
    """One replay. The commanded arm motion is never altered."""
    s = study.spec["stress"]
    yaw = (study.turn+yaw_error)*base_yaw(gesture, study.half, delay_ms/1000+timing)
    require_full_turn(gesture, yaw, study.turn+yaw_error)
    arm = gesture.tracks[source]
    if overshoot:
        if source not in s["overshoot_applies_to"]:
            raise ValueError("Overshoot would count the synthetic disturbance twice")
        if overshoot == "arm":
            centres = [gesture.time[i] for i in gesture.arm_peaks]
        else:
            centres = [gesture.landmark+after+delay_ms/1000 for after, _ in gesture.pulses]
        arm = arm+bump(gesture, centres, s["overshoot_deg"], s["overshoot_half_width_s"])
    return arm, yaw


def motion_cases(study):
    """Every combination of timing, yaw and overshoot. Order is part of the record."""
    s = study.spec["stress"]
    cases = []
    for source in ("prediction", "synthetic"):
        for shot in (None, "arm", "head") if source in s["overshoot_applies_to"] else (None,):
            for timing in (0., -s["timing_error_s"], s["timing_error_s"]):
                for yaw in (0., s["yaw_error_deg"], -s["yaw_error_deg"]):
                    cases.append(dict(source=source, timing=timing, yaw_error=yaw, overshoot=shot))
    return cases


def extrapolated(gesture, study, delay_ms, timing=0.):
    """Whether the head still moves after the recorded arm trace ends."""
    end = gesture.landmark+gesture.pulses[-1][0]+delay_ms/1000+timing+study.half
    return end > gesture.recorded_s+1e-9


def peaks(gesture, study, delay_ms):
    """Scheduled delay is a label. This is where each trace actually peaks."""
    heads = [round(gesture.landmark+after+delay_ms/1000, 9) for after, _ in gesture.pulses]
    yaw = study.turn*base_yaw(gesture, study.half, delay_ms/1000)
    result = {}
    for source, arm in gesture.tracks.items():
        i = int(np.argmax(arm))
        head = min(heads, key=lambda h: abs(h-gesture.time[i]))
        near = gesture.time[arm >= arm.max()-0.5]
        result[source] = dict(arm_peak_s=float(gesture.time[i]), arm_peak_deg=float(arm[i]), head_peak_s=head,
                              separation_ms=round(1000*(head-gesture.time[i])),
                              arm_at_head_peak_deg=float(arm[frame(head)]), yaw_at_arm_peak_deg=float(yaw[i]),
                              arm_within_half_deg_s=[float(near[0]), float(near[-1])])
    return result


def original(study, model, last_delay_ms):
    trace = calibrate.read_trace(study.paths["wave_trace"])
    return build("wave", trace, model, study, study.spec["wave_pulses"], last_delay_ms/1000)


def predictor(study):
    return calibrate.fit(calibrate.read_trace(study.paths["calibration_trace"]))


def holdout_trace(spec):
    """Generate the reserved gesture from its frozen description and seed."""
    rng = random.Random(spec["seed"])
    t, level, r = spec["times_s"], spec["commands_deg"], spec["response"]
    def jitter(value):
        return round(100*(value+rng.uniform(-t["jitter"], t["jitter"])))
    steps = [(0, level["start"]), (round(100*t["first_step"]), level["first_step"]),
             (jitter(t["top"]), level["top"]), (jitter(t["reversal"]), rng.randint(*level["reversal"])),
             (jitter(t["second_top"]), level["top"]), (jitter(t["exit"]), level["exit"]),
             (jitter(t["end"]), level["end"])]
    count = round(100*spec["length_s"])+1
    command = [next(v for k, v in reversed(steps) if k <= i) for i in range(count)]
    # Summed delayed responses, written separately from the estimator it will test.
    clean = np.full(count, level["start"]+r["zero_offset_deg"])
    bias = 0.
    for (_, old), (k, new) in zip(steps, steps[1:]):
        side = r["direction_term_deg"]*(1 if new > old else -1)
        n = np.maximum(0, np.arange(count)-k-r["delay_samples"])
        clean += (new+side-old-bias)*(1-(1-r["response_fraction"])**n)
        bias = side
    return steps, command, clean, rng


def holdout(study, model, last_delay_ms):
    """Scored only for a saved shortlist. See evaluate.challenge."""
    spec = study.spec["holdout"]
    steps, command, clean, rng = holdout_trace(spec)
    landmark = steps[2][0]/100+study.spec["policy"]["landmark_after_top_command_s"]
    time = np.arange(len(command))/100
    for d in spec["disturbances"]:
        clean += d["deg"]*np.maximum(0, 1-abs(time-landmark-d["after_landmark_s"])/spec["disturbance_half_width_s"])
    clean += [rng.gauss(0, spec["response"]["noise_sd_deg"]) for _ in command]
    trace = calibrate.Trace(tuple(time.tolist()), tuple(command), tuple(clean.tolist()))
    return build(spec["name"], trace, model, study, spec["head_pulses"], last_delay_ms/1000)
