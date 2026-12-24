"""Requested motion on a 1 ms grid. Angles in degrees, in the order of design.CHANNELS."""
from dataclasses import dataclass
import json
from pathlib import Path
import sys

import numpy as np

import design as dm

HERE = Path(__file__).resolve().parent
MS = 0.001
REST = {"yaw": 0., "right_front": 0., "right_side": 10., "left_front": 0., "left_side": 10.}


@dataclass
class Move:
    name: str
    time: np.ndarray
    path: np.ndarray            # requested angle, (T, 5)
    rate: np.ndarray            # requested speed, deg/s
    knots: dict                 # channel -> [(time, angle)]
    loads: list                 # [(right g, left g)]
    smooth: bool = True         # False for the replayed 10 ms waves


def experiment(path=dm.DATA/"experiment.json"):
    e = json.loads(Path(path).read_text(encoding="utf-8"))
    if e["schema"] != "kibi-upper-body-experiment-1" or list(dm.CHANNELS) != e["channels"]:
        raise ValueError("The experiment and the design disagree about the joints")
    return e


def minimum_jerk(points, t):
    """Rest-to-rest curves between [time, angle] points."""
    x, v = np.full(len(t), float(points[0][1])), np.zeros(len(t))
    for (t0, a), (t1, b) in zip(points, points[1:]):
        if t1 <= t0:
            raise ValueError("Times must increase")
        s = np.clip((t-t0)/(t1-t0), 0, 1)
        inside = t >= t0
        x = np.where(inside, a+(b-a)*(10*s**3-15*s**4+6*s**5), x)
        v = np.where(inside, (b-a)/(t1-t0)*30*s**2*(1-s)**2, v)
    return x, v


def from_points(name, spec):
    t = np.arange(round(spec["end_s"]/MS)+1)*MS
    curves = [minimum_jerk(spec[c], t) for c in dm.CHANNELS]
    return Move(name, t, np.stack([c[0] for c in curves], 1), np.stack([c[1] for c in curves], 1),
                {c: [tuple(p) for p in spec[c]] for c in dm.CHANNELS}, [tuple(l) for l in spec["loads_g"]])


def optimizer():
    """PR 1's own modules. They keep their names, so nothing here may reuse them."""
    folder = str(HERE.parent/"head-turn")
    if folder not in sys.path:
        sys.path.append(folder)
    import motion, search, study
    return study, motion, search


def known_waves():
    """Both PR 1 gestures exactly as that study replays them at zero head delay."""
    study_mod, mv, _ = optimizer()
    study = study_mod.load()
    model = mv.predictor(study)
    return study, {"wave": mv.original(study, model, 0), "double_wave": mv.holdout(study, model, 0)}


def from_wave(name, gesture, study, loads, hold=.4):
    _, mv, _ = optimizer()
    yaw = study.turn*mv.base_yaw(gesture, study.half, 0.)
    arm = gesture.tracks["prediction"]
    t = np.arange(round((gesture.time[-1]+hold)/MS)+1)*MS
    path = np.tile([REST[c] for c in dm.CHANNELS], (len(t), 1)).astype(float)
    path[:, 0], path[:, 2] = np.interp(t, gesture.time, yaw), np.interp(t, gesture.time, arm)
    peaks = [(gesture.time[i], arm[i]) for i in gesture.arm_peaks]
    return Move(name, t, path, np.gradient(path, MS, axis=0), {"right_side": peaks}, loads, smooth=False)


def slowed(move, factor):
    """The same movement and the same size, played slower. Only ever used as a named tradeoff."""
    if factor == 1:
        return move
    t = np.arange(round((len(move.time)-1)*factor)+1)*MS
    stretch = lambda v: np.stack([np.interp(t/factor, move.time, v[:, i]) for i in range(5)], 1)
    knots = {c: [(a*factor, b) for a, b in v] for c, v in move.knots.items()}
    return Move(move.name, t, stretch(move.path), stretch(move.rate)/factor, knots, move.loads, move.smooth)


def eased(move):
    """A replayed wave with the same turning points at the same instants, joined by minimum-jerk curves.

    PR 1's response starts every stroke at full speed. This one spreads each stroke over the time available.
    Its size, its beat and the head motion stay the same.
    """
    side = move.path[:, 2]
    at = [round(t/MS) for t, _ in move.knots["right_side"]]
    points = [(0., side[0])]
    for a, b in zip([0]+at, at+[len(side)-1]):
        if a:                       # from the last peak to the trough before the next one
            low = a+int(side[a:b+1].argmin())
            if low < b-1:
                points.append((move.time[low], side[low]))
        if b in at:
            points.append((move.time[b], side[b]))
    if points[-1][0] < move.time[-1]-.05:
        points.append((min(points[-1][0]+.5, move.time[-1]-.02), side[-1]))
    path, rate = move.path.copy(), move.rate.copy()
    path[:, 2], rate[:, 2] = minimum_jerk(points, move.time)
    return Move(move.name, move.time, path, rate, move.knots, move.loads, move.smooth)


def known(exp=None, waves_as=None):
    """Everything that may be looked at while designing. The reserved gesture is not in here."""
    exp = exp or experiment()
    study, waves = known_waves()
    how, out = waves_as or {}, {}
    for name, spec in exp["gestures"].items():
        loads = [tuple(l) for l in spec["loads_g"]]
        out[name] = from_wave(name, waves[name], study, loads) if name in waves else from_points(name, spec)
        if name in waves and how.get("eased"):
            out[name] = slowed(eased(out[name]), how.get("slower", 1))
    return out


def reserved(exp, permit):
    """The held-back gesture. A permit is the hash of the frozen shortlist, which must exist first."""
    if not permit or len(permit) != 64:
        raise PermissionError("Freeze and hash the shortlist before opening the reserved gesture")
    spec = exp["reserved_gesture"]
    return from_points(spec["name"], spec)
