"""Reproduce the Dec 24 reach study independently of Kibi's actuator choices."""
import csv
import json
from math import cos, dist, hypot, radians, sin
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parents[3]/"reference"/"kibi-25cm"/"whole-body"/"offer"
STUDY = json.loads((DATA / "study.json").read_text())
with (DATA / "landmarks.csv").open() as source:
    POINTS = {name: (int(x), int(y)) for name, x, y in list(csv.reader(source))[1:]}


def segment(start, end):
    return sum(dist(POINTS[start + s], POINTS[end + s]) for s in ("_L", "_R")) / 2


HEIGHT = POINTS["sole_L"][1] - POINTS["crown"][1]
SPAN = POINTS["shoulder_R"][0] - POINTS["shoulder_L"][0]
UPPER, LOWER = segment("shoulder", "elbow"), segment("elbow", "palm")
ARM = UPPER + LOWER


def rotation(axis, degrees):
    """Right-handed rotation with X right, Y forward and Z up."""
    t = radians(degrees)
    c, s = cos(t), sin(t)
    return np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]],
                     "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
                     "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])


def reconstruction(height, angles):
    """21 hypothesized axes. Pelvis fixed. This is a photo check, not the B2 robot."""
    if len(angles) != 21:
        raise ValueError("Expected neck yaw and ten angles per side")
    k = height / HEIGHT
    hip_y = POINTS["hip_L"][1]
    p = {"pelvis": np.zeros(3), "neck": np.array([0, 0, hip_y - POINTS["chin"][1]]) * k}
    p["gaze"] = p["neck"] + rotation("z", angles[0]) @ [0, 100*k, 110*k]
    for side, sign, idx in [("R", 1, 1), ("L", -1, 11)]:
        front, out, twist, flex, yaw, roll, pitch, knee, ankle, tilt = angles[idx:idx+10]
        shoulder = np.array([sign*SPAN/2, 0, hip_y - POINTS["shoulder_L"][1]]) * k
        arm = rotation("x", front) @ rotation("y", -sign*out) @ rotation("z", sign*twist)
        joint = shoulder + arm @ [0, 0, -UPPER*k]
        palm = joint + arm @ rotation("x", flex) @ [0, 0, -LOWER*k]
        hip = np.array([sign*segment_width("hip")/2, 0, 0]) * k
        thigh = rotation("z", yaw) @ rotation("y", roll) @ rotation("x", pitch)
        kneecap = hip + thigh @ [0, 0, -segment("hip", "knee")*k]
        shin = thigh @ rotation("x", -knee)
        foot = kneecap + shin @ [0, 0, -segment("knee", "ankle")*k]
        sole = foot + shin @ rotation("x", ankle) @ rotation("y", tilt) @ [
            0, 0, (POINTS["ankle_L"][1] - POINTS["sole_L"][1])*k]
        for name, point in zip(("shoulder", "elbow", "palm", "hip", "knee", "ankle", "sole"),
                               (shoulder, joint, palm, hip, kneecap, foot, sole)):
            p[side + "_" + name] = point
    return p


def segment_width(name):
    return POINTS[name + "_R"][0] - POINTS[name + "_L"][0]


def links(length, split=UPPER/ARM):
    return length*split, length*(1-split)


def radius(a, b, flex):
    return hypot(a + b*cos(radians(flex)), b*sin(radians(flex)))


def circle(a, b, forward, study=STUDY):
    crank = study["crank"]
    phase = np.deg2rad(np.arange(360))
    y = forward + crank["radius_mm"] * np.cos(phase)
    down = crank["down_mm"] + crank["radius_mm"] * np.sin(phase)
    c = (y*y + down*down - a*a - b*b)/(2*a*b)
    elbow = np.arccos(np.clip(c, -1, 1))
    front = np.degrees(np.arctan2(y, down) - np.arctan2(b*np.sin(elbow), a+b*np.cos(elbow)))
    flex = np.degrees(elbow)
    low, high = study["elbow_deg"]
    start, stop = study["reference_front_deg"]
    valid = (abs(c) <= 1) & (flex >= low) & (flex <= high) & (front >= start) & (front <= stop)
    return y, down, front, flex, valid


def margins(a, b, span, forward, study=STUDY):
    """Exact annulus margins. Positive is spare radial travel, in mm."""
    crank, cup = study["crank"], study["cup"]
    far, near = (radius(a, b, angle) for angle in study["elbow_deg"])
    center = hypot(forward, crank["down_mm"])
    offset = (span - cup["diameter_mm"]) / 2
    return dict(crank_outer=far-center-crank["radius_mm"],
                crank_inner=center-crank["radius_mm"]-near,
                cup_outer=far-hypot(cup["end_mm"], cup["down_mm"], offset),
                cup_inner=hypot(cup["start_mm"], cup["down_mm"], offset)-near)


def cases(height, length, split=UPPER/ARM, study=STUDY):
    for factor in study["arm_factors"]:
        a, b = links(length*factor, split)
        for span in (height*SPAN/HEIGHT, study["microban_span_mm"]):
            for depth in study["crank"]["depths_mm"]:
                radial = margins(a, b, span, depth, study)
                valid = int(circle(a, b, depth, study)[-1].sum())
                yield dict(height_mm=height, arm_mm=a+b, factor=factor, span_mm=span,
                           forward_mm=depth, **radial, samples=valid,
                           both=valid == 360 and min(radial.values()) >= 0)
