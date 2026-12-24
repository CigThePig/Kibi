"""A separate, unranked Cup Test. Reuse B2's shoulders, PR 3's legs and CAD link masses.

    python research/full-body/offer.py runs/offer

Coordinates are in the shoulder frame, lengths in mm, angles in degrees.
"""
import copy
import csv
import json
from math import acos, asin, atan2, cos, degrees, sin
from pathlib import Path
import sys

import numpy as np

import mass
import robot as rb
from offering import diagram, reference as ref
from offering.reference import STUDY


def solve(a, b, lateral, forward, down):
    """Positive elbow flex, upper arm on the near branch of side rotation.

    Local X points out on either side. Before shoulder pitch the hand is at
    (proj*sin(side), b*sin(flex), -proj*cos(side)). No axial twist or wrist.
    """
    c = (lateral**2 + forward**2 + down**2 - a*a - b*b)/(2*a*b)
    if abs(c) > 1 + 1e-12:
        return None
    flex = acos(max(-1., min(1., c)))
    proj = a + b*cos(flex)
    if proj <= 0 or abs(lateral) > proj:
        return None
    out = asin(lateral/proj)
    front = atan2(forward, down) - atan2(b*sin(flex), proj*cos(out))
    return tuple(map(degrees, (front, out, flex)))


def allowed(robot, angles):
    if angles is None:
        return False
    front, side, elbow = angles
    for name, _ in rb.SIDES:
        for kind, value in (("front", front), ("side", side)):
            low, high = robot.joint(name + "_" + kind).limits
            if not low <= value <= high:
                return False
    return STUDY["elbow_deg"][0] <= elbow <= STUDY["elbow_deg"][1]


def layout(robot, height, length):
    """Reuse B2 axes and limits, shifting shoulder pivots only. No change to PR 3 inputs."""
    r = copy.deepcopy(robot)
    span = height * ref.SPAN / ref.HEIGHT
    for name, sign in rb.SIDES:
        joint = r.joint(name + "_front")
        joint.at = (sign * span/2, 0., 0.)
        r.origin[name + "_carrier"] = r.origin[name + "_arm"] = np.array(joint.at)
    return r, span, ref.links(length)


def cup_screen(robot, span, links, start, grip_span):
    """Sample the entire offer every mm including both endpoints, with mirrored hands."""
    cup = STUDY["cup"]
    targets = range(start, cup["end_mm"]+1)
    angles = [solve(*links, (grip_span-span)/2, y, cup["down_mm"]) for y in targets]
    return dict(valid=sum(allowed(robot, q) for q in angles), samples=len(angles),
                min_side_deg=min((q[1] for q in angles if q), default=None),
                torso_gap_mm=start-cup["diameter_mm"]/2-robot.upper_spec["torso"]["half_depth"])


def ease(t, keys):
    for (ta, va), (tb, vb) in zip(keys, keys[1:]):
        if ta <= t <= tb:
            u = (t-ta)/(tb-ta)
            return va + (vb-va)*u**3*(10-15*u+6*u*u)
    raise ValueError("Time outside gesture")


def gesture(robot, span, links):
    """Requested poses only. Independent forward check in PR 3's actual joint frames."""
    offer, cup, tray = STUDY["offer"], STUDY["cup"], STUDY["cradle"]
    a, b = links
    rate = offer["sample_hz"]
    end = offer["extension_s_fraction"][-1][0]
    for i in range(round(end*rate)+1):
        t = i/rate
        yaw = ease(t, offer["yaw_s_deg"])
        u = ease(t, offer["extension_s_fraction"])
        y = tray["start_mm"] + u*(cup["end_mm"] - tray["start_mm"])
        half = tray["grip_span_mm"]/2
        solution = solve(a, b, half-span/2, y, cup["down_mm"])
        if not allowed(robot, solution) or not (robot.joint("yaw").limits[0] <= yaw <= robot.joint("yaw").limits[1]):
            raise ValueError(f"Unreachable fixture pose at {t}s")
        front, side, flex = solution
        q = rb.rest(robot)
        q["yaw"] = yaw
        for name, _ in rb.SIDES:
            q[name + "_front"] = front
            q[name + "_side"] = side
        frames = rb.frames(robot, q)
        errors = []
        for name, sign in rb.SIDES:
            rot, origin = frames[name + "_arm"]
            elbow = origin + rot @ [0., 0., -a]
            palm = elbow + rot @ rb.rotation((1, 0, 0), flex) @ [0., 0., -b]
            target = [sign*half, y, -cup["down_mm"]]
            errors.append(float(np.linalg.norm(palm-target)))
        if max(errors) > 1e-7:
            raise ValueError("Bilateral FK disagrees with requested grip positions")
        yield dict(time_s=t, yaw_deg=yaw, forward_mm=y, front_deg=front, side_deg=side,
                   elbow_deg=flex, error_mm=max(errors))


def static_offer(robot, table, height, links, pose):
    """Fixed feet, flat surface. Raise upper links on a massless spacer to isolate height.

    Replace the original two straight arms with uniform links, retain both
    shoulder carriers. Cup and cradle share a single center of mass.
    """
    a, b = links
    q = dict(rb.rest(robot), yaw=pose["yaw_deg"])
    for name, _ in rb.SIDES:
        q[name + "_front"] = pose["front_deg"]
        q[name + "_side"] = pose["side_deg"]
    frames = rb.frames(robot, q)
    spec = robot.upper_spec
    floor = frames["right_foot"][1][2]+robot.dims["sole_z"]
    toe = frames["right_foot"][1][1]+robot.dims["foot"]["y"][1]
    lift = np.array([0., 0., height+floor-spec["head"]["height"]-spec["head"]["edge"]])
    weights, centers = [], []

    def add(grams, center):
        weights.append(grams)
        centers.append(center)

    for key, entry in table["links"].items():
        if key in ("left_arm", "right_arm"):
            continue
        rot, pos = frames[key]
        c = pos + rot @ entry["centre_mm"]
        if key in ("head", "torso", "left_carrier", "right_carrier"):
            c += lift
        add(entry["mass_g"], c)
    for name, _ in rb.SIDES:
        rot, pos = frames[name + "_arm"]
        shoulder = pos+lift
        elbow = shoulder + rot @ [0., 0., -a]
        palm = elbow + rot @ rb.rotation((1, 0, 0), pose["elbow_deg"]) @ [0., 0., -b]
        density = STUDY["arm_g_each_including_elbow"]/(a+b)
        add(density*a, (shoulder+elbow)/2)
        add(density*b, (elbow+palm)/2)
    add(STUDY["cradle"]["combined_load_g"], lift + [0., pose["forward_mm"], -STUDY["cup"]["down_mm"]])
    _, forward, z = np.average(centers, axis=0, weights=weights)
    return dict(mass_g=sum(weights), com_height_mm=z-floor, toe_margin_mm=toe-forward,
                tip_deg=degrees(atan2(toe-forward, z-floor)))


def write(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def rounded(value):
    if isinstance(value, dict):
        return {k: rounded(v) for k, v in value.items()}
    if isinstance(value, list):
        return [rounded(v) for v in value]
    if isinstance(value, float):
        return round(value, 4)
    return value


def study(out):
    out.mkdir(parents=True, exist_ok=True)
    legs = [rb.build(key, "SCS0009") for key in rb.LOWER]
    tables = {r.id: mass.table(r) for r in legs}
    control = legs[0]
    spec = control.upper_spec
    stock = spec["arm"]["length"]
    crown = -spec["legs"]["floor"] + spec["head"]["height"] + spec["head"]["edge"]
    cup, tray = STUDY["cup"], STUDY["cradle"]
    depth = STUDY["crank"]["forward_mm"]
    receipt = dict(schema="kibi-offer-result-1", scope=STUDY["scope"], control=dict(height_mm=crown, straight_arm_mm=stock,
                   span_mm=2*control.joint("right_front").at[0], side_min_deg=control.joint("right_side").limits[0]),
                   reference=[], proposals=[])
    stresses = []
    for height in STUDY["heights_mm"]:
        span = height*ref.SPAN/ref.HEIGHT
        for family, length, split in [("photo", height*ref.ARM/ref.HEIGHT, ref.UPPER/ref.ARM),
                                      ("fixed110", STUDY["fixed_arm_mm"], ref.UPPER/ref.ARM),
                                      ("short", stock*height/crown, .5)]:
            links = ref.links(length, split)
            rows = list(ref.cases(height, length, split))
            stresses.extend(dict(family=family, **r) for r in rows)
            *_, valid = ref.circle(*links, depth)
            receipt["reference"].append(dict(height_mm=height, family=family, arm_mm=length,
                span_mm=span, crank_samples=int(valid.sum()), both=sum(bool(r["both"]) for r in rows),
                cases=len(rows), **ref.margins(*links, span, depth)))
    write(out/"sensitivity.csv", stresses)
    for height in STUDY["compare_mm"]:
        for family, length in [("fixed", STUDY["fixed_arm_mm"]), ("photo", height*ref.ARM/ref.HEIGHT)]:
            r, span, links = layout(control, height, length)
            bare = cup_screen(r, span, links, cup["start_mm"], cup["diameter_mm"])
            # Match the cradle start and account for the 7 mm arm capsule next to each wall.
            padded = cup_screen(r, span, links, tray["start_mm"], cup["diameter_mm"]+2*spec["arm"]["radius"])
            fixture = cup_screen(r, span, links, tray["start_mm"], tray["grip_span_mm"])
            poses = list(gesture(r, span, links))
            path = f"offer-{height}-{family}.csv"
            write(out/path, poses)
            hold = next(p for p in poses if p["forward_mm"] == cup["end_mm"])
            loads = {}
            for base in legs:
                lifted, _, _ = layout(base, height, length)
                loads[base.id] = static_offer(lifted, tables[base.id], height, links, hold)
            y, down, front, flex, valid = ref.circle(*links, depth)
            samples = sum(allowed(r, (f, 0, e)) and bool(ok) for f, e, ok in zip(front, flex, valid))
            receipt["proposals"].append(dict(height_mm=height, family=family, span_mm=span, arm_mm=length,
                bare=bare, padded=padded, cradle=fixture, crank_samples=samples, requested=path, at_full_extension=loads))
            if height == 350 and family == "fixed":
                (out/"grips.svg").write_text(diagram.plan(spec, span, links, cup, tray, solve), encoding="utf-8")
            if height == 350 and family == "photo":
                write(out/"crank350.csv", [dict(phase_deg=i, forward_mm=y[i], down_mm=down[i],
                      shoulder_deg=front[i], elbow_deg=flex[i]) for i in range(360)])
    result = rounded(receipt)
    (out/"screen.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    return result


if __name__ == "__main__":
    report = study(Path(sys.argv[1]))
    for p in report["proposals"]:
        print(p["height_mm"], p["arm_mm"], "mm. Cradle samples", p["cradle"]["valid"],
              "of", p["cradle"]["samples"], "Direct samples", p["padded"]["valid"], "of", p["padded"]["samples"])
