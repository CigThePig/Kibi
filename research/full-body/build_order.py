"""Can the two-servo legs be put together? Every step slides solids home along a straight path past everything already fitted."""
import cadquery as cq

import cad
import clearances
import robot as rb
from upper import sd
import fit                      # research/upper-body: slide

S = "right "
# (what to do, parts, offset the parts start from in mm, or None for work on the bench)
STEPS = [
    ("Start with the pelvis", ["pelvis"], None),
    ("Slide the waist servo in from the front and fix both tabs", ["waist servo"], (0, 32, 0)),
    ("Two M1.6 screws through its tabs", ["pelvis tab screws"], (0, 14, 0)),
    ("Lay both servo leads along the back of the pelvis", ["pelvis leads"], None),
    ("Slide the squat servo in from the right", ["squat servo"], (42, 0, 0)),
    ("Close it with the keeper and two M1.6 screws", ["squat servo keeper"], (30, 0, 0)),
    ("Keeper screws", ["keeper screws"], (24, 0, 0)),
    ("Press both 2 mm rod pins into the pelvis and the keeper", ["pelvis rod pins"], None),
    ("Trim the squat horn and push it onto the spline", ["squat horn"], (12, 0, 0)),
    ("Raise the one-piece thighs over the horn", ["thighs"], (0, "along", -22)),
    ("Three horn screws from the right", ["squat horn screws"], (24, 0, 0)),
    ("Push the left hip pin through the thigh into the pelvis", ["hip idler pin"], (-14, 0, 0)),
    ("Inner knee plates, from below because the cross bar is in the way sideways", ["right inner knee plate"], (0, 0, -24)),
    ("Inner knee plate, left", ["left inner knee plate"], (0, 0, -24)),
    ("Shins from below. Count the teeth so both knees sit at the same angle", ["right shin"], (0, 0, -14)),
    ("Left shin", ["left shin"], (0, 0, -14)),
    ("Outer knee plates with their pins", ["right outer knee plate", "right knee pins"], (12, 0, 0)),
    ("Outer knee plate, left", ["left outer knee plate", "left knee pins"], (-12, 0, 0)),
    ("Feet, from below", ["right foot"], (0, 0, -14)),
    ("Left foot", ["left foot"], (0, 0, -14)),
    ("Foot pins", ["right foot pins"], (14, 0, 0)),
    ("Foot pins, left", ["left foot pins"], (-14, 0, 0)),
    ("Upper and lower rods onto their pins", ["right upper rod", "right lower rod"], (10, 0, 0)),
    ("Rods, left", ["left upper rod", "left lower rod"], (-10, 0, 0)),
]
TOP = [
    ("Bolt the waist yoke under the torso shell with four countersunk M2 screws", ["waist yoke", "yoke bolts"], None),
    ("Trim the waist horn and push it onto the spline", ["waist horn"], None),
    ("Raise the legs into the yoke", "legs", (0, 0, -24)),
    ("Three horn screws from the front", ["waist horn screws"], (0, 24, 0)),
    ("Push the 3 mm waist pin through the yoke into the pelvis from behind", ["waist idler pin"], (0, -16, 0)),
]
# Parts that meet by design. Values are the largest shared volume in mm3 the reason explains.
MEET = {"knee pins": "pressed into the plates", "foot pins": "pressed into the foot", "idler pin": "runs in its hole", "rod pins": "pressed into the pelvis", "screws": "threads", "bolts": "threads"}


def guide():
    """The assembly order as a page for the workbench."""
    out = ["# Assembly order, two-servo legs", "", "Every numbered step was checked by sliding the drawn parts home past everything already fitted. *Bench* marks steps that were not checked that way. Drivers reach every screw. Nothing has been built.", ""]
    for title, steps in (("Legs", STEPS), ("Onto the torso", TOP)):
        out += [f"## {title}", ""]+[f"{i}. {text}. {'*Bench.*' if start is None else ''}".rstrip() for i, (text, _, start) in enumerate(steps, 1)]+[""]
    out += ["## Glue and friction fits to test first", "", "- Every pin hole is drawn at the size of its pin, 2.0 or 3.0 mm. Printed holes usually come out tight. Leave the pressed ones tight and ream the moving ones until they turn freely. The extra clearance is what the first test measures.", "- Each trimmed horn sits in a printed recess and is held by three screws. Its strength there has not been tested.", "- The four yoke bolts pass through the torso shell of the unchanged upper body. Those four holes are the only change to the upper body. They miss its screws, and the battery sits 2.8 mm above them.", ""]
    return "\n".join(out)


def solids(robot):
    rows = [r for r in cad.everything(robot) if r.group == "lower"]
    return dict(zip([r.name for r in rows], clearances.posed(robot, rows, rb.rest(robot))))


def travel(robot, start):
    """An offset given as (0, 'along', d) runs along the tilted thigh."""
    if start[1] != "along":
        return start
    down = rb.rotation((1, 0, 0), robot.dims["flex"])@[0, 0, 1]
    return tuple(float(v)*start[2] for v in down)


def blocked(moving, fixed, start):
    hit = fit.slide(moving, fixed, [start, (0, 0, 0)], step=.7, contacts={})
    return hit


def check(robot):
    """Every step in order. The torso shell is left out, so the last steps only cover the lower body itself."""
    placed = solids(robot)
    log, fitted = [], []
    unknown = {n for _, names, _ in STEPS+TOP if names != "legs" for n in names}-set(placed)
    if unknown:
        raise ValueError(f"The build order names missing parts: {', '.join(sorted(unknown))}")
    for text, names, start in STEPS:
        group = [(n, placed[n]) for n in names]
        hit = blocked(group, fitted, travel(robot, start)) if start else None
        log.append(dict(step=text, parts=names, checked=start is not None, blocked=hit))
        fitted += group
    legs = fitted
    over = []
    for text, names, start in TOP:
        if names == "legs":
            # The horn sits on the servo, so it rises with the legs.
            hit = blocked(legs+[("waist horn", placed["waist horn"])], [x for x in over if x[0] != "waist horn"], start)
            names = ["legs"]
        else:
            group = [(n, placed[n]) for n in names]
            hit = blocked(group, legs+over, start) if start else None
            over += group
        log.append(dict(step=text, parts=names, checked=start is not None, blocked=hit))
    left = set(placed)-{n for r in log for n in r["parts"]}
    return dict(steps=log, never_fitted=sorted(left), ok=not left and all(r["blocked"] is None for r in log))


def tools(robot, length=60.):
    """A straight 1.6 mm driver must reach every screw with the legs assembled."""
    placed = solids(robot)
    out = []
    ends = {"squat horn screws": ("x", 1), "waist horn screws": ("y", 1), "keeper screws": ("x", 1), "pelvis tab screws": ("y", 1)}
    for name, (axis, sign) in ends.items():
        for s in placed[name].Solids():
            b = s.BoundingBox()
            c = s.Center().toTuple()
            k = "xyz".index(axis)
            tip = [b.xmax, b.ymax, b.zmax][k]
            lo, hi = tip+.1, tip+length
            shaft = sd.cyl(axis, .8, lo, hi, tuple(v for i, v in enumerate(c) if i != k))
            late = name in ("pelvis tab screws",)       # turned before the yoke goes on
            hit = [n for n, q in placed.items() if n != name and not (late and "waist" in n and "servo" not in n) and fit.common(shaft, q) > .05]
            out.append(dict(screw=name, at=[round(v, 1) for v in c], blocked_by=hit))
    return out


# Where parts move when the picture is taken apart, in mm, written for the right side. The first match counts.
APART = {
    "L2": [("yoke bolts", (0, 0, 16)), ("waist yoke", (0, 0, -4)), ("waist horn screws", (0, 52, -14)), ("waist horn", (0, 38, -14)), ("waist idler pin", (0, -34, -14)),
           ("pelvis tab screws", (0, 60, -34)), ("waist servo", (0, 30, -34)), ("keeper screws", (108, 0, -44)), ("squat servo keeper", (88, 0, -44)), ("squat servo", (50, 0, -48)),
           ("pelvis rod pins", (0, -26, -34)), ("pelvis", (0, 0, -34)), ("hip idler pin", (-34, 0, -50)), ("squat horn screws", (52, 0, -66)), ("squat horn", (36, 0, -66)), ("thighs", (0, 0, -66)),
           ("inner knee plate", (-4, 0, -84)), ("knee pins", (62, 0, -78)), ("outer knee plate", (22, 0, -78)), ("upper rod", (42, 0, -66)), ("lower rod", (42, 0, -96)), ("shin", (6, 0, -100)), ("foot pins", (40, 0, -122)), ("foot", (6, 0, -122))],
    "L10": [("pelvis bolts", (0, 0, 16)), ("pelvis cap screws", (0, 0, -40)), ("pelvis cap", (0, 0, -26)), ("hip roll servo", (0, 34, -12)), ("pelvis", (0, 0, 0)), ("hip leads", (0, -10, -6)),
            ("hip roll horn screws", (14, -40, -46)), ("hip roll horn", (14, 22, -46)), ("hip pitch horn", (48, 0, -46)), ("hip block", (14, 0, -46)),
            ("thigh tab screws", (76, 0, -72)), ("hip pitch servo", (54, 0, -72)), ("knee servo", (54, 0, -72)), ("thigh idler pins", (-6, 0, -72)), ("thigh", (14, 0, -72)),
            ("shin plate screws", (104, 0, -100)), ("knee horn screws", (96, 0, -100)), ("knee horn", (62, 0, -100)), ("shin plate", (80, 0, -100)), ("ankle pitch servo", (48, 0, -100)), ("shin idler pin", (-6, 0, -100)), ("shin", (14, 0, -100)),
            ("ankle pitch horn", (48, 0, -122)), ("ankle roll horn screws", (14, -30, -122)), ("ankle roll horn", (14, 18, -122)), ("ankle block", (14, 0, -122)), ("toe cap screws", (14, 34, -112)), ("toe cap", (14, 34, -126)), ("ankle roll servo", (14, 18, -138)), ("foot", (14, 0, -146))]}
LIFT = {"L2": 122., "L10": 146.}


def apart(robot, row):
    """Offset of one solid in the exploded view. The upper body stays whole."""
    if row.group != "lower":
        return (0., 0., 0.)
    for word, (x, y, z) in APART[robot.lower]:
        if word in row.name:
            return (-x if row.name.startswith("left ") else x, y, z)
    raise ValueError(f"{row.name} has no place in the exploded view")


if __name__ == "__main__":
    r = rb.build("L2")
    c = check(r)
    for row in c["steps"]:
        print("ok " if row["blocked"] is None else "HIT", "" if row["checked"] else "(bench)", row["step"], row["blocked"] or "")
    print("never fitted", c["never_fitted"])
    for row in tools(r):
        print(row)
