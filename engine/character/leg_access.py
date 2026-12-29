"""Can a rod leg be put together? Does every part get to its place, does a straight screwdriver reach every screw when its turn comes, and does every screw hold on to something?

    python engine/character/leg_access.py

The screwdriver and the rules for screws are those of arm_access.py. ORDER is the way to put a leg together, the same as in design/legs/README.md. WAYS has every part that
slides into its place: it is pulled back out on straight lines, and nothing that is there by then may be in the way.
"""
import math
import sys

import manifold3d as m3
import numpy as np

import body                     # noqa: F401, E402  puts the other folders on the path
import arm_access
import fitting
import robot as rb

ORDER = (("hip roll servo", "hip roll tab screws"),                         # the pelvis, on the table
         ("hip roll horn", "hip roll crank", "hip roll horn screws", "hip roll crank ball"),
         ("foot", "ankle roll servo", "ankle roll tab screws"),                                       # the shoe
         ("ankle", "ankle pitch bearings", "ankle roll horn", "ankle roll fork screws"),              # the ankle gets its horn on the table
         ("ankle roll centre screw",),                                                                # and goes onto the shaft. The hole behind is still open
         ("ankle roll ring", "ankle roll bearing", "ankle roll bearing screw"),
         ("shin", "knee servo", "knee tab screws", "ankle pitch servo", "ankle pitch tab screws"),
         ("knee horn", "knee crank", "knee horn screws", "ankle pitch horn", "ankle pitch crank", "ankle pitch horn screws", "ankle pitch rod", "ankle pitch rod bearings", "ankle pitch crank pin", "knee rod", "knee rod bearings", "knee crank pin"),
         ("ankle pitch spacers", "ankle pitch screw", "ankle pitch lever pin"),                       # the shin onto the foot
         ("thigh", "hip pitch servo", "hip pitch tab screws"),
         ("hip pitch bearings", "knee bearings", "hip pitch horn", "hip pitch crank", "hip pitch horn screws", "hip pitch crank ball"),
         ("knee spacers", "knee screw", "knee lever pin"),                                            # the thigh onto the shin
         ("hip yoke", "hip roll bearings", "hip roll lever ball", "hip pitch lever ball", "hip pitch spacers", "hip pitch screw", "hip pitch rod", "hip pitch rod ends"),
         ("hip roll spacers", "hip roll screw", "hip roll rod", "hip roll rod ends"),                 # and the leg onto the pelvis
         ("toe cap", "heel cup", "shoe screws"),
         ("sole pad", "shin shell front", "shin shell front screw", "shin shell back", "shin shell back screw", "thigh shell front", "thigh shell front screw", "thigh shell back", "thigh shell back screw"))
TABLE = {"ankle roll fork screws": (None, ("ankle", "ankle roll horn")),                              # on the table there is nothing else around
         **{f"{j} crank pin": (None, (f"{j} crank", f"{j} rod", f"{j} rod bearings")) for j in ("knee", "ankle pitch")}}         # a crank gets its rod before it goes onto the horn
LINKS = ("hip", "thigh", "knee", "shin", "ankle", "foot")
leg = lambda p: p.link.startswith("right") and any(w in p.link for w in LINKS) or p.name.startswith("right hip roll") or p.name == "pelvis frame"
LEG = dict(body="poised", order=ORDER, table=TABLE, angles=dict(hip_roll=(0,), hip_pitch=(0, -20, 30, 65), knee=(0, -40, -85), ankle_pitch=(0, -20, 43), ankle_roll=(-15, 0, 15)), late=("nothing",), kinds=("screw", "screws", "pin"),
           off=("shell", "shell front", "shell back", "cap", "cup", "pad"), whole=leg, ours=leg, near=leg, also=())


# Groups that are put together on the table first
servo = lambda j: (f"{j} servo", f"{j} tab screws")
cranked = lambda j: (f"{j} horn", f"{j} crank", f"{j} horn screws")
SHOE = ("foot", *servo("ankle roll"))
ANKLE = ("ankle", "ankle pitch bearings", "ankle roll horn", "ankle roll fork screws", "ankle roll centre screw")
SHIN = ("shin", *servo("knee"), *cranked("knee"), "knee crank pin", *servo("ankle pitch"), *cranked("ankle pitch"), "ankle pitch crank pin")
THIGH = ("thigh", "hip pitch bearings", "knee bearings", *servo("hip pitch"), *cranked("hip pitch"), "hip pitch crank ball")
HIP = ("hip yoke", "hip roll bearings", "hip roll lever ball", "hip pitch lever ball")
PELVIS = ("pelvis frame", *servo("hip roll"), *cranked("hip roll"), "hip roll crank ball")
PINS = tuple(f"{j} {w}" for j in ("knee", "ankle pitch", "hip pitch") for w in ("spacers", "screw"))
WHOLE = (*SHOE, *ANKLE, "ankle roll ring", "ankle roll bearing", "ankle roll bearing screw", *SHIN, *THIGH, *HIP, *PINS, "knee rod", "ankle pitch rod", "hip pitch rod", "hip pitch rod ends", "knee lever pin", "ankle pitch lever pin")
SHAFT = 3.4                                                     # mm that the horn has to come off the shaft of its servo
# What moves, what is there by then, and the way out: direction (x outward, y forward, z up) and mm, one after the other. The leg stands straight
WAYS = {"hip roll servo out of the pelvis": (servo("hip roll")[:1], ("pelvis frame",), [((0, -1, 0), 28)]),
        "ankle roll servo out of the shoe": (servo("ankle roll")[:1], ("foot",), [((0, -1, 0), 20.7), ((0, 0, 1), 30)]),
        "ankle off the shaft and out of the shoe": (ANKLE, SHOE, [((0, -1, 0), SHAFT), ((0, 0, 1), 30)]),
        "ring out from behind the ankle": (("ankle roll ring",), (*SHOE, *ANKLE), [((0, 0, 1), 14)]),
        "knee servo out of the shin": (servo("knee")[:1], ("shin", *servo("ankle pitch")), [((-1, 0, 0), 32)]),
        "ankle pitch servo out of the shin": (servo("ankle pitch")[:1], ("shin", *servo("knee")), [((1, 0, 0), 32)]),
        "shin out of the ankle": (SHIN, (*SHOE, *ANKLE, "ankle roll ring", "ankle roll bearing", "ankle roll bearing screw"), [((0, 0, 1), 25)]),
        "hip pitch servo out of the thigh": (servo("hip pitch")[:1], ("thigh",), [((0, -1, 0), 32)]),
        "thigh off the shin": (THIGH, SHIN, [((0, 0, 1), 25)]),
        "hip yoke out of the thigh": (HIP, THIGH, [((0, 0, 1), 20)]),
        "leg off the pelvis": (HIP, PELVIS, [((0, 0, -1), 20)]),
        "front shell off the shin": (("shin shell front",), WHOLE, [((0, 1, 0), 30)]),
        "back shell off the shin": (("shin shell back",), WHOLE, [((0, -1, 0), 40)]),
        "front shell off the thigh": (("thigh shell front",), WHOLE, [((0, 1, 0), 30)]),
        "back shell off the thigh": (("thigh shell back",), WHOLE, [((0, -1, 0), 40)]),
        "toe cap off the shoe": (("toe cap",), WHOLE, [((0, 0, 1), 8), ((0, 1, 0), 40)]),
        "heel cup off the shoe": (("heel cup",), WHOLE, [((0, -1, 0), 30)])}
ROOM = .02                                                      # mm3 that may overlap more than at rest: two faces that lie on each other


def ways(robot=None, rows=None, step=.4):
    """[(way, {what is in the way: (mm3, mm on the way)})] for the right leg."""
    robot = robot or body.build([LEG["body"]])
    rows = {r.name.removeprefix("right "): r for r in rows or fitting.parts(robot, leg)}
    f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **{f"right_{k}": 0. for k in LEG["angles"]}}))
    where = {n: r.placed(f[r.link])[0] for n, r in rows.items()}
    out = []
    for name, (moves, against, legs) in WAYS.items():
        thing = m3.Manifold.batch_boolean([where[n] for n in moves], m3.OpType.Add)
        rest = {n: (thing ^ where[n]).volume() for n in against}
        hits, gone, before = {}, np.zeros(3), 0.
        for way, far in legs:
            for d in np.linspace(0, far, math.ceil(far/step)+1)[1:]:
                now = thing.translate(tuple(map(float, gone+d*np.array(way, float))))
                box = np.array(now.bounding_box()).reshape(2, 3)
                for n in against:
                    b = np.array(where[n].bounding_box()).reshape(2, 3)
                    if (b[0] < box[1]).all() and (b[1] > box[0]).all():
                        v = (now ^ where[n]).volume()-rest[n]
                        if v > max(ROOM, hits.get(n, (0,))[0]):
                            hits[n] = round(v, 2), round(before+float(d), 1)
            gone, before = gone+far*np.array(way, float), before+far
        out.append((name, hits))
    return out


def main():
    bad = False
    for name, hits in ways():
        print(f"{name:40} "+("free" if not hits else "BLOCKED by "+", ".join(f"{n} ({v:.1f} mm3, {d:.1f} mm on the way)" for n, (v, d) in hits.items())))
        bad |= bool(hits)
    print()
    try:
        arm_access.main(LEG)
    except SystemExit as end:
        raise SystemExit(1 if bad else end.code)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
