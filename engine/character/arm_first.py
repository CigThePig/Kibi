"""What to print before a whole arm: small parts that answer one question each, and what they should show.

    python engine/character/arm_first.py --out runs/arm-first       print files, checked like every other part of Kibi
    python engine/character/arm_first.py --card                     only the numbers: which weight on which lever should do what

    seat ladder         in which hole does a small ball bearing sit firmly, and through which does an M3 screw go?
    gear stand          the bevel pair of shoulder and elbow without a motor: a crank on one gear, a lever for weights on the other
    crank and lever     go into the gear stand together with the real pinion, the real ring gear, two bearings and one spring
    arm flange          stands in for the pitch servo. The real yoke screws onto it, so an arm can be tested at the edge of a table
    dummy roll servo    fills the place of the roll servo and holds the shoulder still, so the elbow can be tested alone
    weight peg          goes into the socket for the hand, with a hole for a weight every 10 mm

Gears, bearings, screws and springs are those of the arm, drawn by the same functions, so the test parts change along with it.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import itertools
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys

import cadquery as cq
import manifold3d as m3
import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import arm_study
import files
import geared
import hands
import kit
from geared import B, CHEEK, G, HORN, PIN, SEAT, STEEL, W
from kit import at, box, cyl, join, largest, placed, ring

LADDER = (-.05, 0., .05, .1)                                    # mm more than the radius of a bearing or screw
LEVER = 50.                                                     # mm from the axis to the hole for the weight
FLOOR = -HORN-3.3                                               # upper side of the floor of the gear stand: the crank's flange lies on it, on three rings of paper of 0.1 mm
END = 5.2                                                       # where the sleeve on the axle ends, as in the forearm
PEG = (20, 30, 40, 50, 60)


def ladder():
    """Seats for both bearings and holes for the M3 screw. A nick marks the tightest."""
    n = len(LADDER)
    block = box((0, 0, 0), (12*n+2, 30, 5))
    cuts = [box((-1, -1, 4), (1.5, 31, 6))]
    for i, w in enumerate(LADDER):
        x = 7.5+12*i
        cuts += [cyl("z", W["bearing"]["outer"]+w, 2., 9, (x, 7)), cyl("z", 3.6, -1, 9, (x, 7)), cyl("z", B["outer"]+w, 2.5, 9, (x, 17.5)), cyl("z", 2.2, -1, 9, (x, 17.5)), cyl("z", PIN+w, -1, 9, (x, 25.5))]
    return kit.solid(block.cut(*cuts))


def on_lever(s, turned=0.):
    """From the frame of a ring gear to the gear stand: its axis lies along x, and with turned=0 its middle tooth touches the pinion below."""
    k = math.radians(turned)
    return placed(s, (0, 0, 0), x=(0, math.sin(k), -math.cos(k)), z=(1, 0, 0))


def stand():
    """Two cheeks for the axle of the lever over a floor with a hole for the crank. The foot goes on a table with a clamp."""
    a0 = -SEAT-CHEEK-.3
    floor = box((a0-2.7, -17, FLOOR-4), (16, 17, FLOOR))
    foot = box((16, -17, FLOOR-4), (52, 17, FLOOR)).cut(*[cyl("z", 2.2, FLOOR-9, FLOOR+1, (44, y)) for y in (-10, 10)])
    near = join(cyl("x", 6, a0-2.7, a0), box((a0-2.7, -6, FLOOR-1), (a0, 6, 0)))
    b0, b1 = END+.3, END+3.                                     # the other cheek comes from the side, because the pinion is below it
    far = join(cyl("x", 4.8, b0, b1), box((b0, -17, -4.8), (b1, 0, 4.8)), box((b0, -17, FLOOR-1), (b1+4, -11.2, 4.8)))
    rib = kit.extrude([(-17, FLOOR-1), (-11.2, FLOOR-1), (-11.2, -4)], "x", b0, b1)
    # A scale around the crank: a line every 10 deg, a longer one every 30.
    marks = [box((17 if k % 30 else 15.8, -.3, FLOOR-.5), (18.6, .3, FLOOR+1)).rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), k) for k in range(-40, 41, 10)]
    body_ = join(floor, foot, near, far, rib).cut(cyl("x", PIN+.05, -40, 40), cyl("z", 4.15, FLOOR-9, FLOOR+1), *marks,
                                                 cyl("x", B["inner_ring"]+1.9, END-.01, END+.3))
    return largest(join(body_, *[ring("x", B["inner_ring"], PIN+.05, *x) for x in ((a0-.1, a0+.3), (END, END+.4))]))


def crank():
    """Carries the pinion the way the horn of a servo does. The square below takes the handle."""
    flange = cyl("z", 9.2, -HORN-3, -HORN)
    shaft = join(cyl("z", 3.95, FLOOR-4.4, -HORN-2.9), box((-2.7, -2.7, FLOOR-10), (2.7, 2.7, FLOOR-4)))
    screws = [cyl("z", .85, -HORN-3.5, 0, p) for p in geared.spots()]
    return kit.solid(join(flange, shaft).cut(*screws, cyl("z", 1.25, FLOOR-11, -HORN-4)))


def handle():
    """Turns the crank. Its long end is a pointer over the edge of the floor, and has holes for a weight of its own."""
    z = FLOOR-11.4
    grip = join(cyl("z", 7, z, z+5), box((0, -4, z), (LEVER+4, 4, z+5)), cyl("z", 4, z, z+5, (LEVER+4, 0)))
    return kit.solid(grip.cut(box((-2.8, -2.8, z+1.2), (2.8, 2.8, z+9)), cyl("z", 1.6, z-1, z+2), cyl("z", 1.2, z-1, z+9, (LEVER, 0))))


def lever():
    """The sleeve of the forearm with an arm for weights: the same seats, the same plate for the ring gear, the same room for the spring."""
    p = -SEAT-CHEEK
    c = geared.C
    sleeve = join(cyl("x", 4.6, p, END), cyl("x", 10.8, p, -SEAT), cyl("x", 4.6, p, -geared.NEAR))
    arm = join(box((p, -5, 2), (-SEAT, 5, LEVER)), box((p, -5, 11.4), (-SEAT+3, 5, LEVER)), cyl("x", 5, p, -SEAT+3, (0, LEVER)))
    cuts = [cyl("x", 2.4, p-1, END+1), cyl("x", B["outer"], p-1, p+B["wide"]), cyl("x", B["outer"], END-B["wide"], END+1), cyl("x", 1.2, -30, 9, (0, LEVER)), cyl("x", 1.2, -30, 9, (0, LEVER/2)),
            *[on_lever(h) for h in geared.ring_screws()[1]], ring("x", c["mean"]/2+c["wire"]/2+.4, 4.6, -c["to"]-.5, 9)]
    return largest(join(sleeve, arm).cut(*cuts))


def flange(A):
    """A plate with the four holes of a servo horn. In the frame of the yoke, which screws onto it from the outer side."""
    P, x = A.A, -A.reach
    disc = cyl("x", 9.3, x-6, x-.02)
    plate = box((x-10, -16, -14), (x-6, 16, 16))
    foot = box((x-46, -16, 12), (x-6, 16, 16)).cut(*[cyl("z", 2.2, 0, 30, (x-36, y)) for y in (-9, 9)])
    ribs = [kit.extrude([(x-10, 12), (x-10, -8), (x-30, 12)], "y", y, y+3) for y in (-16, 13)]
    holes = [cyl("x", .8, x-6, x+1, p) for p in P.holes()]
    return kit.solid(join(disc, plate, foot, *ribs).cut(*holes, cyl("x", 1.3, x-20, x+1)))


def dummy(A):
    """The case of the roll servo with its horn and its gear in one piece. The teeth hold the shoulder where they are put together."""
    horn = placed(A.A.horn(), (0, 0, -HORN-(A.A.face-A.A.mid)), x=(0, 0, 1), z=(0, 1, 0))
    shape = join(A.roll(geared.bare(A.A)), at(horn, 0, A.a, 0), at(geared.pinion(geared.phase(90, "shoulder")), 0, A.a, 0))
    whole = join(shape, cyl("z", 3.2, -HORN-2, -HORN+G["pinion_base"], (0, A.a)), *[at(cyl("z", .9, -HORN-1, -HORN+3.3, p), 0, A.a, 0) for p in geared.spots()])
    return largest(whole)


def peg():
    """The peg of the hands with a flat lever across, instead of a hand."""
    low, end = -4., PEG[-1]+4
    bar = join(cyl("z", 7.5, low, -.1), box((0, -4, low), (end, 4, -.1)), cyl("z", 4, low, -.1, (end, 0)))
    return largest(join(hands.peg(-3), bar).cut(*[cyl("z", 1.2, low-1, 1, (x, 0)) for x in PEG if x > 8]))


def everything():
    """(name, material, shape, what it is for) of every part to print."""
    A = geared.Arm()
    return [("seat ladder", "frame", ladder(), "Push a bearing into each seat, tightest first. The nick marks the tightest"), ("gear stand", "frame", stand(), "Clamp its foot to a table. The crank comes from above, the lever goes between the cheeks"),
            ("gear crank", "frame", crank(), "The pinion of the arm screws onto it with 4 headless M2 x 4"), ("gear handle", "frame", handle(), "Goes onto the square under the floor and holds with one M2.5 or M3 screw. Its tip points at the scale"),
            ("gear lever", "frame", lever(), f"The ring gear of the arm screws onto it. The outer hole is {LEVER:g} mm from the axis"),             ("arm flange", "frame", flange(A), "Stands in for the pitch servo, at the edge of a table"), ("dummy roll servo", "frame", dummy(A), "Holds the shoulder still while the elbow is tested. Leave the roll servo in its box"),
            ("weight peg", "frame", peg(), "Goes into the socket for the hand with one M2 x 8"),
            ("pinion", "gear", geared.pinion(geared.phase(180, "elbow")), "The same part as in shoulder and elbow"), ("ring gear", "gear", geared.ring_gear(), "The same part as in shoulder and elbow")]


def built():
    """The gear stand put together, with what is bought: (name, shape, printed)."""
    p, c = -SEAT-CHEEK, geared.C
    axle = join(cyl("x", PIN-.02, END+3.2-25, END+3.2), cyl("x", 2.85, END+3.2, END+4.85))
    rows = [("gear stand", stand(), True), ("gear crank", crank(), True), ("gear handle", handle(), True), ("gear lever", lever(), True), ("pinion", geared.pinion(geared.phase(180, "elbow")+geared.G["ring_at"]["elbow"]*-1*G["teeth"]/360), True), ("ring gear", on_lever(geared.ring_gear()), True),
            ("three rings of paper", ring("z", 7.4, 4.3, FLOOR+.01, FLOOR+.29), False), ("bearings", cq.Compound.makeCompound([geared.ball_bearing("x", p, B), geared.ball_bearing("x", END-B["wide"], B)]), False), ("axle", axle, False),
            ("ring screws", cq.Compound.makeCompound([on_lever(s) for s in geared.ring_screws()[0]]), False)]
    return rows


def clashes(rows):
    """Every pair of parts that shares more than a crumb of space. The two gears may touch along their teeth."""
    solids = []
    for name, shape, _ in rows:
        v, f = kit.mesh(shape)
        solids.append((name, m3.Manifold(m3.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))))
    out = []
    for (a, p), (b, q) in itertools.combinations(solids, 2):
        shared = (p ^ q).volume()
        if shared > (.6 if {a, b} == {"pinion", "ring gear"} else .05):
            out.append((a, b, round(shared, 2)))
    return out


def held():
    """The same for the flange behind the real yoke and the dummy inside the real upper arm."""
    robot = body.build(["articulate"])
    A = geared.Arm()
    real = {s.name.removeprefix("right "): s.shape for s in body.solids(robot) if s.name in ("right shoulder yoke", "right upper arm inner half", "right upper arm outer half", "right shoulder ring gear")}
    turn = lambda s: s.rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), 0)
    rows = [("arm flange", flange(A), True), ("dummy roll servo", dummy(A), True), *((n, turn(s), True) for n, s in real.items())]
    return [c for c in clashes(rows) if {"arm flange", "dummy roll servo"} & {*c[:2]} and "shoulder ring gear" not in c[:2]]


def card():
    """What the test parts should show, worked out with the numbers of the study."""
    low, mid, high = arm_study.RANGES["gear_play_mm"]
    r = geared.BEVEL.mean
    play = [math.degrees(v/r) for v in (low, mid, high)]
    g = lambda torque, arm: torque/9.81/arm*1e3                 # g on a lever of so many mm for so many mN.m
    s = {k: geared.spring(k) for k in ("shoulder", "elbow")}
    limit = json.loads((arm_study.HOME/"study.json").read_text(encoding="utf-8"))["torque_limit_with_petg_gears_mNm"]["shoulder"]        # the elbow has the same pair
    return dict(play_deg=[round(v, 1) for v in play], play_at_lever_mm=[round(math.radians(v)*LEVER, 1) for v in play], petg_limit_mNm=round(limit), petg_limit_g=round(g(limit, LEVER)), spring_g={k: [round(g(v["zero"], LEVER), 1), round(g(v["zero"]+v["rate"]*90, LEVER), 1)] for k, v in s.items()},
                wrist_g=[(x, round(g(arm_study.LIMIT["turn"], x))) for x in PEG if x > 8])


def tell():
    c = card()
    print(f"Gear stand: with the crank held, the end of the lever may move by {c['play_at_lever_mm'][1]:g} mm ({c['play_at_lever_mm'][0]:g} to {c['play_at_lever_mm'][2]:g} mm, which is {c['play_deg'][0]:g} to {c['play_deg'][2]:g} deg).")
    print(f"  With the spring in place it should not move at all under its own weight. The spring lifts {c['spring_g']['elbow'][0]:g} g there at 0 deg and {c['spring_g']['elbow'][1]:g} g at 90 deg.")
    print(f"  PETG gears are good for {c['petg_limit_mNm']:g} mN.m, which is {c['petg_limit_g']:g} g on the outer hole. Stop there.")
    print("Weight peg: the wrist servo may give its limit, no more, at", ", ".join(f"{g} g on {x} mm" for x, g in c["wrist_g"]))


def one(job):
    name, material, note, mesh, folder = job
    return files.print_one((name, "first", material, "shell", note, *mesh, folder))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"arm-first")
    p.add_argument("--card", action="store_true", help="only what the parts should show, without files")
    a = p.parse_args(argv)
    if a.card:
        return tell()
    rows = everything()
    (a.out/"first").mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        found = list(crew.map(one, [(n, m, note, kit.mesh(s), str(a.out)) for n, m, s, note in rows]))
    for r in found:
        print("ok     " if r["ok"] else "PROBLEM", f"{r['part']:20} {r['material']:8} {r['grams']:5.1f} g  {' x '.join(map(str, r['size_mm']))} mm", [k for k, v in r["checks"].items() if not v] or "", r["thin_share"])
    with (a.out/"first.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["file", "part", "material", "grams", "size_mm", "checked", "note"])
        for r in found:
            w.writerow([r["file"], r["part"], r["material"], r["grams"], " x ".join(map(str, r["size_mm"])), "yes" if r["ok"] else "PROBLEM", r["note"]])
    odd = clashes(built())+held()
    for x in odd:
        print("PROBLEM", f"{x[0]} and {x[1]} share {x[2]:g} mm3")
    tell()
    if odd or not all(r["ok"] for r in found):
        raise SystemExit("Something does not print or does not fit. It is named above.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
