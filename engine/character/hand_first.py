"""What to print before a whole hand: small parts that answer one question each.

    python engine/character/hand_first.py --out runs/first           print files, checked like every other part of Kibi, and what the finger rig should show
    python engine/character/hand_first.py --card                     only the numbers for the finger rig: which weight should open the finger how far

    socket and peg      does the square peg fit into the forearm, and does the screw hold it? The socket has a flange, so it also holds a hand on a table
    hinge ladder        which hole does a 1.5 mm steel rod press into on this printer, and in which does it turn?
    finger rig          the index with its own piece of the palm, its spring and its string. Clamped upside down, weights on the string open it
    turned hubs         a horn fits on its shaft tooth by tooth. One of these puts the crank where it belongs
    rod stand           two notched posts for a rod of 14 or 10 mm, to pick up from and to put back on

Socket, finger and hubs are cut from the real parts or drawn by the same functions, so they change along with the hand.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import files
import hands
import kit
from hands import D, E, F, I, P, S, SHAFT_Y
from kit import at, box, cyl, join, largest
from mechanism import Hand

PIN = F["pin_mm"]/2
LADDER = (-.05, 0., .05, .1, .15, .2)                           # mm more than the radius of the rod
TURNS = (-9., -6., -3., 3., 6., 9.)                             # deg. The hub of the hand itself is the one with 0
CUT = 6.95                                                      # y where the finger rig is cut out of the palm


def drawn():
    """The right arm as it is drawn, by part name, in the frame of the hand."""
    robot = body.build(["character", "hands=one"])
    top = robot.dims["tip"][1][2]-I["palm_z"]
    return {r.name.removeprefix("right "): at(r.shape, 0, 0, -top) if r.link == "right_forearm" else r.shape for r in body.solids(robot) if r.link.startswith("right_") and r.name.startswith("right ") and (r.module in ("hands",) or r.name == "right forearm")}


def socket(parts):
    """The lower end of the real forearm on a flange with two holes for a clamp or for screws."""
    end = parts["forearm"].intersect(box((-I["socket_block"]-.6, -9, -1), (9, 9, I["socket_deep"]+.6)))
    plate = box((-14, -22, I["socket_deep"]+.5), (14, 22, I["socket_deep"]+4)).cut(*[cyl("z", 2.2, 0, 40, (0, y)) for y in (-16, 16)])
    return largest(join(end, plate))


def peg():
    """The peg of the hands with a grip instead of a hand."""
    return largest(join(hands.peg(-3), box((-7, -7, -9), (7, 7, -2.9))))


def ladder():
    """Holes for the steel rod, each a little wider than the last. A nick marks the end with the tightest."""
    n = len(LADDER)
    body_ = box((0, 0, 0), (7*n+2, 8, 6)).cut(*[cyl("y", PIN+w, -1, 9, (4.5+7*i, 3)) for i, w in enumerate(LADDER)], box((-1, -1, 4.8), (1.2, 9, 7)))
    return kit.solid(body_)


def rig(parts):
    """The index with its part of the palm, a second cheek for its pin, and a foot that hangs over the edge of a table. Used upside down."""
    x1 = P["x"][1]
    palm = join(parts["hand palm"].intersect(box((-7.45, CUT, -99), (x1, hands.EDGE, 1))), box((x1-P["back"]-.05, CUT, -30.4), (x1, hands.EDGE, P["neck_z"])))
    cheek = CUT-.55, CUT-1.75                                   # inside of the index, where the three fingers would be
    wall = join(box((-2.8, cheek[1], P["low"]+1), (x1, cheek[0], -2)), hands.hull(tuple(F["knuckle"]), (F["knuckle"][0], P["low"]+2), 2.6, 2.8, cheek[1], cheek[0]), box((3.8, cheek[1], P["low"]+4), (x1, CUT+.1, -2)))
    foot = join(box((x1-3.2, -20, -7), (x1, hands.EDGE, 3)), box((x1-3.2, -20, 0), (x1+26, hands.EDGE, 3.2))).cut(*[cyl("z", 2.2, -9, 9, (x1+17, y)) for y in (-13, 6)])
    way = cyl("z", 1.3, E["eye"]["index"][2]+1.3, 9, tuple(E["eye"]["index"][:2]))       # the string runs straight to its weight
    steel = [cyl("y", PIN, -99, 99, tuple(F["knuckle"])), cyl("y", PIN, -99, 99, (S["axis_x"], S["rod_z"]))]
    return largest(join(palm, wall, foot).cut(way, *steel))


def hubs():
    """The hub of the spool with its bed for the horn turned."""
    out = []
    for deg in TURNS:
        rows = {}
        hands.spool(lambda name, link, shape, *a, **k: rows.__setitem__(name, shape), SHAFT_Y+D["case"][1], deg)
        out.append((deg, kit.solid(rows["spool hub"])))
    return out


def stand():
    """Two notched posts on one foot. The hand reaches down between them."""
    apart, high = 2*(hands.EDGE+3), 55.
    out = [box((-22, -apart/2-8, 0), (22, apart/2+8, 3))]
    for s in (-1, 1):
        y = sorted((s*apart/2, s*(apart/2+5)))
        post = box((-11, y[0], 0), (11, y[1], high)).cut(cyl("y", 7.4, -99, 99, (0, high+1.5)), cyl("y", 5.3, -99, 99, (0, high-5.5+1.)))
        out.append(post)
    return kit.solid(join(*out))


def everything():
    """(name, material, shape, what it is for) of every part."""
    parts = drawn()
    out = [("socket with flange", "frame", socket(parts), "Clamp it to a table. The hand or the peg goes in from below"), ("peg", "shell", peg(), "Goes into the socket by hand and holds with one M2 x 8 screw"),
           ("hinge ladder", "shell", ladder(), "Push the 1.5 mm rod into each hole. The nick marks the tightest"), ("finger rig", "shell", rig(parts), "Clamp the foot to the edge of a table, the finger points up"),
           *[(n, "shell" if "pad" not in n else "soft", parts[n], "For the finger rig, the same part as in the hand") for n in ("index inner half", "index outer half", "index pad")],
           *[(f"hub turned {deg:+.0f} deg", "frame", s, "Try the plain hub first") for deg, s in hubs()], ("rod stand", "shell", stand(), "Holds a rod of 14 mm in the upper notch, or one of 10 mm")]
    return out


def card():
    """What the finger rig should show, worked out from the springs: (weight on the string in g, angle of the knuckle in deg) for the least and the most friction."""
    out = []
    for rub, words in ((1, "opening"), (-1, "closing")):
        h = Hand()
        q = np.linspace(0, h.close, 16)
        pull = [(float(h.closing(v, "index"))+rub*float(h.rub(v, "index")))/h.arm["index"]*math.exp(rub*h.a["tendon_friction"]*.4)/9.81e-3 for v in q]
        out.append((words, [(round(math.degrees(v)), round(p)) for v, p in zip(q, pull)]))
    return out


def tell():
    print("Weight on the pull string of the finger rig, against the angle of the knuckle:")
    for words, rows in card():
        print(f"  {words}  ", "  ".join(f"{q} deg {g} g" for q, g in rows[::3]))


def one(job):
    name, material, note, mesh, folder = job
    return files.print_one((name, "first", material, "shell", note, *mesh, folder))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"first")
    p.add_argument("--card", action="store_true", help="only what the finger rig should show, without files")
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
    tell()
    if not all(r["ok"] for r in found):
        raise SystemExit("Something does not print. It is named above.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
