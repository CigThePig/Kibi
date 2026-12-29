"""What to print before a whole leg: small parts that answer one question each, and what they should show.

    python engine/character/leg_first.py --out runs/leg-first       print files, checked like every other part of Kibi
    python engine/character/leg_first.py --card                     only the numbers: which weight should do what

    seat ladder      in which hole does each ball bearing sit firmly, and through which do the screws go?
    ball holder      two of them, with the real ball, the real rod and the real plastic ends between them: what does a ball link hold, and how much play has it?
    knee clamp       takes the place of the hip servo in the real thigh and goes on the edge of a table, so the real knee can be tried with one servo

Balls, bearings, screws and the frames they go into are those of the leg, drawn by the same functions, so the test parts change along with it.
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
from PIL import Image, ImageDraw

import body                     # noqa: F401, E402  puts the other folders on the path
import bay
import files
import kit
from kit import at, box, cyl, extrude, join, placed
from legplan import D, Plan
import rodleg

LADDER = (-.03, .02, .07, .12)                                  # mm more than the radius of what goes in. The second is the one in the leg
HOOK = 34.                                                      # mm from the ball to the hole for a cord
TABLE = 40.                                                     # mm from the leg to the edge of the table
SERVO = "STS3032"


def ladder():
    """Seats for both bearings and holes for the M3 screw, the thread of the ball and the self-tapping M2 screws. A nick marks the tightest."""
    n, b, p = len(LADDER), D["bearing"], D["pivot"]
    block = box((0, 0, 0), (12*n+2, 37, 5))
    cuts = [box((-1, -1, 4), (1.5, 38, 6))]
    for i, w in enumerate(LADDER):
        x = 7.5+12*i
        cuts += [cyl("z", b["outer"]+w, 2., 9, (x, 6.5)), cyl("z", 3.2, -1, 9, (x, 6.5)), cyl("z", p["outer"]+w, 2., 9, (x, 17)), cyl("z", 2.2, -1, 9, (x, 17)),
                 cyl("z", 1.58+w, -1, 9, (x, 25)), cyl("z", D["ball"]["stud"]+.08+w, -1, 9, (x-2.5, 32)), cyl("z", .83+w, -1, 9, (x+2.5, 32))]
    return kit.solid(block.cut(*cuts))


def holder():
    """The plate of a crank with its ball, and a hole for a cord or a clamp 34 mm further on. The ball is at 0, and its thread goes down."""
    b, k = D["ball"], D["crank"]
    face = -b["stand"]
    plate = join(rodleg.bar("z", (0, 0), k["tip"]+.6, (14, 0), 6., face-k["plate"], face), box((14, -6, face-k["plate"]), (HOOK, 6, face+3.)), cyl("z", 6., face-k["plate"], face+3., (HOOK, 0)))
    return kit.solid(plate.cut(*rodleg.stud_cuts("z", 1, 0., (0, 0), k["plate"]), cyl("z", 3., -20, 20, (HOOK, 0))))


def in_thigh(H):
    """Where the hip servo stands in the thigh, as in rodleg.thigh()."""
    p = D["hip_pitch"]
    return lambda v: placed(v, (p["lane"], -(p["face"]-H.face+H.mid), p["height"]), x=(0, -1, 0))


def clamp():
    """The case of the hip servo with its tabs, and an arm to a plate that lies on the table. In the frame of the thigh."""
    H, p = bay.Bay(SERVO), D["hip_pitch"]
    case = in_thigh(H)(H.servo())
    case = case.intersect(box((-99, H.face-p["face"]-H.deep, -99), (99, 99, 99)))       # without the shaft, which looks backward
    x, z = p["lane"], p["height"]
    z0, z1 = z-H.far+.3, z+H.near-.3
    y = case.BoundingBox().ymax
    plate = box((x-20, TABLE, z1-5), (x+20, TABLE+42, z1))
    lip = box((x-20, TABLE, z1-14), (x+20, TABLE+4, z1))        # lies against the edge of the table, so the leg hangs in front of it
    arm = box((x-H.half+.2, y-3, z0), (x+H.half-.2, TABLE+.1, z1))
    return kit.solid(join(case, arm, lip, plate).cut(*[cyl("z", 2.2, -99, 99, (x+s, TABLE+30)) for s in (-13, 13)]))


def everything():
    """(name, material, shape, what it is for) of every part to print."""
    return [("seat ladder", "frame", ladder(), "Push a bearing into each seat, tightest first. The nick marks the tightest"),
            ("ball holder", "frame", holder(), "Print two. Each takes one ball with its nut. Hang one from a hook, and a bag of water from the other"),
            ("knee clamp", "frame", clamp(), "Slides into the thigh in place of the hip servo, with the same four M2 x 8 screws. Its plate goes on a table with a clamp")]


WANTED = ("right thigh", "right shin", "right knee crank", "right knee rod", "right knee rod bearings", "right knee horn", "right knee horn screws", "right knee crank pin", "right knee lever pin", "right knee servo", "right knee tab screws",
          "right knee bearings", "right knee spacers", "right knee screw")


def rig(knee=-12.):
    """The knee on its clamp at one angle: (name, mesh, colour), in the frame of the thigh."""
    import arm_pictures as ap
    d = ap.Drawn("poised")
    pose = {f"{s}_{j}": 0. for s in ("right", "left") for j in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")}
    pose["right_knee"] = knee
    R, p = d.frames(pose)["right_thigh"]
    rows = [(n, l, ((m[0]-p)@np.asarray(R), m[1]), c) for n, l, m, c in d.at(pose) if n in WANTED]
    return rows+[("knee clamp", "", kit.mesh(clamp()), "#8fa3ad")]


def solid_of(mesh):
    return m3.Manifold(m3.Mesh(np.asarray(mesh[0], np.float32), np.asarray(mesh[1], np.uint32)))


def clashes():
    """Every pair of the clamp and a real part that shares more than a crumb, over the whole travel of the knee. Then the pull test put together."""
    out = {}
    for knee in (0., -20., -40., -60., -85.):
        rows = rig(knee)
        mine = solid_of(rows[-1][2])
        for n, _, m, _ in rows[:-1]:
            shared = (mine ^ solid_of(m)).volume()
            if shared > .05:
                out[n] = max(out.get(n, 0.), round(shared, 2))
    odd = [("knee clamp", n, v) for n, v in out.items()]
    for (a, p), (b, q) in itertools.combinations([(n, solid_of(kit.mesh(s))) for n, s in pulled()], 2):
        shared = (p ^ q).volume()
        if shared > .05 and not {"rod ends", "balls"} == {a, b}:        # the plastic end is drawn snapped over its ball
            odd.append((a, b, round(shared, 2)))
    return odd


def pulled():
    """The pull test: a holder above, a rod with two ends, a holder below. The rod is the one of the hip."""
    robot = body.build(["poised"])
    b, row = D["ball"], robot.dims["rods"]["right_hip_roll"]
    import rods
    long = rods.Rod(row).length
    up = lambda s: placed(s, (0, 0, 0), x=(0, 0, 1), z=(0, 1, 0))
    low = lambda s: placed(s, (0, 0, -long), x=(0, 0, -1), z=(0, 1, 0))
    stud = rodleg.stud("z", 1, 0., (0, 0), D["crank"]["plate"])
    parts = {p.name: p for p in body.solids(robot)}
    rod, ends = parts["right hip roll rod"].shape, parts["right hip roll rod ends"].shape
    flip = lambda s: at(s, 0, 0, -long)                         # the rod's own z runs from one ball to the other, and its x sideways to the balls
    turn = lambda s: flip(s).rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), _towards(robot))
    return [("upper holder", up(holder())), ("lower holder", low(holder())), ("balls", cq.Compound.makeCompound([up(stud), low(stud)])), ("rod", turn(rod)), ("rod ends", turn(ends))]


def _towards(robot):
    """How far the drawn rod has to turn about itself until the bores of its ends look along y, where the balls of the holders are."""
    parts = {p.name: p for p in body.solids(robot)}
    v = np.asarray(parts["right hip roll rod ends"].mesh[0])
    flat = v[np.abs(v[:, 2]-v[:, 2].min()) < 7][:, :2]
    _, axes = np.linalg.eigh(np.cov(flat.T))
    thin = axes[:, 0]                                           # an end is less deep along its bore than across
    return 90-math.degrees(math.atan2(thin[1], thin[0]))


def card():
    """What the test parts should show, worked out with the numbers of the study."""
    import leg_study
    import leg_tune
    row = leg_study.written()["rods"]
    pull = json.loads(leg_tune.KEPT.read_text(encoding="utf-8"))["strength"]["rods"]["hip_roll"]["rod_n"]       # in a landing with twice the weight
    g, long = 9.81, Plan().half
    kg = lambda n: round(n/g, 1)
    knee = [abs(row["loads"][k]["right_knee"]["joint"])/g/long for k in ("single", "landing")]
    return dict(ball=dict(standing_kg=kg(pull/2), landing_kg=kg(pull), limit_kg=kg(row["rods"]["hip_pitch"]["force_n"]), aim_kg=kg(3*pull)),
                knee=dict(arm_mm=round(long, 1), one_foot_kg=round(knee[0], 2), landing_kg=round(knee[1], 2)),
                play=dict(deg=[round(v, 2) for v in row["play"]["knee"]], mm=[round(math.radians(v)*long, 1) for v in row["play"]["knee"]]))


def tell():
    c = card()
    b, k, p = c["ball"], c["knee"], c["play"]
    print(f"Ball link: the hip pulls {b['standing_kg']:g} kg on it while Kibi stands on one foot, {b['landing_kg']:g} kg when the weight comes down twice as hard, and a servo at its limit {b['limit_kg']:g} kg. It has enough to spare from {b['aim_kg']:g} kg on.")
    print(f"Knee: with the shin level, {k['one_foot_kg']:g} kg on the screw of the ankle, {k['arm_mm']:g} mm from the knee, is what the knee holds while Kibi stands on one foot. {k['landing_kg']:g} kg is a hard landing. Stop there.")
    print(f"Play: with the servo holding, that screw may move by {p['mm'][0]:g} mm in all. {p['mm'][1]:g} mm is the worst the simulation was tried with.")


def one(job):
    name, material, note, mesh, folder = job
    return files.print_one((name, "first", material, "shell", note, *mesh, folder))


def pictures(out, crew):
    """The parts to print, and the two set-ups."""
    import arm_pictures as ap
    import picture as pic
    colour = ap.COLOURS
    hues = {"upper holder": "#8fa3ad", "lower holder": "#8fa3ad", "balls": colour["metal"], "rod": colour["metal"], "rod ends": colour["gear"]}
    pull = [(n, "", tuple(np.asarray(v) for v in kit.mesh(s)), hues[n]) for n, s in pulled()]
    level = rig(-80.)
    say = {"knee clamp": "Clamp, on the edge\nof a table", "right thigh": "The real thigh", "right shin": "The real shin", "right knee servo": "The only servo", "right knee rod": "The real rod"}
    told = [i for i, r in enumerate(level) if r[0] in say]
    pieces = [(n, tuple(np.asarray(v) for v in kit.mesh(s))) for n, _, s, _ in everything()]
    jobs = [ap.job([("", "", m, "#8fa3ad")], pic.look(35, 28), (480, 380)) for _, m in pieces]
    jobs += [ap.job(pull, pic.look(62, 8), (620, 760), wanted=range(len(pull))), ap.job(level, pic.look(-58, 14), (900, 760), wanted=told)]
    found = crew(ap.shot, jobs)
    page = Image.new("RGB", (2340, 60+380+90+60+760+60), pic.PAPER)
    d = ImageDraw.Draw(page)
    for i, (n, m) in enumerate(pieces):
        x = 200+i*690
        page.paste(found[i][0], (x, 60))
        size = np.ptp(m[0], axis=0)
        ap.text(d, (x+240, 32), n[0].upper()+n[1:], 26, True, "mm")
        ap.text(d, (x+240, 60+380+24), " x ".join(f"{v:.0f}" for v in size)+" mm"+(", print two" if n == "ball holder" else ""), 22, anchor="mm")
    y = 60+380+90
    ap.text(d, (520, y+30), "What does a ball link hold?", 28, True, "mm"), ap.text(d, (1650, y+30), "One knee with one servo", 28, True, "mm")
    a, b = found[-2:]
    page.paste(a[0], (210, y+60)), page.paste(b[0], (1200, y+60))
    words = {"upper holder": "Holder,\nhangs from a hook", "rod ends": "Bought ends,\nsnapped on", "lower holder": "Holder with\na bag of water"}
    ap.named(page, [(words[pull[i][0]], (q[0]+210, q[1]+y+60)) for i, q in enumerate(a[2]) if q and pull[i][0] in words], 260, 780, y+60, y+820)
    ap.named(page, [(say[level[i][0]], (q[0]+1200, q[1]+y+60)) for i, q in zip(told, b[2]) if q], 1190, 2110, y+60, y+820)
    ap.write(page, "first", out)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"leg-first")
    p.add_argument("--card", action="store_true", help="only what the parts should show, without files")
    a = p.parse_args(argv)
    if a.card:
        return tell()
    (a.out/"first").mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        found = list(crew.map(one, [(n, m, note, kit.mesh(s), str(a.out)) for n, m, s, note in everything()]))
    for r in found:
        print("ok     " if r["ok"] else "PROBLEM", f"{r['part']:14} {r['material']:8} {r['grams']:5.1f} g  {' x '.join(map(str, r['size_mm']))} mm", [k for k, v in r["checks"].items() if not v] or "", r["thin_share"])
    with (a.out/"first.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["file", "part", "material", "grams", "size_mm", "checked", "note"])
        for r in found:
            w.writerow([r["file"], r["part"], r["material"], r["grams"], " x ".join(map(str, r["size_mm"])), "yes" if r["ok"] else "PROBLEM", r["note"]])
    odd = clashes()
    for x in odd:
        print("PROBLEM", f"{x[0]} and {x[1]} share {x[2]:g} mm3")
    tell()
    if odd or not all(r["ok"] for r in found):
        raise SystemExit("Something does not print or does not fit. It is named above.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
