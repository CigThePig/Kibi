"""The pictures in design/legs/pictures, all made from the drawn parts and from what the simulations worked out.

    python engine/character/leg_pictures.py               every picture, in about six minutes
    python engine/character/leg_pictures.py hip knee      only these: compare, hip, knee, ankle, range, moves, failures, first
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw

import body                     # noqa: F401, E402  puts the other folders on the path
import arm_pictures as ap
from arm_pictures import COLOURS, CONCEPT, Drawn, SOFT, bracket, grid, halved, job, named, scale_of, shot, write
import bench
import hand_pictures as hp
from hand_pictures import text
import leg_leads
import leg_moves
import leg_report
import leg_study
import leg_tune
import picture as pic
import score

HERE = body.ROOT/"design"/"legs"/"pictures"
OLD, NEW = "articulate", "poised"
LEG = ("hip", "thigh", "shin", "knee", "ankle", "foot")
ZERO = {f"{s}_{j}": 0. for s in ("right", "left") for j in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")}
PATH = "#c4303a"


def of_leg(rows, side="right"):
    return [r for r in rows if r[1].startswith(side) and any(w in r[1] for w in LEG)]


def ground(rows):
    return min(m[0][:, 2].min() for _, l, m, _ in rows if l.endswith("foot"))


# --- side by side -----------------------------------------------------------------------

def compare(out, crew):
    """Kibi on the old legs, on the new ones and in the concept art, from three sides, then the legs alone."""
    old, new = Drawn(OLD), Drawn(NEW)
    sizes = {k: leg_study.written()[n]["size"] for k, n in ((OLD, "forks"), (NEW, "rods"))}
    w, h, k = 460, 820, 2.
    views = (("from the front", pic.look(0, 0)), ("from its left", pic.look(-90, 0)), ("from the corner", pic.look(35, 8)))
    jobs = []
    for d in (old, new):
        rows = d.at()
        low = ground(rows)
        jobs += [job(rows, v, (w, h), k, (0, 0, low+190), paper=SOFT if d is new else pic.PAPER) for _, v in views]
    big, tall, broad = 4.6, 1000, 560
    for d in (old, new):
        rows = [r for r in d.at() if any(x in r[1] for x in LEG) or r[0] == "pelvis frame" or "hip" in r[0]]
        low = ground(rows)
        jobs += [job(rows, v, (broad, tall), big, (0, 0, low+tall/2/big-6), paper=SOFT if d is new else pic.PAPER) for v in (pic.look(0, 0), pic.look(-90, 0))]
    found = crew(shot, jobs)
    page = Image.new("RGB", (4*(broad+10)+50, 60+2*(h+20)+90+tall+130), pic.PAPER)
    d = ImageDraw.Draw(page)
    sheet = Image.open(body.ROOT/"design"/CONCEPT["file"]).convert("RGB")
    f = k/CONCEPT["px_per_mm"]
    for i, title in enumerate(("Old legs", "New legs")):
        for c in range(3):
            page.paste(found[3*i+c][0], (170+c*(w+10), 60+i*(h+20)))
        text(d, (150, 60+i*(h+20)+h/2), f"{title}\n{(OLD, NEW)[i]}", 26, True, "rm")
    for c, (name, _) in enumerate(views):
        text(d, (170+c*(w+10)+w/2, 32), name.capitalize(), 24, True, "mm")
    x = 170+3*(w+10)+30
    for (box, name), y in zip((((28, 28, 392, 872), "Concept art"), ((465, 28, 802, 872), "")), (60, 60+h+20)):
        part = sheet.crop(box)
        part = part.resize((round(part.size[0]*f), round(part.size[1]*f)), Image.LANCZOS)
        floor = y+h/2+190*k
        page.paste(part, (x, round(floor-(860-box[1])*f)))
        if name:
            text(d, (x+part.size[0]/2, 32), name, 24, True, "mm")
    y = 60+2*(h+20)+80
    for i, (title, b) in enumerate((("Old legs, front", OLD), ("Old legs, side", OLD), ("New legs, front", NEW), ("New legs, side", NEW))):
        x, s = 30+i*(broad+10), sizes[b]
        im = found[6+i][0]
        page.paste(im, (x, y))
        text(d, (x+broad/2, y-26), title, 26, True, "mm")
        if i % 2 == 0:
            half = s["hips_across_mm"]*big/2
            bracket(d, (x+broad/2-half, y+38), (x+broad/2+half, y+38), f"{s['hips_across_mm']:.0f} mm across the hips", 0)
            text(d, (x+broad/2, y+tall+26), f"hip {s['hip_wide_mm']:.0f} mm, knee {s['knee_wide_mm']:.0f} mm, shin {s['shin_wide_mm']:.0f} mm wide", 22, anchor="mm")
        else:
            text(d, (x+broad/2, y+tall+26), f"{s['leg_deep_mm']:.0f} mm front to back", 22, anchor="mm")
    pic.bar(page, scale_of(big), 20, (40, page.size[1]-18), 22)
    text(d, (260, page.size[1]-28), "Bar for the lower row. The upper rows and the concept art have one scale of their own: Kibi is 350 mm tall in all of them.", 22, anchor="lm")
    write(page, "compare", out)


# --- one joint at a time -----------------------------------------------------------------------

S3 = "(STS3032, own encoder)"
# How far each part is pulled out, in mm along x (outward), y (forward) and z (up), and its label.
HIP = {
    "pelvis frame": ((0, 0, 62), "Pelvis: bolts to the chest\nwith the screws of the old one"), "hip roll servo": ((0, 40, 40), f"Servo for sideways\n{S3}"), "hip roll tab screws": ((0, 40, 40), None),
    "hip roll horn": ((0, -28, 34), None), "hip roll crank": ((0, -44, 34), "Crank on its horn"), "hip roll horn screws": ((0, -62, 34), None), "hip roll crank ball": ((0, -44, 34), None),
    "hip roll rod": ((-30, -56, 22), None), "hip roll rod ends": ((-30, -56, 22), "Rod with two ball links"),
    "hip yoke": ((0, 0, 0), "Yoke: joins both hip axes,\n9 mm one above the other"), "hip roll bearings": ((0, -34, 0), "2 ball bearings, 5 x 8 mm"), "hip roll lever ball": ((0, 0, 0), None), "hip pitch lever ball": ((0, 0, 0), None),
    "hip roll screw": ((0, -92, 0), "The axis: one M3 x 30 screw"), "hip roll spacers": ((0, -62, 0), None),
    "hip pitch screw": ((58, 0, 0), "Second axis, the same way"), "hip pitch spacers": ((40, 0, 0), None), "hip pitch bearings": ((22, 0, -30), "2 ball bearings"),
    "thigh": ((0, 0, -44), "Thigh frame with both stops"), "hip pitch servo": ((0, 46, -52), f"Servo for forward\n{S3}"), "hip pitch tab screws": ((0, 46, -52), None),
    "hip pitch horn": ((0, -24, -52), None), "hip pitch crank": ((0, -38, -52), "Crank"), "hip pitch horn screws": ((0, -54, -52), None), "hip pitch crank ball": ((0, -38, -52), None),
    "hip pitch rod": ((26, -44, -26), None), "hip pitch rod ends": ((26, -44, -26), "Rod with two ball links"),
    "thigh shell front": ((0, 92, -52), "Covers"), "thigh shell back": ((0, -92, -58), None),
}
KNEE = {
    "thigh": ((0, 0, 34), "Thigh"), "knee lever pin": ((0, 0, 34), None), "knee bearings": ((-34, 0, 12), "2 ball bearings, 5 x 8 mm"), "knee spacers": ((46, 0, 0), None), "knee screw": ((70, 0, 0), "The knee: one M3 x 25 screw"),
    "shin": ((0, 0, 0), "Shin frame, with the stops\nof the knee"), "knee servo": ((44, 14, -30), f"Knee servo\n{S3}"), "knee tab screws": ((44, 40, -30), None), "knee horn": ((-20, 6, -8), None),
    "knee crank": ((-34, 6, -8), "Crank"), "knee horn screws": ((-52, 6, -8), None), "knee crank pin": ((-34, 6, -8), None), "knee rod": ((-74, 10, 4), "Printed rod with a small\nball bearing at each end"), "knee rod bearings": ((-92, 10, 4), None),
    "ankle pitch servo": ((0, -46, -30), "Ankle servo, back to back\nwith the knee servo"), "ankle pitch tab screws": ((0, -66, -30), None),
    "shin shell front": ((0, 70, -34), "Covers"), "shin shell back": ((0, -92, -44), None),
}
ANKLE = {
    "shin": ((0, 0, 40), "Shin"), "ankle pitch screw": ((56, 0, 14), "One M3 x 25 screw"), "ankle pitch spacers": ((36, 0, 14), None), "ankle pitch bearings": ((-30, 0, 14), "2 ball bearings, 5 x 8 mm"),
    "ankle pitch horn": ((10, 0, 40), None), "ankle pitch crank": ((24, 0, 40), "Crank of the ankle servo"), "ankle pitch horn screws": ((40, 0, 40), None), "ankle pitch crank pin": ((24, 0, 40), None),
    "ankle pitch rod": ((60, -20, 26), "Printed rod with two\nsmall ball bearings"), "ankle pitch rod bearings": ((78, -20, 26), None),
    "ankle": ((0, 0, 0), "Ankle: carries the shin\non its two ears"), "ankle pitch lever pin": ((0, 0, 0), None), "ankle roll horn": ((0, 26, -4), None), "ankle roll fork screws": ((0, -20, -2), None), "ankle roll centre screw": ((0, -22, -2), None),
    "ankle roll ring": ((0, -31, -8), "Ring, goes in last"),
    "ankle roll bearing": ((0, -40, -8), "Plain bearing behind"), "ankle roll bearing screw": ((0, -58, -8), None), "ankle roll servo": ((0, 26, -26), "Servo for sideways,\nflat in the shoe"), "ankle roll tab screws": ((0, 26, -10), None),
    "foot": ((0, 0, -46), "Foot frame"), "sole pad": ((0, 0, -60), "Soft pad, can be changed"), "toe cap": ((0, 50, -36), "Covers"), "heel cup": ((0, -56, -44), None), "shoe screws": ((0, 0, -76), None),
}
JOINTS = {
    "hip": dict(table=HIP, title="Hip: sideways and forward", view=pic.look(142, 12), near=("hip", "thigh", "pelvis"), at="right_hip", centre=(0, 0, 12), whole=("screw", "rod", "servo", "horn"),
                cuts=[("Cut along the sideways axis, seen from outside", (1, 0, 0), .0, (0, 0, 10), {"pelvis frame": "Pelvis, with an arm in front\nof the yoke and one behind", "hip roll bearings": "Ball bearing", "hip roll screw": "M3 screw", "hip yoke": "Yoke", "hip roll servo": "Servo", "thigh": "Thigh"}),
                      ("Cut along the forward axis, seen from the front", (0, 1, 0), 0., (0, 0, -8), {"hip pitch bearings": "Ball bearing", "hip pitch screw": "M3 screw", "hip yoke": "Yoke", "thigh": "Thigh", "pelvis frame": "Pelvis"})],
                path="Weight:  chest  >  pelvis  >  M3 screw  >  ball bearings  >  yoke  >  M3 screw  >  ball bearings  >  thigh\nTurning force:  servo  >  crank  >  rod  >  ball on the yoke. The servos carry none of the weight."),
    "knee": dict(table=KNEE, title="Knee: one hinge, with its servo in the shin", view=pic.look(-42, 12), near=("knee", "thigh", "shin", "ankle pitch"), at="right_shin", centre=(0, 0, -14), whole=("screw", "servo"),
                 cuts=[("Cut along the knee axis, seen from the front", (0, 1, 0), 0., (0, 0, -14), {"thigh": "Thigh", "knee bearings": "Ball bearing", "knee screw": "M3 screw", "shin": "Shin, both ears", "ankle pitch servo": "Ankle servo"}),
                       ("Cut along the rod, seen from the middle of the body", (-1, 0, 0), None, (0, 2, -14), {"knee rod": "Rod", "knee rod bearings": "Ball bearing, 3 x 6 mm", "knee crank pin": "Pin of the crank", "knee lever pin": "Pin of the thigh", "knee crank": "Crank", "shin": "Shin"})],
                 path="Weight:  thigh  >  ball bearings  >  M3 screw  >  both ears of the shin\nTurning force:  knee servo in the shin  >  crank  >  rod  >  pin on the thigh, in front of the knee"),
    "ankle": dict(table=ANKLE, title="Ankle and foot", view=pic.look(128, 12), near=("ankle", "shin", "foot", "toe", "heel", "shoe", "sole"), at="right_ankle", centre=(0, 8, 4), whole=("screw", "servo", "horn"),
                  cuts=[("Cut along the forward axis, seen from the front", (0, 1, 0), 0., (0, 0, 4), {"shin": "Shin, both ears", "ankle pitch bearings": "Ball bearing", "ankle pitch screw": "M3 screw", "ankle": "Ankle", "foot": "Foot"}),
                        ("Cut along the sideways axis, seen from outside", (1, 0, 0), .0, (0, 10, 4), {"ankle roll servo": "Servo, flat in the shoe", "ankle roll bearing": "Plain bearing", "ankle": "Ankle", "foot": "Foot", "toe cap": "Toe cap"})],
                  path="Weight:  shin  >  M3 screw  >  ball bearings  >  ankle  >  horn of the servo in front, plain bearing behind  >  foot  >  floor\nTurning force, forward:  ankle servo in the shin  >  crank  >  rod  >  pin behind the heel. Sideways: straight from the servo in the shoe"),
}


def one_joint(name, out, crew):
    """A joint pulled apart, and two cuts through it when it is together."""
    j = JOINTS[name]
    new = Drawn(NEW)
    rows = new.at(ZERO)
    o = new.frames(ZERO)[j["at"]][1]
    rows = [(n.removeprefix("right "), l, (m[0]-o, m[1]), c) for n, l, m, c in rows if n.startswith("right ") or n == "pelvis frame"]
    table = j["table"]
    apart = [(n, l, (m[0]+table[n][0], m[1]), c) for n, l, m, c in rows if n in table]
    missing = set(table)-{r[0] for r in apart}
    if missing:
        raise ValueError(f"No such parts in the leg: {', '.join(sorted(missing))}")
    told = [i for i, r in enumerate(apart) if table[r[0]][1]]
    close = [r for r in rows if any(w in r[0] for w in j["near"]) and "arm" not in r[0]]
    low, wide = 700, 1000
    jobs = [job(apart, j["view"], (1000, 1200), wanted=told)]
    for title, normal, offset, middle, marked in j["cuts"]:
        if offset is None:                                      # through the middle of a part, for a cut along the knee rod
            v = next(m[0] for n, _, m, _ in close if n == "knee rod")
            offset = -float((v[:, 0].min()+v[:, 0].max())/2)
        n = np.array(normal, float)
        half = halved(close, normal, offset, j["whole"] if name != "knee" or normal[1] else ("servo",))
        up = np.array([0, 0, 1.])
        jobs.append(job(half, pic.look(right=np.cross(up, n), up=up), (wide, low), 9.5, middle, wanted=[next(i for i, r in enumerate(half) if r[0] == m) for m in marked]))
    found = crew(shot, jobs)
    page = Image.new("RGB", (1900, 90+1200+2*(60+low)+130), pic.PAPER)
    d = ImageDraw.Draw(page)
    text(d, (950, 42), j["title"], 34, True, "mm")
    page.paste(found[0][0], (450, 90))
    marks = []
    for i, q in zip(told, found[0][2]):
        if q is None:
            raise ValueError(f"{apart[i][0]} is hidden in the picture of the {name}")
        marks.append((table[apart[i][0]][1], (q[0]+450, q[1]+90)))
    named(page, marks, 480, 1420, 80, 90+1200)
    pic.bar(page, scale_of(found[0][1]), 20, (40, 90+1200-10), 24)
    y = 90+1200
    for (title, _, _, _, marked), (im, s, inner, _) in zip(j["cuts"], found[1:]):
        text(d, (950, y+30), title, 28, True, "mm")
        page.paste(im, (450, y+60))
        lines = []
        for m, q in zip(marked, inner):
            if q is None:
                raise ValueError(f"{m} is hidden in a cut through the {name}")
            lines.append((marked[m], (q[0]+450, q[1]+y+60)))
        named(page, lines, 440, 1460, y+60, y+60+low, 25)
        pic.bar(page, scale_of(s), 5, (40, y+60+low-10), 24)
        y += 60+low
    text(d, (950, y+65), j["path"], 24, anchor="mm")
    write(page, name, out)


def hip(out, crew):
    one_joint("hip", out, crew)


def knee(out, crew):
    one_joint("knee", out, crew)


def ankle(out, crew):
    one_joint("ankle", out, crew)


# --- range ----------------------------------------------------------------------------------------

def ranges(out, crew):
    """The right leg at both ends of every joint, and what ends it."""
    new = Drawn(NEW)
    side, front, k = pic.look(90, 0), pic.look(0, 0), 2.45
    tiles = []
    for j, word, view, low, high in (("hip_pitch", "Hip", side, "back", "forward"), ("knee", "Knee", side, "bent", "straight"), ("ankle_pitch", "Ankle", side, "toes down", "toes up"),
                                     ("hip_roll", "Hip", front, "outward", "inward"), ("ankle_roll", "Ankle", front, "outer edge up", "inner edge up")):
        lo, hi = new.robot.joint(f"right_{j}").limits
        for v, way in ((lo, low), (hi, high)):
            now = dict(ZERO, **{f"right_{j}": v})
            rows = [r for r in new.at(now) if r[1].startswith("right") and any(w in r[1] for w in LEG) or r[0] == "pelvis frame" or r[0].startswith("right hip")]
            middle = (22, 0, -122) if view is front else (0, dict(forward=52, bent=-38).get(way, 6), -122)
            tiles.append((f"{word} {way}, {abs(v):.0f}°", "", job(rows, view, (430, 500), k, middle)))
    page, _ = grid(tiles, 5, (430, 500), crew)
    whole = Image.new("RGB", (page.size[0], page.size[1]+50), pic.PAPER)
    whole.paste(page, (0, 0))
    text(ImageDraw.Draw(whole), (page.size[0]/2, page.size[1]+14), "At these angles the software stops, and printed stops in the frames follow 2° later. Inward only both hips together: with one leg alone the shins touch at 5.6°.", 24, anchor="mm")
    write(whole, "range", out)


def wires(out, crew):
    """The three wires of the bus through the right leg, without its covers, in poses that ask several joints at once."""
    new, robot = Drawn(NEW), body.build([NEW])
    turned, k, size = pic.look(140, 12), 3.0, (470, 660)
    tubes = lambda at: [("wire", "", hp.tube(p, 1.2), PATH) for p in leg_leads.curves(robot, at)]
    poses = (("Standing", "bent as at rest", dict(hip_pitch=12, knee=-24, ankle_pitch=12)), ("Down by 25 mm", "hip, knee and ankle together", dict(hip_pitch=42, knee=-84, ankle_pitch=42)),
             ("One foot up, moved ahead", "leaning over the other foot", dict(hip_roll=-11, hip_pitch=30, knee=-50, ankle_pitch=20, ankle_roll=11)),
             ("Sitting on a chair", "hip and knee at their ends", dict(hip_pitch=65, knee=-85, ankle_pitch=20)), ("Ankle in its corner", "toes up and outer edge up, both at the end", dict(ankle_pitch=43, ankle_roll=15)))
    tiles = []
    for title, says, q in poses:
        now = dict(ZERO, **{f"right_{j}": float(v) for j, v in q.items()})
        rows = [r for r in new.at(now) if (r[1].startswith("right") and any(w in r[1] for w in LEG) or r[0] == "pelvis frame" or r[0].startswith("right hip")) and not any(w in r[0] for w in ("shell", "toe cap", "heel cup"))]
        tiles.append((title, says, job(rows+tubes(now), turned, size, k, (22, 22, -118))))
    page, _ = grid(tiles, 5, size, crew)
    checks = [leg_leads.check(robot, n) for n in leg_leads.CROSSING]
    whole = Image.new("RGB", (page.size[0], page.size[1]+80), pic.PAPER)
    whole.paste(page, (0, 0))
    said = "Red: three wires in one bundle. In every pose they have at least "+", ".join(f"{c['spare_mm']:.1f} mm to spare at the {c['crossing']}" for c in checks)+"."
    text(ImageDraw.Draw(whole), (page.size[0]/2, page.size[1]+16), said+"\nTried in "+f"{sum(c['poses'] for c in checks)} poses. The line is a smooth curve as long as the wire. Where a soft wire really lies has to be seen on the bench.", 24, anchor="mm")
    write(whole, "wires", out)


# --- what the simulator did ---------------------------------------------------------------------------

def played(j):
    """A recorded run as plain numbers: for each time the angles, the place of the chest and what each foot carries."""
    kind, more = j
    label, name, control = more.pop("side_of")
    if kind == "task":
        row = leg_moves.play(dict(build=dict(config=[name]), body=label, control=control, keep=True, **more))
        rec = row["record"]
    else:
        rec, row = recorded_trial(name, control, **more)
    k = np.arange(0, len(rec["time"]), 4)
    return dict(time=rec["time"][k], names=list(rec["names"]), q=rec["q"][k].astype(float), base=rec["qpos"][k][:, :7].astype(float), load=rec["load"][k].astype(float).tolist(), weight=float(rec["weight"]) if "weight" in rec else None,
                status=row["status"], down=np.asarray(rec["down"], float), metrics=row["metrics"], label=label)


def recorded_trial(name, control, label=None, fault=None):
    """One of the hard cases by its name, or a fault, with the whole record."""
    robot, table = bench.ready(dict(config=[name]))
    if fault:
        rec = leg_report.broken((None, name, control, fault), keep=True)
        return rec, dict(status="", metrics={})
    row = next(r for r in leg_tune.hard(dict(config=[name]), robot.exp, control) if r["label"] == label)
    found = bench.one(dict(row, keep=True))
    return found["record"], found


def moment(d, s, t, view, size, k, middle, paper=pic.PAPER, ghost=None):
    i = int(np.argmin(np.abs(s["time"]-t)))
    turn = score.matrix(s["base"][i, 3:7])
    rows = d.at(dict(zip(s["names"], map(float, s["q"][i]))), base=(s["base"][i, :3]*1e3, turn))
    up = s["down"]*-1 if s["down"][2] < 0 else s["down"]
    slab = hp.brick((-150, -110, -6), (150, 130, 0))            # the floor of the simulator is at 0
    rows.append(("floor", "", slab, "#d9d2c3"))
    del up
    return job(rows, view, size, k, middle, paper)


def new_control():
    return leg_report.sides()["new legs"]


def moves(out, crew):
    d = Drawn(NEW)
    who = ("new legs", *new_control())
    asks = [("task", dict(task=t, side_of=who)) for t in ("squat", "bow", "far_shift", "talk", "balance", "step")]
    squat, bow, shift, talk, balance, step = crew(played, asks)
    size, k, mid, corner, side = (440, 790), 1.85, (0, 0, 184), pic.look(28, 6), pic.look(80, 4)
    late = lambda s, f: float(s["time"][-1]*f)
    most = lambda s: float(s["time"][int(np.argmin(np.min(s["load"], 1)))])
    m = step["metrics"]
    # The step in four pictures: before, foot up, foot ahead, standing again
    alone = [float(t) for t, l in zip(step["time"], step["load"]) if min(l) < .02*sum(l)]
    a, b = min(alone), max(alone)
    tiles = [("Down by 25 mm", f"and up again, {100*squat['metrics']['depth_reached']:.0f}% of it", moment(d, squat, late(squat, .5), side, size, k, mid)),
             ("Bow by 10°", "from the hips, feet flat", moment(d, bow, late(bow, .5), side, size, k, mid)),
             ("Weight on one foot", f"{100*shift['metrics']['share_reached']:.0f}% of it, both feet down", moment(d, shift, late(shift, .3), corner, size, k, mid)),
             ("Pointing meanwhile", "on one foot more than the other", moment(d, talk, late(talk, .5), corner, size, k, mid)),
             ("One foot up", f"for {balance['metrics']['alone_s']:.1f} s, by {balance['metrics']['clear_mm']:.0f} mm", moment(d, balance, most(balance), corner, size, k, mid)),
             ("Before the step", "the weight goes over the left foot", moment(d, step, a-.1, corner, size, k, mid)), ("In the air", f"{b-a:.1f} s on one foot", moment(d, step, (a+b)/2, corner, size, k, mid)),
             ("Standing again", f"{m['forward_mm']:.0f} mm further ahead, {m['slip_mm']:.1f} mm slip", moment(d, step, late(step, 1.), corner, size, k, mid))]
    page, _ = grid(tiles, 4, size, crew)
    whole = Image.new("RGB", (page.size[0], page.size[1]+50), pic.PAPER)
    whole.paste(page, (0, 0))
    text(ImageDraw.Draw(whole), (page.size[0]/2, page.size[1]+14), "Body, floor and servos are simulated. Nothing holds Kibi but the floor. Fingers do not move here.", 24, anchor="mm")
    write(whole, "moves", out)


FALLS = ("hello, worst forward", "hello, zeroed badly")


def failures(out, crew):
    sides = leg_report.sides()
    old, new = Drawn(OLD), Drawn(NEW)
    least = bench.ready(dict(config=[NEW]))[0].exp["gates"]["hello_share_reached"]["value"]
    o, n = ("old legs", *sides["old legs"]), ("new legs", *sides["new legs"])
    a, b, c, e, f = crew(played, [("trial", dict(label=FALLS[0], side_of=o)), ("trial", dict(label=FALLS[0], side_of=n)), ("trial", dict(label=FALLS[1], side_of=n)), ("fault", dict(fault="power", side_of=n)), ("fault", dict(fault="ankle_pitch", side_of=n))])

    def tilt(s):
        return np.array([math.degrees(math.acos(np.clip(-(score.matrix(q[3:7])[:, 2]@s["down"])*(1 if s["down"][2] < 0 else -1), -1, 1))) for q in s["base"]])
    size, k, mid, side = (560, 790), 1.8, (0, 0, 182), pic.look(80, 4)
    fell = lambda s, by: float(s["time"][int(np.argmax(tilt(s) > by))]) if (tilt(s) > by).any() else float(s["time"][-1])
    tiles = [("Old legs, soft and off centre", f"{FALLS[0]}: falls after {fell(a, 30):.1f} s", moment(old, a, fell(a, 30), side, size, k, mid)),
             ("New legs, the same case", f"falls after {fell(b, 30):.1f} s, backward this time" if tilt(b).max() > 30 else f"stays up, {b['metrics']['tilt_error_deg']:.1f}° off", moment(new, b, fell(b, 30), side, size, k, mid)),
             ("New legs, every zero 2° off", f"stays up, but only {100*c['metrics']['hello_share_reached']:.0f}% of the weight gets\nover the foot. At least {100*least:.0f}% were asked", moment(new, c, float(c["time"][-1])*.5, pic.look(20, 6), size, k, mid)),
             ("All power goes", f"it folds and tips within {fell(e, 45)-1:.1f} s.\nNobody may count on it staying up", moment(new, e, fell(e, 45), side, size, k, mid)),
             ("One ankle servo dies", f"it tips after {fell(f, 30)-1:.1f} s" if tilt(f).max() > 30 else "it stands on, held by the friction\nin the servo, which is a guess", moment(new, f, fell(f, 30), side, size, k, mid))]
    page, _ = grid(tiles, 5, size, crew)
    write(page, "failures", out)


def first(out, crew):
    import leg_first
    leg_first.pictures(out, crew)


ALL = {"compare": compare, "hip": hip, "knee": knee, "ankle": ankle, "range": ranges, "wires": wires, "moves": moves, "failures": failures, "first": first}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("which", nargs="*", choices=[*ALL, []], help="only these")
    p.add_argument("--out", type=Path, default=HERE)
    a = p.parse_args(argv)
    body.solids(body.build([NEW])), body.solids(body.build([OLD]))         # drawn once, not by four at the same time
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        for name in a.which or ALL:
            ALL[name](a.out, lambda f, jobs: list(crew.map(f, jobs)))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
