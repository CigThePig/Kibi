"""The pictures in design/arms/pictures, all made from the drawn parts and from what the simulations worked out.

    python engine/character/arm_pictures.py                 every picture, in about six minutes
    python engine/character/arm_pictures.py shoulder elbow  only these: compare, shoulder, elbow, wrist, range, wires, scenes, failures, first
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys

import manifold3d as m3
import numpy as np
from PIL import Image, ImageDraw

import body                     # noqa: E402  puts the other folders on the path
import arm_leads
import arm_study
import cad
import digits
import geared
import hand_pictures as hp
from hand_pictures import POST, PROP, STRING, prop_mesh, put, solid, text, tube
import kit
import picture as pic
import robot as rb

HERE = body.ROOT/"design"/"arms"/"pictures"
COLOURS = cad.sd.COLOURS
OLD, NEW = "expressive", "articulate"
SOFT = "#fbe9dc"
OUTER = pic.look(42, 14)                                        # from the front and the right, where the right arm is
WIRE = "#c4303a"


class Drawn:
    """A whole body, or only its right arm, as rows (name, link, mesh, colour) for any angles of the joints."""

    def __init__(self, *config):
        self.robot = body.build(list(config))
        self.free = body.free_hands(self.robot)
        self.rows = [r for r in body.solids(self.robot) if r.name != "wiring allowance"]
        below, more = {"right_carrier"}, True
        while more:
            found = {j.child for j in self.free.joints if j.parent in below}-below
            below |= found
            more = bool(found)
        if "right_carrier" not in {j.child for j in self.free.joints}:
            raise ValueError("The right arm hangs on another part than before")
        self.arm_links = below

    def frames(self, angles):
        now = rb.complete(self.free, {**rb.rest(self.free), **angles})
        return rb.frames(self.free, now)

    def at(self, angles=None, arm=False, base=None, without=("lead",)):
        f = self.frames(angles or {})
        out = []
        for r in self.rows:
            if arm and r.link not in self.arm_links and not r.name.startswith("right shoulder pitch"):
                continue
            if any(w in r.name for w in without):
                continue
            q, p = f[r.link]
            if base is not None:
                q, p = base[1]@q, base[1]@p+base[0]
            out.append((r.name, r.link, put(r.mesh, (q, p)), COLOURS[r.colour]))
        return out

    def wires(self, angles, base=None):
        """The loops of wire at the joints of every geared arm, as thin tubes."""
        f, out = self.frames(angles), []
        c = self.robot.dims["config"]
        for side in ("right", "left"):
            if c["arms"][side] != "geared":
                continue
            for n in ("front", "side", "elbow"):
                p = np.asarray(arm_leads.curve(self.free, f, n, side))
                out.append((f"{side} {n} wire", "", tube(p if base is None else p@base[1].T+base[0], 1.), WIRE))
        return out


def write(picture, name, out):
    out.mkdir(parents=True, exist_ok=True)
    picture.quantize(255, dither=Image.Dither.NONE).save(out/f"{name}.png", optimize=True)
    print(f"{out/name}.png: {picture.size[0]} x {picture.size[1]}, {(out/(name+'.png')).stat().st_size/1e3:.0f} KB")


def everywhere(value, side="right"):
    return {f"{side}_{k}": v for k, v in value.items()}


def shot(job):
    """One picture. Runs in a process of its own, so everything it gives back is plain."""
    rows, view, size, scale, middle, paper, wanted, points = job
    im, place = pic.shoot([(m, c) for m, c in rows], view, size, scale, middle, paper=paper)
    return im, place.scale, [place.spot(i) for i in wanted], [place(p) for p in points]


def job(rows, view, size, scale=None, middle=None, paper=pic.PAPER, wanted=(), points=()):
    return [r[-2:] for r in rows], view, size, scale, middle, paper, list(wanted), [list(map(float, p)) for p in points]


def halved(rows, normal, offset, whole=()):
    """What is left behind a plane. Things in whole are not cut: a screw or a spring is easier to read in one piece."""
    n = np.array(normal, float)/np.linalg.norm(normal)
    out = []
    for name, link, mesh, colour in rows:
        if not any(w in name for w in whole):
            m = m3.Manifold(m3.Mesh(np.asarray(mesh[0], np.float32), np.asarray(mesh[1], np.uint32)))
            if m.status() == m3.Error.NoError and not m.is_empty():
                m = m.trim_by_plane(tuple(-n), -float(offset))
                if m.is_empty():
                    continue
                mesh = solid(m)
            elif (mesh[0]@n).min() > offset:
                continue
        out.append((name, link, mesh, colour))
    return out


def scale_of(scale):
    def place(_):
        raise NotImplementedError
    place.scale = scale
    return place


def bracket(d, a, b, words, off, size=24):
    """A length between two pixels, drawn off pixels to the side, with its number."""
    (x0, y0), (x1, y1) = a, b
    flat = abs(x1-x0) > abs(y1-y0)
    if flat:
        y = max(y0, y1)+off
        d.line([(x0, y), (x1, y)], fill=pic.INK, width=3)
        for x in (x0, x1):
            d.line([(x, y-9), (x, y+9)], fill=pic.INK, width=3)
        text(d, ((x0+x1)/2, y+(20 if off > 0 else -20)), words, size, True, "mm")
    else:
        x = max(x0, x1)+off
        d.line([(x, y0), (x, y1)], fill=pic.INK, width=3)
        for y in (y0, y1):
            d.line([(x-9, y), (x+9, y)], fill=pic.INK, width=3)
        text(d, (x+(12 if off > 0 else -12), (y0+y1)/2), words, size, True, "lm" if off > 0 else "rm")


# --- side by side -------------------------------------------------------------------

CONCEPT = dict(file="concept-and-model.jpg", front=(28, 28, 392, 872), px_per_mm=(860-95)/350, side=(520, 340, 700, 720))         # the front view in the sheet of the concept art. From the sole to the top of the hair it is as tall as Kibi


def compare(out, crew):
    """Kibi with the old arms, with the new ones and in the concept art, then one arm of each alone."""
    old, new = Drawn(OLD), Drawn(NEW)
    sizes = json.loads((arm_study.HOME/"study.json").read_text(encoding="utf-8"))["arms"]
    a, b = sizes["expressive"]["numbers"], sizes["geared, turning wrist"]["numbers"]
    w, h, k = 560, 900, 2.2
    straight = everywhere(dict(front=0, side=0, elbow=0, turn=0))
    jobs = []
    for d in (old, new):
        rows = d.at()
        low = min(m[0][:, 2].min() for n, l, m, _ in rows if l.endswith("foot"))
        jobs.append(job(rows, pic.look(0, 0), (w, h), k, (0, 0, low+175+18)))
    big, tall = 5., 790
    for d in (old, new):
        rows = d.at(straight, arm=True)
        f = d.frames(straight)
        o, bend = f["right_upper"][1], f["right_forearm"][1]
        def wide(axis, z):
            """The two ends of everything printed or bought but screws in a band of 8 mm around a joint."""
            v = np.concatenate([m[0][np.abs(m[0][:, 2]-z) < 4][:, axis] for n, _, m, _ in rows if not any(w in n for w in ("axle", "screw", "pitch servo", "pitch horn"))])
            return v.min(), v.max()
        (y0, y1), (x0, x1) = wide(1, o[2]), wide(0, bend[2])
        for view, ends in ((pic.look(0, 0), [(x0, 0, bend[2]), (x1, 0, bend[2])]), (pic.look(90, 0), [(0, y0, o[2]), (0, y1, o[2])])):
            jobs.append(job(rows, view, (430, tall), big, o+np.array([0, 0, -56]), paper=SOFT if d is new else pic.PAPER, points=[o, o+[0, 0, -110], *ends]))
    found = list(crew(shot, jobs))
    page = Image.new("RGB", (4*430+140, 70+h+70+tall+90), pic.PAPER)
    d = ImageDraw.Draw(page)
    left = 60
    for i, title in enumerate(("Now: expressive", "New: articulate")):
        page.paste(found[i][0], (left+i*590, 70))
        text(d, (left+i*590+w/2, 40), title, 28, True, "mm")
    sheet = Image.open(body.ROOT/"design"/CONCEPT["file"]).convert("RGB").crop(CONCEPT["front"])
    f = k/CONCEPT["px_per_mm"]
    sheet = sheet.resize((round(sheet.size[0]*f), round(sheet.size[1]*f)), Image.LANCZOS)
    foot = 70+h/2+(175+18)*k                                    # where the floor is in the two pictures beside it
    page.paste(sheet, (left+2*590+(w-sheet.size[0])//2, round(foot-(860-CONCEPT["front"][1])*f)))
    text(d, (left+2*590+w/2, 40), "Concept art", 28, True, "mm")
    y = 70+h+70
    for i, title in enumerate(("Old arm, from the front", "from the side", "New arm, from the front", "from the side")):
        im, s, _, (top, palm, a0, a1) = found[2+i]
        x, n = left+i*430, b if i > 1 else a
        page.paste(im, (x, y))
        text(d, (x+215, y-26), title, 26, True, "mm")
        if i % 2:
            bracket(d, (x+a0[0], y+52), (x+a1[0], y+52), f"{n['shoulder_deep_mm']:.0f} mm deep", 0)
        else:
            low = y+tall-46
            for q in (a0, a1):
                d.line([(x+q[0], y+q[1]), (x+q[0], low)], fill=(120, 120, 120), width=1)
            bracket(d, (x+a0[0], low), (x+a1[0], low), f"elbow {n['elbow_wide_mm']:.0f} mm wide", .1)
            bracket(d, (x+46, y+top[1]), (x+46, y+palm[1]), "110\nmm", 0, 22)
    pic.bar(page, scale_of(big), 20, (left, page.size[1]-24), 24)
    text(d, (left+140, page.size[1]-36), f"Bar for the lower row. The arm hangs {a['hang_deg']:.0f}° out on the old body, {b['hang_deg']:.0f}° on the new one and 17° in the concept.", 24, anchor="lm")
    write(page, "compare", out)


# --- one joint at a time ------------------------------------------------------------------

# How far each part is pulled out, in mm along x (outward), y (forward) and z (up), and its label.
SHOULDER = {
    "shoulder pitch servo": ((-44, 0, 0), "Pitch servo in the chest,\nas before (STS3032, own encoder)"), "shoulder pitch tab screws": ((-44, 0, 0), None), "shoulder pitch horn": ((-28, 0, 0), "Its metal horn"), "shoulder pitch horn screws": ((-14, 0, 0), None),
    "shoulder yoke": ((0, 0, 0), "Yoke: carries the arm\nand turns with the pitch servo"), "shoulder ring gear": ((26, 0, 0), "Ring gear, less than half a circle.\nStands still in the yoke"), "shoulder ring screws": ((26, 12, 0), "3 screws M2"),
    "shoulder axle": ((0, 52, 0), "Axle: one M3 x 25 screw"), "shoulder bearings": ((0, -34, 0), "2 ball bearings, 3 x 6 mm"), "shoulder spacer": ((0, -52, 0), "Brass spacer"), "shoulder spring": ((0, -74, 0), "Spring: keeps the teeth\non one side"),
    "shoulder roll pinion": ((0, 0, -26), "Pinion, the same teeth.\nClimbs around the ring"), "shoulder roll pinion screws": ((0, 0, -18), None), "shoulder roll horn": ((0, 0, -34), "Horn of the roll servo"), "shoulder roll servo": ((0, 0, -46), "Roll servo (STS3032, own encoder),\nears cut off"),
    "upper arm inner half": ((-30, 0, -52), "Upper arm, inner half:\nframe and cover in one"), "upper arm outer half": ((34, 0, -52), "Outer half"), "upper arm screws": ((56, 0, -52), "4 screws M2"),
}
ELBOW = {
    "elbow servo": ((0, 0, 44), "Elbow servo (STS3032, own encoder)"), "elbow horn": ((0, 0, 32), "Its horn"), "elbow pinion screws": ((0, 0, 24), None), "elbow pinion": ((0, 0, 14), "Pinion, the same part\nas in the shoulder"),
    "upper arm inner half": ((-34, 0, 34), "Upper arm, inner half"), "upper arm outer half": ((36, 0, 34), "Outer half with the other ear"), "elbow ring gear": ((-24, 0, 0), "Ring gear, turns the forearm"), "elbow ring screws": ((-34, 0, 0), "3 screws M2"),
    "elbow spring": ((30, 0, 0), "Spring"), "elbow bearings": ((52, 0, 0), "2 ball bearings, 3 x 6 mm"), "elbow spacer": ((72, 0, 0), "Brass spacer"), "elbow axle": ((92, 0, 0), "Axle: one M3 x 25 screw"),
    "forearm frame": ((0, 0, -22), "Forearm frame. A lug on it\nis the stop of the elbow"),
}
WRIST = {
    "wrist gear": ((0, 0, 22), "Gear, 12 teeth"), "forearm frame": ((0, 0, 0), "Forearm frame with both stops"), "wrist bearings": ((0, 0, -20), "2 flat ball bearings, 6 x 10 mm"), "wrist rotor": ((0, 0, -36), "Turning cup with the square socket\nof every Kibi hand. Lug meets the stops"),
    "wrist screw": ((0, 0, -62), "One M2 x 14 holds gear,\nbearings and cup together"), "wrist servo gear": ((0, -26, 26), "Gear, 18 teeth: 120° of the servo\nbecome 180° of the hand"), "wrist horn": ((0, -26, 18), None), "wrist horn screw": ((0, -26, 38), None),
    "wrist servo": ((0, -26, -8), "Wrist servo (FS0307, 4.4 g),\nno encoder that we can read"), "wrist servo screws": ((0, -26, -30), "2 screws M2"), "forearm shell": ((0, 36, -4), "Forearm cover"), "forearm shell screw": ((-26, 36, -4), None),
}
CUTS = {
    "shoulder": (SHOULDER, (1, 0, 0), .0, "Cut through both axes, seen from outside",
                 {"shoulder yoke": "Yoke", "shoulder ring gear": "Ring gear, fixed", "shoulder roll pinion": "Pinion", "shoulder spring": "Spring", "shoulder bearings": "Ball bearing", "shoulder axle": "M3 axle", "shoulder roll servo": "Roll servo"},
                 "Weight of the arm:  upper arm  >  ball bearings  >  axle  >  both plates of the yoke  >  horn of the pitch servo\nTurning force:  roll servo  >  pinion  >  ring gear  >  yoke. The spring pushes the same way as the weight."),
    "elbow": (ELBOW, (0, 1, 0), 2.9, "Cut through both axes, seen from the front",
              {"upper arm inner half": "Upper arm", "elbow ring gear": "Ring gear, turns with the forearm", "elbow pinion": "Pinion", "elbow spring": "Spring", "elbow bearings": "Ball bearing", "elbow axle": "M3 axle", "elbow servo": "Elbow servo", "forearm frame": "Forearm"},
              "Weight of the forearm:  forearm frame  >  ball bearings  >  axle  >  both halves of the upper arm\nTurning force:  elbow servo  >  pinion  >  ring gear  >  forearm. Only the case of the servo is held by the upper arm."),
    "wrist": (WRIST, None, None, "Cut through both axes, seen from outside",
              {"wrist gear": "Gear", "wrist servo gear": "Gear of the servo", "wrist bearings": "Ball bearings", "wrist rotor": "Turning cup", "wrist screw": "M2 screw", "wrist servo": "Wrist servo", "forearm frame": "Forearm frame", "hand palm": "Peg of the hand"},
              "Weight of the hand:  square peg  >  cup  >  two ball bearings  >  forearm frame. The servo carries none of it.\nTurning force:  servo  >  18 teeth  >  12 teeth  >  two flats on the cup  >  hand"),
}


def one_joint(name, out, crew):
    """A joint pulled apart, and a cut through it when it is together."""
    table, normal, offset, title, marked, path = CUTS[name]
    new = Drawn(NEW)
    zero = everywhere(dict(front=0, side=0, elbow=0, turn=0))
    o = new.frames(zero)["right_upper"][1]
    rows = [(n.removeprefix("right "), l, (m[0]-o, m[1]), c) for n, l, m, c in new.at(zero, arm=True, without=("lead", "spring hook"))]
    apart = [(n, l, (m[0]+table[n][0], m[1]), c) for n, l, m, c in rows if n in table]
    missing = set(table)-{r[0] for r in apart}
    if missing:
        raise ValueError(f"No such parts in the arm: {', '.join(sorted(missing))}")
    told = [i for i, r in enumerate(apart) if table[r[0]][1]]
    view = dict(shoulder=pic.look(52, 16), elbow=pic.look(24, 14), wrist=pic.look(68, 12))[name]
    if normal is None:
        a, b = geared.W["motor"], (0., 0.)
        way = np.array([a[0]-b[0], a[1]-b[1], 0.])
        normal = np.cross(way, (0, 0, 1.))
        normal = normal/np.linalg.norm(normal)*(1 if normal[0] > 0 else -1)
        hand = np.array([6.05, -2.9, 0])
        offset = float(hand@normal)
    near = dict(shoulder=("shoulder", "upper arm"), elbow=("elbow", "upper arm", "forearm"), wrist=("wrist", "forearm", "hand palm", "elbow ring", "hand servo"))[name]
    half = halved([r for r in rows if any(w in r[0] for w in near)], normal, offset, ("axle", "wrist screw", "spring"))
    if name == "wrist":
        half = [r for r in half if r[0] != "hand servo"]
    n = np.array(normal, float)
    up = np.array([0, 0, 1.])
    flat = pic.look(right=np.cross(up, n), up=up)
    centre = dict(shoulder=(0, 0, -12), elbow=(8, 0, -50), wrist=(5, -8, -76))[name]
    sees = [next(i for i, r in enumerate(half) if r[0] == m) for m in marked]
    big = dict(shoulder=15., elbow=15., wrist=16.)[name]
    (im, s, spots, _), (cutaway, t, inner, _) = crew(shot, [job(apart, view, (1000, 1050), wanted=told), job(half, flat, (900, 860), big, centre, wanted=sees)])
    page = Image.new("RGB", (1900, 90+1050+70+860+170), pic.PAPER)
    d = ImageDraw.Draw(page)
    text(d, (950, 42), {"shoulder": "Shoulder: two directions, forward and outward", "elbow": "Elbow: one hinge", "wrist": "Turning wrist: palm up, palm down"}[name], 34, True, "mm")
    page.paste(im, (450, 90))
    marks = []
    for i, q in zip(told, spots):
        if q is None:
            raise ValueError(f"{apart[i][0]} is hidden in the picture of the {name}")
        marks.append((table[apart[i][0]][1], (q[0]+450, q[1]+90)))
    named(page, marks, 500, 1400, 80, 90+1050)
    y = 90+1050+70
    text(d, (950, y-26), title, 28, True, "mm")
    page.paste(cutaway, (500, y))
    lines = []
    for m, q in zip(marked, inner):
        if q is None:
            raise ValueError(f"{m} is hidden in the cut through the {name}")
        lines.append((marked[m], (q[0]+500, q[1]+y)))
    named(page, lines, 480, 1420, y, y+860, 25)
    pic.bar(page, scale_of(s), 20, (40, 90+1050-10), 24)
    pic.bar(page, scale_of(t), 5, (40, y+860-10), 24)
    text(d, (950, y+860+80), path, 26, anchor="mm")
    write(page, name, out)


def named(page, marks, left, right, top, bottom, size=23):
    """Names of one or two lines in two columns between two heights, with a thin line to each part. They push each other apart until none covers another."""
    d = ImageDraw.Draw(page)
    middle = (left+right)/2
    for side, x in ((-1, left), (1, right)):
        mine = sorted((m for m in marks if (m[1][0] < middle) == (side < 0)), key=lambda m: m[1][1])
        tall = [(1+m[0].count("\n"))*size*1.3+14 for m in mine]
        ys = [m[1][1] for m in mine]
        for _ in range(500):
            for i in range(len(ys)-1):
                over = (tall[i]+tall[i+1])/2-(ys[i+1]-ys[i])
                if over > 0:
                    ys[i] -= over/2
                    ys[i+1] += over/2
            ys = [min(max(y, top+t/2), bottom-t/2) for y, t in zip(ys, tall)]
        for (name, at), y in zip(mine, ys):
            text(d, (x, y), name, size, anchor="rm" if side < 0 else "lm")
            d.line([(x-side*8, y), (x-side*26, y), at], fill=(120, 120, 120), width=2)
            d.ellipse((at[0]-5, at[1]-5, at[0]+5, at[1]+5), fill=STRING, outline=pic.PAPER)


def shoulder(out, crew):
    one_joint("shoulder", out, crew)


def elbow(out, crew):
    one_joint("elbow", out, crew)


def wrist(out, crew):
    one_joint("wrist", out, crew)


# --- range ----------------------------------------------------------------------------------

def grid(tiles, across, size, crew, head=56):
    """(title, note, job) as a page of equal pictures."""
    found = list(crew(shot, [t[2] for t in tiles]))
    w, h = size
    down = math.ceil(len(tiles)/across)
    foot = 30*max(1+t[1].count("\n") for t in tiles)+14 if any(t[1] for t in tiles) else 0
    page = Image.new("RGB", (across*(w+10)+10, down*(h+head+foot)+20), pic.PAPER)
    d = ImageDraw.Draw(page)
    for i, ((title, note, _), (im, *_)) in enumerate(zip(tiles, found)):
        x, y = 10+(i % across)*(w+10), (i//across)*(h+head+foot)
        page.paste(im, (x, y+head))
        text(d, (x+w/2, y+head/2+4), title, 26, True, "mm")
        if note:
            text(d, (x+w/2, y+head+h+4), note, 22, anchor="ma")
    return page, found


def kept():
    """The results that arm_bench.py and arm_reach.py have written."""
    return json.loads((arm_study.OUT.parent/"bench.json").read_text(encoding="utf-8"))


def ranges(out, crew):
    new = Drawn(NEW)
    bust = lambda rows: [r for r in rows if not any(w in r[1] for w in ("thigh", "shin", "ankle", "foot"))]
    size, k = (440, 440), 2.
    base = dict(front=0, side=new.robot.dims["config"]["hang_deg"], elbow=10, turn=0)
    end = {r["joint"]: r["free"] for r in kept()["ends"]}
    tiles = []
    for title, note, change, view in (("Shoulder, at rest", f"{base['side']:.0f}° from the body", {}, 0), ("Forward 110°", f"no stop of its own: the hair\ncomes at {end['front'][1]:.0f}°", dict(front=110), 62), ("Back 60°", "", dict(front=-60), 90), ("Outward 110°", f"the gear meets the yoke\nat {end['side'][1]:.0f}°", dict(side=110), 0), ("Inward 9°", f"the forearm meets the hip\nat {end['side'][0]:g}°", dict(side=9), 0),
                                      ("Elbow 0°", f"a lug stops it at {end['elbow'][0]:g}°", dict(elbow=0), 80), ("Elbow 60°", "", dict(elbow=60), 80), ("Elbow 118°", f"the gear meets the forearm\nat {end['elbow'][1]:g}°", dict(elbow=118), 80)):
        now = everywhere(dict(base, **change))
        o = new.frames(now)["right_upper"][1]
        tiles.append((title, note, job(bust(new.at(now)), pic.look(view, 6), size, k, o+np.array([32 if "side" in change and change["side"] > 90 else -6, 0, -18]))))
    page, _ = grid(tiles, 4, size, crew)
    more = []
    for title, turn in (("Wrist -90°, palm down", -90), ("Wrist 0°, thumb up", 0), ("Wrist 90°, palm up", 90)):
        now = everywhere(dict(front=40, side=10, elbow=50, turn=turn))
        now |= everywhere(digits.angles(digits.OPEN))
        rows = new.at(now, arm=True)
        o = new.frames(now)["right_hand"][1]
        more.append((title, f"a lug stops it at {end['turn'][1]:.0f}°" if turn else "the same arm, the same elbow", job(rows, pic.look(38, 26), (590, 420), 4.4, o+np.array([0, 10, 8]))))
    low, _ = grid(more, 3, (590, 420), crew)
    whole = Image.new("RGB", (max(page.size[0], low.size[0]), page.size[1]+low.size[1]), pic.PAPER)
    whole.paste(page, (0, 0))
    whole.paste(low, ((whole.size[0]-low.size[0])//2, page.size[1]))
    write(whole, "range", out)


# --- wires ------------------------------------------------------------------------------------------

def wires(out, crew):
    new = Drawn(NEW)
    both = lambda v: everywhere(v)|everywhere(v, "left")
    size = (620, 520)
    tiles = []
    for title, note, now, view, k, at in (("Behind both shoulders, arms down", "out of the chest, over the yoke, into the upper arm", both(dict(front=0, side=15, elbow=10, turn=0)), pic.look(180, 14), 4., None), ("Arm forward 110°", "the loop at the shoulder opens", everywhere(dict(front=110, side=15, elbow=10, turn=0)), pic.look(150, 18), 5., "right_upper"),
                                          ("Arm outward 110°", "", everywhere(dict(front=0, side=110, elbow=10, turn=0)), pic.look(165, 18), 5., "right_upper"), ("Elbow at 0°", "", everywhere(dict(front=0, side=15, elbow=0, turn=0)), pic.look(130, 6), 5., "right_forearm"), ("Elbow at 118°", "the loop goes out behind the elbow", everywhere(dict(front=0, side=15, elbow=118, turn=0)), pic.look(130, 6), 5., "right_forearm")):
        rows = [r for r in new.at(now) if not any(w in r[1] for w in ("thigh", "shin", "ankle", "foot", "head", "neck"))]
        rows += new.wires(now)
        o = np.array([0, 0, -20.]) if at is None else new.frames(now)[at][1]
        tiles.append((title, note, job(rows, view, size, k, o)))
    for turn in (-90, 0, 90):                                   # the loop at the wrist, from the side of the forearm that the shell covers
        now = everywhere(dict(front=0, side=0, elbow=0, turn=turn))
        rows = new.at(now, arm=True, without=("forearm shell", "hand lead", "upper arm", "shoulder", "elbow servo"))
        f = new.frames(now)["right_forearm"]
        o = np.array([0., -5.79, -32.54])
        way = np.asarray(geared.lead(turn), float)
        rows.append(("lead", "", tube((way+o)@np.asarray(f[0]).T+f[1], .9), WIRE))
        tiles.append((f"Wrist at {turn}°, cover off", "the loop rolls along and never pulls", job(rows, pic.look(35, 12), size, 9., f[1]+np.array([0, -4, -26]))))
    now = everywhere(dict(front=0, side=0, elbow=0, turn=35))|everywhere(digits.angles(digits.OPEN))
    f = new.frames(now)
    rows = []
    for n, l, m, c in new.at(now, arm=True, without=("lead", "upper arm", "shoulder", "elbow servo")):
        down = 0 if l not in new.arm_links or n.split(" ", 1)[1] in ("wrist rotor", "wrist gear", "wrist screw") or l in ("right_forearm", "right_wristgear", "right_upper", "right_carrier", "right_elbowgear", "right_rollgear") else 26
        rows.append((n, l, (m[0]-[0, 0, down], m[1]), c))
    tiles.append(("The hand as it was, pulled out", "square peg, plug and one screw, as before", job(rows, pic.look(120, -12), size, 6., f["right_hand"][1]+np.array([0, 0, -14]))))
    page, _ = grid(tiles, 3, size, crew)
    write(page, "wires", out)


# --- on Kibi ---------------------------------------------------------------------------------------

def moment(s, t, body_of, view, size, k, middle, paper=pic.PAPER, more=(), bust=False):
    """What a recorded scene of arm_page looked like at one time."""
    i = min(round(t/s["step"]), len(s["poses"])-1)
    p, r = s["base"][i]
    rows = body_of.at(s["poses"][i], base=(np.asarray(p, float), np.asarray(r, float)))
    if bust:
        rows = [q for q in rows if not any(w in q[1] for w in ("hip", "thigh", "shin", "ankle", "foot"))]
    if s["prop"]:
        spec, way = s["prop"]
        rows.append(("prop", "", put(prop_mesh(spec), (np.array(way[i][1], float).reshape(3, 3), np.array(way[i][0], float))), PROP))
    for c, half, turn in s["boxes"]:
        a = math.radians(turn)
        q = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.]])
        rows.append(("post", "", put(hp.brick(np.negative(half), half), (q, np.array(c, float))), POST))
    return job([*rows, *more], view, size, k, middle, paper)


def ask(name, *a):
    import arm_page
    return arm_page.one((name, a))


def _ask(j):
    return ask(*j)


def scenes(out, crew):
    new = Drawn(NEW)
    todo = [("whole", n, n, "") for n in ("rest", "greet", "point", "present")]+[("held", "fetch", dict(name="rod"), "", ""), ("whole", "offer", "", "")]
    rest, greet, point, present, fetch, offer = crew(_ask, todo)
    size, k, mid = (500, 760), 1.9, (36, 0, 190)
    corner = pic.look(-24, 6)
    tiles = [("Rest", "arms close to the body", moment(rest, 2.5, new, corner, size, k, mid)), ("Greeting", "palm to the person,\nwaves from the elbow", moment(greet, 3., new, corner, size, k, mid)), ("Pointing", "the index at a mark", moment(point, 3.4, new, corner, size, k, mid)), ("Palm up", "only the wrist turns", moment(present, 2.9, new, corner, size, k, mid)),
             ("Palm down", "the same arm", moment(present, 4.55, new, corner, size, k, mid)), ("Taking out a rod", "loose rod, real fingers", moment(fetch, 2.2, new, corner, size, k, mid, bust=True)), ("Offering", "both arms", moment(offer, 3.5, new, corner, size, k, mid)), ("Back to rest", "", moment(greet, 7.4, new, corner, size, k, mid))]
    page, _ = grid(tiles, 4, size, crew)
    d = ImageDraw.Draw(page)
    text(d, (page.size[0]/2, page.size[1]-14), "Arms, body and floor are simulated. Fingers are drawn where they are asked to be, except with the rod, where they are simulated too.", 22, anchor="mb")
    write(page, "scenes", out)


def failures(out, crew):
    new = Drawn(NEW)
    ball, block, rod, loose, tight, stuck = crew(_ask, [("held", "carry", dict(name="ball"), "", ""), ("held", "carry", dict(name="block", friction=.3), "", ""), ("held", "carry", dict(name="rod"), "", ""), ("loose", False), ("loose", True), ("blocked",)])
    joints = kept()["joints"]
    slow = next(r for r in joints if r["test"] == "carry" and r["prop"] == "rod" and not r["friction"])
    held_s = next(r for r in joints if r["test"] == "fault" and r["fault"] == "blocked elbow")["after_s"]
    size = (590, 480)
    near = lambda s, t: np.array(s["base"][0][0])+new.frames(s["poses"][round(t/s["step"])])["right_hand"][1]
    tiles = []
    top = pic.look(0, 80)
    n = len(loose["poses"])
    places = [new.frames(q)["right_hand"][1][0] for q in loose["poses"]]
    a, b = int(np.argmin(places[n//4:]))+n//4, int(np.argmax(places[n//4:]))+n//4
    base = (np.array(loose["base"][0][0], float), np.eye(3))
    ghost = [(m, l, q, "#e2b08c") for m, l, q, _ in new.at(loose["poses"][a], arm=True, base=base)]
    solidly = new.at(loose["poses"][b], arm=True, base=base)
    tiles.append(("Play without the springs", f"2 g move the palm by {loose['wide']:.1f} mm, because printed teeth\nhave room between them. With springs: {tight['wide']:.1f} mm", job([*solidly, *ghost], top, size, 5., near(loose, 0)+np.array([8, -16, 0]))))
    side = pic.look(-70, 8)

    last = lambda s: (len(s["poses"])-1)*s["step"]
    def lost(s):
        """The moment at which the loose thing is 30 mm from where it lay in the palm."""
        for i, q in enumerate(s["poses"]):
            f = new.frames(q)["right_hand"]
            here = np.asarray(f[0]).T@(np.array(s["prop"][1][i][0])-np.array(s["base"][0][0])-f[1])
            if not i:
                first = here
            if np.linalg.norm(here-first) > 26:
                return i*s["step"]
        return last(s)
    for s, title, note in ((ball, "The foam ball falls", "24 mm is too big for these fingers.\nThe hand fails here, not the wrist"), (block, "The smooth block slides out", "friction 0.3, palm turned down. The hand\nalone already had trouble with it")):
        t = lost(s)
        tiles.append((title, note, moment(s, t, new, side, size, 4., near(s, t)+np.array([0, 0, -14]), bust=True)))
    tiles.append(("The rod slips at full speed", f"{slow['fast']['slip_mm']:.1f} mm after two fast turns, 4 mm are allowed.\nTurned in steps it slips {slow['slip_mm']:.1f} mm", moment(rod, last(rod), new, side, size, 5., near(rod, last(rod)), bust=True)))
    tiles.append(("The forearm is held", f"the servo pushes for {held_s:.2f} s, then the software\nnotices and lets go", moment(stuck, .5, new, pic.look(80, 8), size, 3.6, near(stuck, .5)+np.array([0, -30, 10]), more=[("stick", "", tube([near(stuck, .5)+[-60, 9, 17], near(stuck, .5)+[60, 9, 17]], 3.), "#7a5a3a")], bust=True)))
    now = everywhere(dict(front=125, side=15, elbow=10, turn=0))
    f = new.frames(now)["right_upper"][1]
    tiles.append(("Too far forward", "at 125° the arm would go into the hair. The joint\nhas no stop, only the limit of the servo at 110°", job(new.at(now), pic.look(70, 6), size, 3.2, f+np.array([0, 10, 25]))))
    page, _ = grid(tiles, 3, size, crew)
    write(page, "failures", out)


# --- the first test parts -------------------------------------------------------------------------------

def first(out, crew):
    import arm_first
    colours = {"frame": COLOURS["dark"], "gear": COLOURS["gear"], "shell": COLOURS["white"]}
    parts = arm_first.everything()
    tiles = []
    for name, material, shape, _ in parts:
        mesh = kit.mesh(shape)
        lo, hi = mesh[0].min(0), mesh[0].max(0)
        tiles.append((name[0].upper()+name[1:], " x ".join(f"{v:.0f}" for v in hi-lo)+" mm", job([((np.asarray(mesh[0]), np.asarray(mesh[1])), "#6f7a86" if material == "frame" else colours[material])], pic.look(35, 28), (360, 300))))
    page, _ = grid(tiles, 5, (360, 300), crew)
    write(page, "first", out)
    kinds = {"gear stand": "#8fa3ad", "gear crank": "#5a6b78", "gear handle": "#5a6b78", "gear lever": "#d9d2c3"}
    say = {"gear stand": "Stand, clamped to a table", "gear crank": "Crank with the pinion", "gear handle": "Handle: turn it, or hold it\nand feel the play", "gear lever": "Lever for weights,\nholes at 25 and 50 mm", "pinion": "Pinion", "ring gear": "Ring gear", "axle": "M3 x 25, as in the arm", "bearings": "Ball bearings", "three rings of paper": "Rings of paper, 0.1 mm each,\nset how deep the teeth meet"}
    rows = [(n, "", kit.mesh(s), kinds.get(n, COLOURS["gear"] if "gear" in n or n == "pinion" else COLOURS["metal"])) for n, s, _ in arm_first.built()]
    rows = [(n, l, (np.asarray(m[0]), np.asarray(m[1])), c) for n, l, m, c in rows]
    open_ = halved(rows, (1, 0, 0), 0., ("axle", "gear crank", "pinion", "handle"))
    view, second = pic.look(52, 18), pic.look(90, 0)
    told = [i for i, r in enumerate(rows) if r[0] in say]
    seen = [i for i, r in enumerate(open_) if r[0] in say]
    a, b = crew(shot, [job(rows, view, (700, 800), wanted=told), job(open_, second, (700, 800), wanted=seen)])
    page = Image.new("RGB", (2060, 880), pic.PAPER)
    d = ImageDraw.Draw(page)
    page.paste(a[0], (0, 70)), page.paste(b[0], (860, 70))
    text(d, (350, 36), "The gear stand", 28, True, "mm"), text(d, (1210, 36), "The same, cut open", 28, True, "mm")
    marks = [(say[open_[i][0]], (q[0]+860, q[1]+70)) for i, q in zip(seen, b[2]) if q]
    marks += [(say[rows[i][0]], (q[0], q[1]+70)) for i, q in zip(told, a[2]) if q and rows[i][0] in ("gear handle",) and not any(m[0] == say[rows[i][0]] for m in marks)]
    names_right(page, marks, 1590)
    pic.bar(page, scale_of(b[1]), 10, (880, 850), 24)
    write(page, "gear-stand", out)


def names_right(page, marks, x, size=24):
    """All names in one column on the right."""
    d = ImageDraw.Draw(page)
    marks = sorted(marks, key=lambda m: m[1][1])
    ys, gap = [m[1][1] for m in marks], 78
    for _ in range(400):
        for i in range(len(ys)-1):
            over = gap-(ys[i+1]-ys[i])
            if over > 0:
                ys[i] -= over/2
                ys[i+1] += over/2
        ys = [min(max(y, 60), page.size[1]-50) for y in ys]
    for (name, at), y in zip(marks, ys):
        text(d, (x, y), name, size-2, anchor="lm")
        d.line([(x-8, y), (x-26, y), at], fill=(120, 120, 120), width=2)
        d.ellipse((at[0]-5, at[1]-5, at[0]+5, at[1]+5), fill=STRING, outline=pic.PAPER)


ALL = {"compare": compare, "shoulder": shoulder, "elbow": elbow, "wrist": wrist, "range": ranges, "wires": wires, "scenes": scenes, "failures": failures, "first": first}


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
