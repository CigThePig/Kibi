"""The pictures of the hands in design/hands/pictures, all made from the drawn parts and from what the virtual bench worked out.

    python engine/character/hand_pictures.py                 every picture, in about three minutes
    python engine/character/hand_pictures.py exploded         only this one: hands, kibi, exploded, inside, moves, first
"""
import argparse
import math
from pathlib import Path
import sys

import manifold3d as m3
import numpy as np
from PIL import Image, ImageDraw

import body                     # noqa: E402  puts the other folders on the path
import cad
import digits
import hand_bench as bench
import hand_first
import hand_page
import kit
import mass
import picture as pic
import robot as rb
import trials

HERE = body.ROOT/"design"/"hands"/"pictures"
COLOURS = cad.sd.COLOURS
STRING, PROP, POST = "#c4303a", "#f09a2f", "#b9cdd0"
CORNER = pic.look(-58, 14)
VIEWS = (("palm", pic.look(-90, 0)), ("back", pic.look(90, 0)), ("from the thumb", pic.look(0, 0)), ("corner", CORNER))


# --- parts in the frame of the hand --------------------------------------------

def tube(line, r=.3, n=8):
    """A thin round wire along points."""
    line = np.asarray(line, float)
    line = line[np.r_[True, np.linalg.norm(np.diff(line, axis=0), axis=1) > 1e-6]]
    rings = []
    for i, p in enumerate(line):
        d = line[min(i+1, len(line)-1)]-line[max(i-1, 0)]
        d /= np.linalg.norm(d)
        u = np.cross(d, (0, 1, 0) if abs(d[1]) < .9 else (1, 0, 0))
        u /= np.linalg.norm(u)
        a = np.linspace(0, 2*math.pi, n, endpoint=False)[:, None]
        rings.append(p+r*(np.cos(a)*u+np.sin(a)*np.cross(d, u)))
    k, j = np.meshgrid(np.arange(len(line)-1), np.arange(n), indexing="ij")
    a, b, c, d = k*n+j, k*n+(j+1) % n, (k+1)*n+(j+1) % n, (k+1)*n+j
    return np.concatenate(rings), np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])


def solid(shape):
    """Points and triangles of a manifold."""
    m = shape.to_mesh()
    return np.asarray(m.vert_properties)[:, :3].astype(float), np.asarray(m.tri_verts).astype(int)


def brick(lo, hi):
    return solid(m3.Manifold.cube((np.subtract(hi, lo)).tolist()).translate(tuple(map(float, lo))))


def prop_mesh(p):
    a, b, c = (*p["size"], 0, 0)[:3]
    if p["shape"] == "sphere":
        return solid(m3.Manifold.sphere(a/2, 64))
    if p["shape"] == "cylinder":
        return solid(m3.Manifold.cylinder(b, a/2, a/2, 64).translate((0., 0., -b/2)).rotate((90., 0., 0.)))
    return brick((-a/2, -c/2, -b/2), (a/2, c/2, b/2))


def put(mesh, frame):
    return mesh[0]@frame[0].T+frame[1], mesh[1]


class Drawn:
    """Everything below the right elbow, as (name, module, mesh in the frame of the hand, colour) for any angles of its joints."""

    def __init__(self, kind):
        self.robot = body.build(["character", f"hands.right={kind}"])
        self.free = body.free_hands(self.robot)
        self.rows = [r for r in body.solids(self.robot) if digits.carrier(r.link) == "right_forearm" and r.name != "right hand lead"]
        self.up = np.array([0, 0, digits.SPEC["interface"]["palm_z"]-self.robot.dims["tip"][1][2]])

    def at(self, spool=0., angles=None):
        now = {}
        if digits.moves(self.kind):
            now = {f"right_{k}": v for k, v in (angles or digits.angles(spool)).items()}
        frames = rb.frames(self.free, {**rb.rest(self.free), **now})
        q, p = frames["right_forearm"]
        out = []
        for r in self.rows:
            a, b = frames[r.link]
            out.append((r.name.removeprefix("right "), r.module, put(r.mesh, (q.T@a, q.T@(b-p)+self.up)), COLOURS[r.colour]))
        return out

    @property
    def kind(self):
        return self.robot.dims["config"]["hands"]["right"]


def picked(rows, without=()):
    return [(m, c) for n, _, m, c in rows if not any(w in n for w in without)]


def write(picture, name, out):
    out.mkdir(parents=True, exist_ok=True)
    picture.quantize(160, dither=Image.Dither.NONE).save(out/f"{name}.png", optimize=True)
    print(f"{out/name}.png: {picture.size[0]} x {picture.size[1]}, {(out/(name+'.png')).stat().st_size/1e3:.0f} KB")


def text(d, at, words, size=26, bold=False, anchor="lt", fill=pic.INK):
    d.multiline_text(at, words, fill=fill, font=pic.font(size, bold), anchor=anchor, align={"m": "center", "r": "right"}.get(anchor[0], "left"), spacing=6)


# --- the pictures --------------------------------------------------------------

def hands(out):
    """Every hand from four sides at the same scale."""
    one = Drawn("one")
    show = [(k, Drawn(k).at()) for k in ("mitten", "open", "relaxed", "point", "cradle")]+[("one, closed", one.at(digits.CLOSED)), ("one, open", one.at(digits.OPEN)), ("one, pointing", one.at(digits.POINT))]
    w, h, left, top, scale = 236, 300, 150, 110, 3.5
    page = Image.new("RGB", (left+w*len(show)+20, top+h*len(VIEWS)+80), pic.PAPER)
    d = ImageDraw.Draw(page)
    for i, (name, rows) in enumerate(show):
        x = left+i*w
        moving = name.startswith("one")
        if moving:
            d.rectangle((x, top-14, x+w-1, top+h*len(VIEWS)), fill="#fbe9dc")
        text(d, (x+w/2, 58), name, 26, True, "mm")
        for k, (_, view) in enumerate(VIEWS):
            im, place = pic.shoot(picked(rows, ("elbow",)), view, (w-6, h-8), scale, (0, 0, -8), paper="#fbe9dc" if moving else pic.PAPER)
            page.paste(im, (x+3, top+k*h+4))
    for k, (name, _) in enumerate(VIEWS):
        text(d, (left-16, top+k*h+h/2), name.replace("from the ", "from the\n"), 24, anchor="rm")
    place.scale = scale
    pic.bar(page, place, 20, (left+30, page.size[1]-24), 24)
    text(d, (left+130, page.size[1]-36), "The mitten is what Kibi has now. The four in the middle are printed in one pose. The three on the right are one hand with one small servo.", 24, anchor="lm")
    write(page, "hands", out)


def pose_of(robot, trial, t):
    m = trials.motion(robot, mass.table(robot), trial, None, robot.exp)
    return dict(zip(robot.channels, m.upper[round(t/(m.time[1]-m.time[0]))]))


def kibi(out):
    """The hands on the whole robot, before and after."""
    tiles = []
    for config, title, spool, trial, t in ((["character"], "now, with mittens", None, "hello", 3.8), (["expressive"], "with moving hands, waving", digits.OPEN, "hello", 3.8), (["expressive"], "pointing", digits.POINT, "hello", 3.2), (["expressive"], "ready for a cup", digits.CLOSED, "offer", 3.5)):
        robot = body.build(config)
        free = body.free_hands(robot)
        now = rb.complete(free, {**rb.rest(free), **pose_of(robot, trial, t)})
        if spool is not None:
            for side in ("right", "left"):
                now |= {f"{side}_{k}": v for k, v in digits.angles(spool if side == "right" or trial == "offer" else 24.).items()}
        frames = rb.frames(free, now)
        low = min(put(r.mesh, frames[r.link])[0][:, 2].min() for r in body.solids(robot) if r.link.endswith("foot"))
        tiles.append((title, [(put(r.mesh, frames[r.link]), COLOURS[r.colour]) for r in body.solids(robot)], low, robot.dims["config"]["height_mm"]))
    w, h, scale = 560, 850, 2.
    page = Image.new("RGB", (w*len(tiles)+90, h+90), pic.PAPER)
    d = ImageDraw.Draw(page)
    for i, (title, rows, low, tall) in enumerate(tiles):
        im, place = pic.shoot(rows, pic.look(18, 6), (w, h), scale, (13, 5, low+tall/2+12))
        page.paste(im, (90+i*w, 70))
        text(d, (90+i*w+w/2, 40), title, 28, True, "mm")
        if not i:
            y0, y1 = (70+place((0, 0, low+v))[1] for v in (0, tall))
            d.line([(60, y0), (60, y1)], fill=pic.INK, width=3)
            for y in (y0, y1):
                d.line([(48, y), (72, y)], fill=pic.INK, width=3)
            text(d, (60, y1-26), f"{tall/10:g} cm", 26, anchor="mm")
    write(page, "kibi", out)


# How far each part is pulled out, in mm along x (to the back of the hand), y (to the thumb) and z (up the arm), and its label.
APART = {
    "forearm": ((0, 0, 30), "Forearm, the same as before"), "forearm shell": ((0, 0, 30), "Shell with a hole for the driver"), "hand screw": ((-34, 0, 6), "M2 x 8, holds hand and arm together"),
    "hand plug": ((0, 0, 18), None), "hand palm": ((0, 0, 0), "Palm with square peg"), "palm skin": ((-24, 0, 0), "Soft ball of the thumb (TPU)"), "palm skin screw": ((-44, 0, 0), "M2 screw of the pad"),
    "hand servo": ((30, 0, 0), "FS0307 servo, 4.4 g"), "spool horn": ((30, 12, 0), None), "spool drum": ((30, 20, 0), "Loose drum, pulls the rest"), "spool hub": ((30, 30, 0), "Hub, pulls the index"), "spool screw": ((30, 40, 0), "Horn screw"),
    "hand back": ((52, 0, 0), "Back cover"), "hand back screws": ((66, 0, 0), "3 screws M2 x 6"), "finger springs": ((14, 0, 6), "2 springs, close the fingers"), "spring rod": ((14, -32, 6), "Steel rod, 1.5 mm"),
    "string eyes": ((14, 0, 0), None), "knuckle pin": ((0, -60, -14), "Knuckle pin, 1.5 mm"), "thumb": ((0, 20, 0), "Thumb with lever"), "thumb pin": ((16, 20, 0), "Thumb pin"), "thumb spring": ((-10, 20, 0), "Thumb spring"),
    "index inner half": ((0, 12, -20), "Index, inner half"), "index wire": ((-8, 12, -30), "Bent wire, folds the outer half"), "index pin": ((0, 34, -40), "Finger pin, 1.5 mm"), "index outer half": ((0, 12, -40), "Index, outer half"), "index pad": ((-9, 12, -40), "Soft pad (TPU)"),
    "fingers inner half": ((0, -4, -20), "Three fingers in one, inner half"), "fingers wire": ((-8, -4, -30), None), "fingers pin": ((0, -34, -40), None), "fingers outer half": ((0, -4, -40), "Three fingers in one, outer half"), "fingers pad": ((-9, -4, -40), None),
}


def labelled(page, marks, left, right, size=24):
    """Names in two columns with a thin line to each part. marks: (name, (x, y)). left and right are the edges that the text ends or starts at."""
    d = ImageDraw.Draw(page)
    middle = (left+right)/2
    for side, x in ((-1, left), (1, right)):
        mine = sorted((m for m in marks if (m[1][0] < middle) == (side < 0)), key=lambda m: m[1][1])
        ys = [m[1][1] for m in mine]
        gap = size*1.75
        for _ in range(300):                                    # push the names apart until none covers another
            for i in range(len(ys)-1):
                over = gap-(ys[i+1]-ys[i])
                if over > 0:
                    ys[i] -= over/2
                    ys[i+1] += over/2
            ys = [min(max(y, size), page.size[1]-size) for y in ys]
        for (name, at), y in zip(mine, ys):
            text(d, (x, y), name, size, anchor="rm" if side < 0 else "lm")
            d.line([(x-side*8, y), (x-side*26, y), at], fill=(120, 120, 120), width=2)
            d.ellipse((at[0]-5, at[1]-5, at[0]+5, at[1]+5), fill=STRING, outline=pic.PAPER)


def exploded(out):
    """Every part of the moving hand pulled out the way it goes in."""
    one = Drawn("one")
    rows = [r for r in one.at(digits.OPEN) if "elbow" not in r[0]]
    for n, *_ in rows:
        if n not in APART and n != "forearm shell screw":
            raise ValueError(f"No place in the exploded picture for {n}")
    rows = [r for r in rows if r[0] in APART]
    moved = [(n, (m[0]+APART[n][0], m[1]), c) for n, _, m, c in rows]
    view = pic.look(48, 16)
    size = (1240, 1300)
    im, place = pic.shoot([(m, c) for _, m, c in moved], view, size)
    page = Image.new("RGB", (2150, size[1]+110), pic.PAPER)
    x = 330
    page.paste(im, (x, 0))
    marks = []
    for i, (n, m, _) in enumerate(moved):
        if APART[n][1]:
            q = place.spot(i)
            if q is None:
                raise ValueError(f"{n} is hidden in the exploded picture")
            marks.append((APART[n][1], (q[0]+x, q[1])))
    labelled(page, marks, x+140, x+size[0]-10)
    pic.bar(page, place, 20, (40, page.size[1]-24), 24)
    text(ImageDraw.Draw(page), (240, page.size[1]-36), "Not shown: three strings that open the hand and two that lead from the springs to the fingers. The next picture has them.", 24, anchor="lm")
    write(page, "exploded", out)


def cut(mesh, y):
    """What is left of a closed mesh behind the plane at y, seen from the thumb."""
    from collections import Counter
    m = m3.Manifold(m3.Mesh(np.asarray(mesh[0], np.float32), np.asarray(mesh[1], np.uint32)))
    if m.status() != m3.Error.NoError or m.is_empty():
        return mesh if mesh[0][:, 1].max() < y else None
    half = m.trim_by_plane((0., -1., 0.), -y)
    return None if half.is_empty() else solid(half)


def inside(out):
    """The strings and springs with the cover off, and a cut through the index."""
    one = Drawn("one")
    tiles = []
    view, scale, size = pic.look(90, 0), 13., (620, 760)
    for title, spool in (("Closed. Springs hold it, the servo is off", digits.CLOSED), ("Open. The servo pulls all strings", digits.OPEN), ("Pointing. The drum rests, only the index is pulled", digits.POINT)):
        now = digits.angles(spool)
        rows = picked(one.at(spool), ("hand back", "elbow", "forearm", "servo", "plug"))
        rows += [(tube(p), STRING if "spring" not in n else "#d8a23a") for n, p in hand_page.paths(now).items()]
        im, place = pic.shoot(rows, view, size, scale, (0, 5, -24))
        tiles.append((title, im, place))
    y = 10.2
    for title, spool in (("Cut through the index, closed", digits.CLOSED), ("The same, open", digits.OPEN)):
        now = digits.angles(spool)
        rows = []
        for n, _, m, c in one.at(spool):
            if "elbow" in n:
                continue
            m = cut(m, y)
            if m:
                rows.append((m, c))
        rows += [(tube(p), STRING if "spring" not in n else "#d8a23a") for n, p in hand_page.paths(now).items() if n.startswith("index")]
        im, place = pic.shoot(rows, pic.look(0, 0), (930, 860), 13., (-2, 0, -20))
        tiles.append((title, im, place))
    page = Image.new("RGB", (1900, 760+860+230), pic.PAPER)
    d = ImageDraw.Draw(page)
    spots = [(10, 60), (640, 60), (1270, 60), (10, 900), (955, 900)]
    for (title, im, place), (x, y0) in zip(tiles, spots):
        page.paste(im, (x, y0))
        text(d, (x+im.size[0]/2, y0-26), title, 22, True, "mm")
    pic.bar(page, tiles[0][2], 10, (40, 60+750), 24)
    x = 60
    for colour, words in ((STRING, "strings that open"), (COLOURS["gear"], "springs that close, and their strings"), (COLOURS["servo"], "servo"), (COLOURS["white"], "guides of PTFE"), (COLOURS["dark"], "hub, and soft TPU")):
        d.rectangle((x, page.size[1]-50, x+28, page.size[1]-22), fill=colour, outline=pic.INK)
        text(d, (x+40, page.size[1]-36), words, 24, anchor="lm")
        x += 40+pic.font(24).getlength(words)+44
    write(page, "inside", out)


def film(b, prop=None, boxes=()):
    """A function that draws one moment of a bench run, with down at the bottom."""
    one = Drawn("one")
    first = np.array(b.rows[0].get("supports", []), float).reshape(-1, 3)

    def frame(t, size=(440, 440), scale=4.4, view=CORNER, middle=(-4, 0, -26), without=("elbow",)):
        r = min(b.rows, key=lambda r: abs(r["t"]-t))
        rows = picked(one.at(angles=dict(zip(hand_page.JOINTS, r["hand"]))), without)
        carry = np.array(r["carriage"], float)
        rows = [((m[0]+carry, m[1]), c) for m, c in rows]
        if prop:
            rows.append((put(prop_mesh(prop), (np.array(r["turn"]).reshape(3, 3), np.array(r["prop"])+carry)), PROP))
        for (lo, hi), a, z in zip(boxes, np.array(r.get("supports", first), float).reshape(-1, 3) if len(first) else np.zeros((len(boxes), 3)), first if len(first) else np.zeros((len(boxes), 3))):
            rows.append((brick(np.add(lo, a-z), np.add(hi, a-z)), POST))
        down = np.array(r["down"], float)
        v = np.cross(down, (0, 0, -1.))
        s, c = np.linalg.norm(v), -down[2]
        if s > 1e-6:
            v /= s
            k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            turn = np.eye(3)+s*k+(1-c)*k@k
        else:
            turn = np.eye(3)
        rows = [((m[0]@turn.T, m[1]), c) for m, c in rows]
        return pic.shoot(rows, view, size, scale, turn@(np.array(middle, float)+carry))
    return frame


def moves(out):
    """Moments of the virtual bench, good and bad."""
    links = bench.table()
    b, ok, marks = hand_page.scene_show(links)
    at = {s: t for t, s in marks}
    rod = bench.PROPS["rod"]
    f = film(b, rod, bench.posts(rod, bench.spot_for(rod)[1]))
    bare = film(b)
    tiles = [("Hangs half open", bare(.7)), ("Shows its palm", bare(at["Points"]-.05)), ("Points", bare(at["Opens and comes closer"]-.05)),
             ("Closes around a rod", f(at["Lifts it"]-.05)), ("Holds 10 g with the servo off", f(at["Puts it back"]-.05, middle=(-4, 0, -42))), ("Has let go again", f(at["Backs off"]-.05))]
    k = bench.held_out()[1][2]
    g, r1 = bench.grasp(links, **k)
    on = bench.tabletop(k["prop"], bench.spot_for(k["prop"], k["offset"])[1]+np.array([-.6, 0, 0]))
    high = max(np.linalg.norm(r["carriage"]) for r in g.rows)
    late = [r["t"] for r in g.rows if np.linalg.norm(r["carriage"]) > high-.5][-1]
    h, r2 = bench.retain(links, bench.PROPS["ball"], "hanging", friction=.3)
    wall = ((-60, -30, -33), (-19.2, 30, -20))
    j, push, _ = hand_page.scene_obstacle(links, wall, 0., "open")
    if not ok or r1["ok"] or r2["ok"]:
        raise ValueError("The bench says something else than the words in this picture. Look at both again")
    slips = [r["t"] for r in h.rows if np.linalg.norm(np.subtract(r["prop"], h.rows[0]["prop"])) > 12]
    tiles += [("FAILS: a block twists in the grip", film(g, k["prop"], on)(late, middle=(-20, 0, -34), view=pic.look(-40, 14))), ("FAILS: a smooth ball slips out", film(h, bench.PROPS["ball"])(slips[0] if slips else h.rows[-1]["t"])),
              ("Blocked: lets go after 0.5 s", film(j, None, [wall])(.8, view=pic.look(-30, 14)))]
    w, h_, top = 460, 440, 60
    page = Image.new("RGB", (3*w+20, 3*(h_+top)+20), pic.PAPER)
    d = ImageDraw.Draw(page)
    for i, (title, (im, place)) in enumerate(tiles):
        x, y = 10+(i % 3)*w, (i//3)*(h_+top)
        page.paste(im, (x+(w-im.size[0])//2, y+top))
        text(d, (x+w/2, y+32), title, 23, True, "mm", STRING if title.startswith("FAILS") else pic.INK)
    pic.bar(page, tiles[0][1][1], 20, (30, top+h_-10), 22)
    write(page, "moves", out)


def first(out):
    """What to print before a whole hand."""
    rows = {n: kit.mesh(s) for n, _, s, _ in hand_first.everything()}
    p, f = rows["finger rig"]
    rows["finger rig"] = p*[1, -1, -1], f                       # used upside down, so that the string hangs down
    tiles = [("socket with flange", "Socket", 40), ("peg", "Peg", 40), ("hinge ladder", "Hinge ladder", 30), ("finger rig", "Finger rig", 40), ("hub turned -9 deg", "Hub, one of six", 35), ("rod stand", "Posts for the rod", 30)]
    w, h = 460, 420
    page = Image.new("RGB", (3*w+20, 2*(h+60)+10), pic.PAPER)
    d = ImageDraw.Draw(page)
    for i, (n, title, az) in enumerate(tiles):
        im, place = pic.shoot([(rows[n], COLOURS["shell"])], pic.look(az, 28), (w-20, h), margin=.12)
        x, y = 20+(i % 3)*w, (i//3)*(h+60)
        page.paste(im, (x, y+56))
        text(d, (x+w/2-10, y+32), title, 26, True, "mm")
        pic.bar(page, place, 5 if n == "hub turned -9 deg" else 10, (x+16, y+56+h-14), 22)
    write(page, "first", out)


ALL = dict(hands=hands, kibi=kibi, exploded=exploded, inside=inside, moves=moves, first=first)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("which", nargs="*", metavar="PICTURE", help=", ".join(ALL))
    p.add_argument("--out", type=Path, default=HERE)
    a = p.parse_args(argv)
    if bad := set(a.which)-set(ALL):
        p.error(f"no picture called {', '.join(sorted(bad))}. There are {', '.join(ALL)}")
    for name in a.which or ALL:
        ALL[name](a.out)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
