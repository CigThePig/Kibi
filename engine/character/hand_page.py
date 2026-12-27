"""One page that plays what the virtual bench did with the moving hand, failures included. It opens offline, also on a phone.

    python engine/character/hand_page.py                     runs/hands/Hand.html, in about a minute

The parts are those of the drawing, and every movement is the one that MuJoCo worked out. The page moves nothing by itself.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import digits
import hand_bench as bench
import hand_command
import show
import tendons
from hands import E, F, I, KNOTS, KNOT_Z, S, T

PAGE = Path(__file__).with_name("hand_page.html")
STEP_S = .04                    # s between two pictures
JOINTS = [n for n, *_ in digits.joints("one")]


# --- where strings and springs run ---------------------------------------------

def paths(at, h=None, fine=14.):
    """Every string of a right hand as a line of points in its frame, for the angles of its joints in deg. Drawn on the way that mechanism.py works with."""
    h = h or digits.model()
    e, out = E, {}
    ax, az = e["axis"]
    q = {"index": math.radians(at["index_knuckle"]), "group": math.radians(at["fingers_knuckle"])}
    turn, drum = math.radians(at["spool"]), math.radians(at["spool"]+at["drum"])
    k = np.array(F["knuckle"], float)
    arc = lambda c, r, a, b, y: [(c[0]+r*math.cos(v), y, c[1]+r*math.sin(v)) for v in np.linspace(a, b, max(2, int(abs(math.degrees(b-a))/fine)+2))]

    def from_eye(digit):
        """From the eye around the knuckle to the knot on the back of the finger."""
        x, y, z = e["eye"][digit]
        way, r, py = h.leaves(digit), h.arm[digit], e["pull_y"][digit]
        w = np.linalg.norm(k-[x, z])
        free = math.sqrt(w*w-r*r)
        on = np.array([x-free*math.sin(way), z-free*math.cos(way)])
        a, b = math.atan2(*(on-k)[::-1]), -math.pi/2-q[digit]
        b -= 2*math.pi*(b > a)
        return [(x, y, z), (x, y, z-1.4), *arc(k, r, a, b, py)]
    end = lambda digit, p: (k[0]+p[0]*math.cos(q[digit])+p[1]*math.sin(q[digit]), e["pull_y"][digit], k[1]-p[0]*math.sin(q[digit])+p[1]*math.cos(q[digit]))
    y = e["string_y"]["index"]
    out["index string"] = [(ax+e["crank"]*math.sin(turn), y, az-e["crank"]*math.cos(turn)), *from_eye("index"), end("index", (-F["radius"][0]+.4, KNOT_Z))]
    x, _, z = e["eye"]["group"]
    y, w = e["string_y"]["group"], np.array([x-ax, z-az])
    side = math.atan2(w[1], w[0])+math.acos(h.drum/np.linalg.norm(w))
    knot = math.radians(KNOTS[0])+drum
    out["group string"] = [*(arc((ax, az), h.drum, knot, side, y) if knot > side else arc((ax, az), h.drum, side, side, y)), *from_eye("group"), end("group", (-F["radius"][0]+.4, KNOT_Z))]
    lift = math.radians(T["lever_closed_deg"]-at["thumb"])
    tx, ty, tz = T["hinge"]
    y = e["string_y"]["thumb"]
    out["thumb string"] = [(tx, ty-T["lever"]*math.cos(lift), tz+T["lever"]*math.sin(lift)), *arc((ax, az), h.drum, math.pi, max(math.radians(KNOTS[1])+drum, math.pi+.01), y)]
    for digit, y in S["y"].items():
        hx, hz = S["hook"]
        c, s = math.cos(q[digit]), math.sin(q[digit])
        out[f"{digit} spring string"] = [(S["axis_x"], y, S["rod_z"]-16.1), (S["axis_x"], y, S["exit_z"]), (k[0]+hx*c+hz*s, y, k[1]-hx*s+hz*c)]
    return {n: np.array(v, float) for n, v in out.items()}


# --- what is shown -------------------------------------------------------------

def scene_show(links):
    """Everything in one go: hanging, a wave with the fingers, pointing, then a rod from its posts and back."""
    prop = bench.PROPS["rod"]
    q, spot = bench.spot_for(prop)
    away = np.array([34., 0, 0])
    b = bench.Bench(links, prop=prop, spot=spot+[-.6, 0, 0], support=bench.posts(prop, spot))
    hand = hand_command.Hand("one")
    b.d.qpos[0:3] = away*bench.MM
    b.d.ctrl[1:4] = away*bench.MM
    bench.mujoco.mj_forward(b.m, b.d)
    now = lambda: b.d.time
    follow = lambda t: hand.at(now())
    marks = []

    def do(says, what=None, wait=.35, opening=None, move=None, seconds=None):
        marks.append((round(now(), 2), says))
        t = hand.ask(what, opening, seconds, now=now())-now() if what else 0.
        long = max(t, 0.)+wait
        b.run(long, follow, (lambda u: move[0]+(move[1]-move[0])*bench.soft(u, 0, long)) if move is not None else None)
    do("Hangs half open", "relax", .5)
    for _ in range(2):
        do("Waves with its fingers", "open", .15)
        do("Waves with its fingers", "to", .1, .35, seconds=.35)
    do("Shows its palm", "present", .5)
    do("Points", "point", .8)
    do("Opens and comes closer", "open", .9, move=(away, np.zeros(3)))
    do("Closes around a rod of 14 mm and 10 g", "grasp", .7, seconds=.7)
    do("Lifts it", None, 1., move=(np.zeros(3), np.array([0, 0, 40.])))
    do("Holds it, with its servo switched off", None, 1.5, move=(np.array([0, 0, 40.]), np.array([0, 0, 40.])))
    do("Puts it back", None, 1.2, move=(np.array([0, 0, 40.]), np.zeros(3)))
    do("Lets go softly", "release", .3)
    do("Backs off", None, .8, move=(np.zeros(3), away))
    do("Hangs half open", "relax", .5)
    late = b.rows[-20:]
    ok = all(any(n.startswith("support") for n in r["push"]) and not any(not n.startswith("support") for n in r["push"]) for r in late)
    lifted = [r for r in b.rows if r["carriage"][2] > 39.5]
    ok = ok and all(len([n for n in r["push"] if not n.startswith("support")]) >= 2 and not any(n.startswith("support") for n in r["push"]) for r in lifted)
    return b, ok, marks


def scene_obstacle(links, box, start, what, then=None):
    """Something stands in the way."""
    b = bench.Bench(links, obstacle=box)
    b.pose(start)
    hand = hand_command.Hand("one")
    hand.plan = [(-1., -.5, 0., start)] if start else []
    b.run(.3, lambda t: hand.at(b.d.time))
    marks = [(0., "Something is in the way")]
    hand.ask(what, now=b.d.time)
    asked = b.d.time
    amps = digits.currents()

    def follow(t):
        if then and hand.feel(amps["jammed"] if abs(b.d.actuator_force[b.servo])*1e3 > 1.5*b.rig.servo["rated"] else amps["moving"], b.d.time) and len(marks) < 2:
            marks.append((round(b.d.time, 2), then))
        return hand.at(b.d.time)
    b.run(2.2, follow)
    return b, max(sum(r["push"].values()) for r in b.rows if r["t"] > asked+.6), marks


def scenes():
    """(title, what it says, did it work, bench, what the prop is, supports, marks)."""
    links, P = bench.table(), bench.PROPS
    out = []

    def add(title, says, ok, b, prop=None, boxes=(), marks=(), tag="works"):
        out.append(dict(title=title, says=says, ok=bool(ok), tag=tag if ok else "fails", bench=b, prop=prop, boxes=[[list(map(float, c)) for c in v] for v in boxes], marks=list(marks)))
    b, ok, marks = scene_show(links)
    add("All in one", "One run without a cut. Springs close the hand, and its one servo opens it.", ok, b, P["rod"], bench.posts(P["rod"], bench.spot_for(P["rod"])[1]), marks)
    b, r = bench.retain(links, P["rod"], "palm down", friction=.3)
    add("Turned upside down", "A rod is laid into the open palm, the hand closes and turns over. With a friction of only 0.3, about that of smooth plastic.", r["ok"], b, P["rod"])
    k = bench.held_out()[1][2]
    b, r = bench.grasp(links, **k)
    on = bench.tabletop(k["prop"], bench.spot_for(k["prop"], k["offset"])[1]+np.array([-.6, 0, 0]))
    add("A block it was not tuned for", f"This test was written down before the first hand was drawn. The hand keeps the block, but the block twists by {r['lift']['tilt_deg']:.0f}° and slides by {r['lift']['slip_mm']:.0f} mm. 20° and 3 mm are allowed.", r["ok"], b, k["prop"], on)
    b, r = bench.retain(links, P["ball"], "hanging", friction=.3)
    add("A foam ball", "24 mm is too big for these fingers, unless the ball is grippy. With a friction of 0.3 it slips out.", r["ok"], b, P["ball"])
    b, r = bench.grasp(links, P["rod"], offset=(-1.5, 0, 1), flat=True)
    add("Put back on flat posts", "The grip holds. But without a notch the rod rolls off after the hand has let go.", r["ok"], b, P["rod"], bench.posts(P["rod"], bench.spot_for(P["rod"], (-1.5, 0, 1))[1], True))
    wall = ((-12, 7.2, -60), (-7, 13.2, -34))
    b, push, marks = scene_obstacle(links, wall, digits.OPEN, "grasp")
    add("The index is held back", f"The others close all the same. The index pushes with {push:.2f} N, as much as {push/9.81e-3:.0f} g weigh.", push < 3, b, None, [wall], marks, "harmless")
    wall = ((-60, -30, -33), (-19.2, 30, -20))
    b, push, marks = scene_obstacle(links, wall, 0., "open", "The servo draws too much current and lets go")
    add("It cannot open", f"Something blocks every finger. They push with {push:.1f} N in all for half a second, then the servo lets go.", push < 6, b, None, [wall], marks, "harmless")
    b = bench.Bench(links, rig=tendons.Rig(broken=("index string",)))
    hand = hand_command.Hand("one")
    hand.ask("open", now=.3)
    b.run(1.6, lambda t: hand.at(b.d.time))
    add("A string breaks", "The index stays shut, held by nothing but its spring. The rest still works.", True, b, marks=[(0., "The string of the index is gone")], tag="harmless")
    b = bench.Bench(links)
    b.pose(digits.OPEN)
    b.run(.5, lambda t: digits.OPEN)
    b.let_go()
    b.run(1.2)
    add("The power goes", "If the gears turn easily, the hand falls shut softly. With stiff gears it stays open. The maker does not say which it is.", True, b, marks=[(0., "Held open"), (.5, "No power any more")], tag="harmless")
    return out


def recorded(s):
    """One scene as whole numbers: joints in 1/100 deg, places in 1/100 mm, the turn of the prop and the way down in 1/30000."""
    b, every = s["bench"], round(STEP_S/bench.STEP/bench.EVERY)
    rows = b.rows[::every]
    first = np.array(b.rows[0].get("supports", []), float).reshape(-1, 3)
    table = []
    for r in rows:
        now = dict(zip(JOINTS, r["hand"]))
        line = [v*100 for v in r["hand"]]+[v*100 for v in r["carriage"]]+[v*3e4 for v in r["down"]]
        if "prop" in r:
            line += [max(-300., min(300., v))*100 for v in r["prop"]]+[v*3e4 for v in r["turn"]]
        for n, p in paths(now).items():
            broken = n in b.rig.broken
            line += list(np.clip(np.array(resampled(p)).ravel(), -300, 300)*(0 if broken else 100))
        line += list(((np.array(r.get("supports", []), float).reshape(-1, 3)-first)*100).clip(-30000, 30000).ravel())
        table.append(line)
    push = [[round(sum(v for n, v in r["push"].items() if not n.startswith("support") and bench.contact_of(n) != "palm"), 2), round(r["torque"], 1), int(r["on"])] for r in rows]
    return dict(title=s["title"], says=s["says"], ok=s["ok"], tag=s["tag"], step=STEP_S, samples=len(rows), columns=len(table[0]), data=show.pack16(np.array(table)), prop=s["prop"], boxes=s["boxes"], marks=s["marks"], notes=push, asked=[round(r["asked"], 1) for r in rows])


POINTS = 12                                                     # of every string


def resampled(p):
    """The same line with POINTS points, evenly along it but with its first and last."""
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    t = np.linspace(0, d[-1], POINTS)
    return np.stack([np.interp(t, d, p[:, i]) for i in range(3)], 1)


def everything(out):
    robot = body.build(["character", "hands.right=one"])
    top = robot.dims["tip"][1][2]-I["palm_z"]
    rows = [r for r in body.solids(robot) if digits.carrier(r.link) == "right_forearm" and r.kind != "provisional" and r.name != "right elbow bolt"]
    parts, mesh = show.geometry(robot, rows)
    free = body.free_hands(robot)
    joints = [dict(name=j.name.partition("_")[2], parent=j.parent.partition("_")[2], child=j.child.partition("_")[2], at=[float(v) for v in j.at], axis=list(map(float, j.axis))) for j in free.joints if j.child.startswith("right_") and j.child.partition("_")[2] in digits.LINKS]
    if [j["name"] for j in joints] != JOINTS:
        raise ValueError("The joints of the body and of the bench come in another order")
    for p in parts:
        p["link"] = p["link"].partition("_")[2]
    data = dict(parts=[{k: p[k] for k in ("name", "link", "module", "mesh", "flip", "colour", "grams", "note", "kind", "big")} for p in parts], joints=joints, top=top, colours=view_colours(), mesh=mesh, points=POINTS, strings=list(paths(dict.fromkeys(JOINTS, 0.))),
                rated=digits.model().servo["rated"], scenes=[recorded(s) for s in scenes()])
    text = json.dumps(data, separators=(",", ":"), default=float).replace("<", "\\u003c")
    page = PAGE.read_text(encoding="utf-8")
    if page.count("/*DATA*/null") != 1:
        raise ValueError("hand_page.html has lost the place for its data")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    (out/"Hand.html").write_text(page.replace("/*DATA*/null", text), encoding="utf-8")
    return out/"Hand.html", data


def view_colours():
    import cad
    return cad.sd.COLOURS


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"hands")
    path, data = everything(p.parse_args(argv).out)
    print(f"{path}: {path.stat().st_size/1e6:.1f} MB")
    for s in data["scenes"]:
        print("ok  " if s["ok"] else "FAIL", s["title"], f"{(s['samples']-1)*s['step']:.1f} s.", s["says"])


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
