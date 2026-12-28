"""One moving hand on a simulated bench: does it close, open, point and hold things, with nothing but contact?

    python engine/character/hand_bench.py                       every test of design/hands/requirements.json, about a minute
    python engine/character/hand_bench.py --only lift --out runs/hands
    python engine/character/hand_bench.py --held-out            the frozen cases, for a final design

The hand stands still in the picture and gravity turns around it, which is the same as turning the hand. It moves on a stiff carriage. A prop is a
free body from the first moment to the last: it is never glued to anything and never put somewhere else. Where a support carries it before the
grip, the trace says until when. Contacts are those of simple shapes that lie inside the drawn ones, and their friction is assumed.

What this cannot show: how soft TPU really grips, whether a printed pin binds, or how a real servo sags.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import functools
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import re
import sys
import time

import mujoco
import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import digits
import hand_command
import mass
import tendons
from hands import EDGE, F, I, K, P, T, spans
from mechanism import RANGES, RULES, Hand
from tendons import MM, fmt

B, PROPS = RULES["bench"], {k: v for k, v in RULES["props"].items() if k != "note"}
KEPT = Path(__file__).resolve().parents[2]/"design"/"hands"/"bench.json"
STEP = 2e-4                     # s
EVERY = 50                      # steps between two samples of a trace, so 10 ms
G = 9.81
DOWN = {"hanging": (0, 0, -1), "forward, thumb up": (0, -1, 0), "forward, thumb down": (0, 1, 0), "palm up": (1, 0, 0), "palm down": (-1, 0, 0)}         # where down is in the frame of a right hand
START = .35                     # mm that a prop may be pressed into the skin or the posts when a test begins
FINGERS = ("index1", "index2", "fingers1", "fingers2")


@functools.lru_cache(maxsize=1)
def table():
    """Weight and inertia of every moving link, from the drawn parts."""
    robot = body.build(["character", "hands=one"])
    return {k.removeprefix("right_"): v for k, v in mass.table(robot)["links"].items() if k.startswith("right_") and k.rpartition("_")[2] in digits.LINKS}


def shapes(link):
    """Simple shapes for contacts: (name, xml). Fingers are capsules, the palm a block with the soft ball of the thumb in front of it."""
    cap = lambda name, a, b, r: (name, f'type="capsule" fromto="{fmt((*a, *b), MM)}" size="{r*MM:.6g}"')
    block = lambda name, lo, hi: (name, f'type="box" pos="{fmt((np.add(lo, hi)/2), MM)}" size="{fmt((np.subtract(hi, lo)/2), MM)}"')
    if link == "forearm":
        (x0, x1), (y0, y1) = P["x"], P["y"]
        (hx, hz), r = K["at"], K["radius"]
        a, b = y0+1.5+r, y1-1.5-r
        return [block("palm", (x0, y0, P["low"]), (x1, y1, P["neck_z"])), block("skin", (x0-P["skin"], y0+1.5, P["low"]+.6), (x0, y1-1.5, P["neck_z"]-.3)),
                *[cap(f"ball of the thumb {i}", (hx, y, hz), (hx, z, hz), r) for i, (y, z) in enumerate([(a, b)])], block("ball of the thumb front", (hx-r+.8, y0+2.3, hz-r*.6), (hx, y1-2.3, hz+r*.6))]
    if link == "thumb":
        t = math.radians(T["rest_deg"])
        a = np.array([0, T["aside"], -3.2])
        return [cap("thumb", a, a+np.array([0, math.sin(t), -math.cos(t)])*(T["long"]-3.2), T["radius"])]
    if link in FINGERS:
        digit, half = ("index" if link.startswith("index") else "group"), int(link[-1])-1
        r = F["radius"][half]
        out = []
        for i, ((y0, y1), short) in enumerate(spans(digit)):
            y = (y0+y1)/2
            long = F["inner"] if not half else F["outer"]-short
            out.append(cap(f"{link} {i}" if digit == "group" else link, (0, y, 0), (0, y, -long), min(r, (y1-y0)/2)))
        return out
    return []


def prop_xml(prop, spot, turned):
    """A prop as a free body. spot is where its middle starts, in mm in the frame of the hand."""
    m, s = prop["mass_g"]*1e-3, np.array(prop["size"], float)*MM
    if prop["shape"] == "cylinder":
        r, l = s[0]/2, s[1]
        shape, i = f'type="cylinder" size="{r:.6g} {l/2:.6g}" zaxis="0 1 0"', (m*(3*r*r+l*l)/12, m*r*r/2, m*(3*r*r+l*l)/12)
    elif prop["shape"] == "sphere":
        r = s[0]/2
        shape, i = f'type="sphere" size="{r:.6g}"', (.4*m*r*r,)*3
    else:
        a, b, c = s[0], s[2], s[1]                              # its long side lies across the hand
        shape, i = f'type="box" size="{a/2:.6g} {b/2:.6g} {c/2:.6g}"', (m*(b*b+c*c)/12, m*(a*a+c*c)/12, m*(a*a+b*b)/12)
    t = math.radians(turned)/2
    return (f'<body name="prop" pos="{fmt(spot, MM)}" quat="{math.cos(t):.8g} 0 0 {math.sin(t):.8g}"><freejoint name="prop"/><inertial pos="0 0 0" mass="{m:.6g}" diaginertia="{fmt(i)}"/>'
            f'<geom name="prop" {shape} rgba=".9 .45 .4 1"/></body>')


def model(links, prop=None, spot=(0, 0, 0), turned=0., down="hanging", friction=None, support=None, obstacle=None, swing=False, step=STEP, rig=None, length=None):
    """The bench as text. support and obstacle are (lowest corner, highest corner) boxes in mm."""
    rig = rig or tendons.Rig()
    mu = friction if friction is not None else RANGES["prop_friction"][1]
    g = np.array(DOWN[down], float)*G
    out = [f'<mujoco model="hand bench"><compiler angle="radian" autolimits="true" inertiafromgeom="false" balanceinertia="true" boundmass="1e-7" boundinertia="1e-12"/><option timestep="{step}" gravity="{fmt(g)}" integrator="implicitfast" cone="elliptic" impratio="20" iterations="100" tolerance="1e-12"/>',
           '<default><geom contype="0" conaffinity="0" condim="4"/></default><worldbody>']
    for name, box in {**{f"support {i}": b for i, b in enumerate(support or [])}, **({"obstacle": obstacle} if obstacle else {})}.items():
        lo, hi = np.array(box, float)
        mid = (lo+hi)/2
        out.append(f'<body name="{name}" mocap="true" pos="{fmt(mid, MM)}"><geom name="{name}" type="box" size="{fmt((hi-lo)/2, MM)}" rgba=".7 .8 .9 .5"/></body>')
    drive = '<joint name="{0}" type="{1}" axis="{2}" armature="{3}" damping="{4}"/>'
    out.append('<body name="carriage">'+"".join(drive.format(n, "slide", a, 5, 900) for n, a in (("move x", "1 0 0"), ("move y", "0 1 0"), ("move z", "0 0 1"))))
    if swing:
        out.append(f'<joint name="elbow" type="hinge" axis="0 1 0" pos="0 0 {(I["palm_z"]+55)*MM:.6g}" armature="0.01" damping="0.6"/>')
    out.append('<inertial pos="0 0 0" mass="0.05" diaginertia="1e-5 1e-5 1e-5"/>')
    children = {}
    for name, parent, child, at, axis, limits, closed in digits.joints("one"):
        children.setdefault(parent, []).append((name, child, at, axis, limits))

    def link(name):
        if name != "forearm":
            row = links[name]
            m, p, i = row["mass_g"]*1e-3, np.array(row["centre_mm"])*MM, np.array(row["inertia_kgm2"])
            i = i-m*((p@p)*np.eye(3)-np.outer(p, p))
            out.append(f'<inertial pos="{fmt(p)}" mass="{m:.6g}" fullinertia="{fmt((i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]))}"/>')
        out.extend(f'<geom name="{n}" {x} rgba="{".95 .95 .93 1" if n != "skin" and "ball" not in n else ".3 .3 .33 1"}"/>' for n, x in shapes(name))
        out.extend(rig.sites(name))
        for joint, child, at, axis, limits in children.get(name, []):
            out.append(f'<body name="{rig.name(child)}" pos="{fmt(at, MM)}">{rig.joint(joint, axis, limits)}')
            link(child)
            out.append('</body>')
    link("forearm")
    out.append('</body>')
    if prop:
        out.append(prop_xml(prop, spot, turned))
    out.append('</worldbody><contact>')
    touch = [n for l in ("forearm", "thumb", *FINGERS) for n, _ in shapes(l)]
    if prop:
        rub = f'condim="4" friction="{mu} {mu} {mu*.0008:.6g} 0.0001 0.0001" solref="0.004 1" solimp="0.9 0.98 0.0005"'
        out += [f'<pair geom1="{n}" geom2="prop" {rub}/>' for n in touch]
        out += [f'<pair geom1="support {i}" geom2="prop" condim="4" friction="0.3 0.3 0.0003 0.0001 0.0001" solref="0.004 1"/>' for i in range(len(support or []))]
    if obstacle:
        out += [f'<pair geom1="{n}" geom2="obstacle" condim="3" friction="0.3 0.3 0.0001 0.0001 0.0001" solref="0.004 1"/>' for n in touch if n.startswith(("index", "fingers", "thumb"))]
    out.append('</contact><tendon>'+"".join(rig.tendons(length))+'</tendon><equality>'+"".join(rig.wires())+'</equality><actuator>'+rig.servo_xml())
    out += [f'<position name="{n}" joint="{n}" kp="50000"/>' for n in ("move x", "move y", "move z")]+(['<position name="elbow" joint="elbow" kp="60"/>'] if swing else [])
    out.append('</actuator></mujoco>')
    return "\n".join(out)


class Bench:
    """A bench with a hand in its closed pose. Everything else is asked for step by step, and written down."""

    def __init__(self, links, servo_on=True, **k):
        rig = k.pop("rig", None) or tendons.Rig(**k.pop("assumed", {}))
        text = model(links, rig=rig, length=1., **k)
        m = mujoco.MjModel.from_xml_string(text)
        d = mujoco.MjData(m)
        for name, q in rig.closed().items():
            d.qpos[m.joint(name).qposadr[0]] = q
        mujoco.mj_forward(m, d)
        self.long = float(d.ten_length[m.tendon(rig.name("index string")).id]) if "index string" not in rig.broken else None        # tied off in the closed hand, as it is on the real one
        self.m = mujoco.MjModel.from_xml_string(model(links, rig=rig, length=self.long, **k))
        self.d = mujoco.MjData(self.m)
        self.rig, self.rows, self.notes, self.on, self.down = rig, [], [], servo_on, np.array(DOWN[k.get("down", "hanging")], float)
        self.q = {n: self.m.joint(rig.name(n)).qposadr[0] for n, *_ in digits.joints("one")}
        self.v = {n: self.m.joint(rig.name(n)).dofadr[0] for n in self.q}
        self.servo = self.m.actuator(rig.name("spool")).id
        self.prop = self.m.body("prop").id if k.get("prop") else None
        self.pose(digits.CLOSED)

    def possible(self):
        """Two solid things cannot start in the same place. Such a start throws the prop out or wedges it, and either says nothing about the hand."""
        deep = [(-c.dist*1e3, self.m.geom(c.geom1).name, self.m.geom(c.geom2).name) for c in (self.d.contact[i] for i in range(self.d.ncon)) if c.dist < -START*MM]
        if deep:
            raise ValueError("This start is impossible: "+", ".join(f"{b} is {d:.1f} mm inside {a}" for d, a, b in deep))

    def pose(self, turn, **stuck):
        """Start with the hand somewhere on its way. Only before the first step."""
        for name, deg in digits.angles(turn, **stuck).items():
            self.d.qpos[self.q[name]] = math.radians(deg)
        self.d.ctrl[self.servo] = math.radians(turn)
        mujoco.mj_forward(self.m, self.d)

    def let_go(self, on=False):
        """The servo without pulses or without power: only its friction and its gears are left."""
        self.on = on
        gain = self.m.actuator_gainprm[self.servo], self.m.actuator_biasprm[self.servo]
        if not hasattr(self, "_gain"):
            self._gain = [g.copy() for g in gain]
        for g, was in zip(gain, self._gain):
            g[:] = was if on else 0

    def touching(self):
        """Push in N of every part of the hand on the prop, and of what else touches it."""
        out, f = {}, np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            names = self.m.geom(c.geom1).name, self.m.geom(c.geom2).name
            if "prop" in names or "obstacle" in names:
                mujoco.mj_contactForce(self.m, self.d, i, f)
                if f[0] > 1e-5:
                    n = next(n for n in names if n not in ("prop", "obstacle"))
                    out[n] = out.get(n, 0.)+float(f[0])
        return out

    def place(self):
        """The prop in the frame of the hand: middle in mm and its rotation."""
        o, R = self.d.body("carriage").xpos, self.d.body("carriage").xmat.reshape(3, 3)
        return R.T@(self.d.xpos[self.prop]-o)*1e3, R.T@self.d.xmat[self.prop].reshape(3, 3)

    def run(self, seconds, spool=None, move=None, elbow=None, each=None):
        """Go on for some time. spool(t) gives the State of the servo or an angle in deg, move(t) the place of the carriage in mm."""
        m, d, start = self.m, self.d, self.d.time
        n = round(seconds/m.opt.timestep)
        for i in range(n):
            t = (i+1)*m.opt.timestep
            if spool is not None:
                s = spool(t)
                if isinstance(s, hand_command.State):
                    if (s.pulse_us is not None) != self.on:
                        self.let_go(s.pulse_us is not None)
                    s = s.spool_deg
                d.ctrl[self.servo] = math.radians(s)
            if move is not None:
                d.ctrl[1:4] = np.asarray(move(t), float)*MM
            if elbow is not None:
                d.ctrl[4] = math.radians(elbow(t))
            if each:
                each(t)
            mujoco.mj_step(m, d)
            if not i % EVERY:
                self.note()
        if not np.isfinite(d.qpos).all() or abs(d.time-start-seconds) > 2*m.opt.timestep:
            raise ValueError("The simulated hand broke off, so it says nothing")

    def note(self):
        d = self.d
        row = dict(t=round(d.time, 4), hand=[float(np.degrees(d.qpos[a])) for a in self.q.values()], asked=float(np.degrees(d.ctrl[self.servo])), on=self.on, torque=float(d.actuator_force[self.servo])*1e3, carriage=[float(v)*1e3 for v in d.qpos[:3]])
        if self.prop is not None:
            p, R = self.place()
            row.update(prop=[*map(float, p)], turn=[*map(float, R.ravel())])
        if self.m.nmocap:
            row["supports"] = [[float(v)*1e3 for v in p] for p in d.mocap_pos]
        row["down"] = [round(float(v)/G, 5) for v in self.m.opt.gravity]
        row["push"] = self.touching()
        self.rows.append(row)

    def series(self, key):
        return np.array([r[key] for r in self.rows])


def soft(t, a, b):
    return hand_command.soft((t-a)/(b-a))


# --- the tests -----------------------------------------------------------------

def held(rows, first):
    """What keeps a prop from counting as held between two samples: slip and tilt in the frame of the hand, and contacts."""
    p, R = np.array([r["prop"] for r in rows]), np.array([r["turn"] for r in rows]).reshape(-1, 3, 3)
    p0, R0 = np.array(first["prop"]), np.array(first["turn"]).reshape(3, 3)
    slip = float(np.linalg.norm(p-p0, axis=1).max())
    axis = R0[:, 1]                                             # along the prop. Rolling around it is no tilt
    tilt = float(np.degrees(np.arccos(np.clip([abs((r@R0.T@axis)@axis) for r in R], -1, 1))).max())
    count = [len({contact_of(n) for n in r["push"] if not n.startswith("support")}) for r in rows]
    alone = not any(n.startswith("support") for r in rows for n in r["push"])
    seconds = rows[-1]["t"]-rows[0]["t"]                        # a trace that ends early proves nothing
    return dict(**({"fell": True} if slip > 100 else {}), slip_mm=round(min(slip, 100.), 2), tilt_deg=round(tilt, 1), contacts=int(min(count)), only_the_hand=alone, seconds=round(seconds, 2), least_push_n=round(min((sum(r["push"].values()) for r in rows), default=0.), 3),
                ok=bool(slip <= B["slip_mm"] and tilt <= B["tilt_deg"] and min(count) >= B["contacts"] and alone and seconds >= B["hold_s"]-2.5*EVERY*STEP))


def contact_of(name):
    """The palm with its skin and the ball of the thumb are one side of a grip, and every finger is another."""
    return "palm" if name in ("palm", "skin") or name.startswith("ball") else name


def spot_for(prop, offset=(0, 0, 0)):
    """Where a prop has to be for the hand to close around it: against the palm and under the ball of the thumb. For things that no finger reaches there, as near as they get."""
    wide = prop["size"][0]
    found = Hand().placed(wide)
    q, x, z = found if found else (math.radians(F["close_deg"]), P["x"][0]-P["skin"]-wide/2, K["at"][1]-K["radius"]-wide/2)
    x, y, z = np.array([x, 0., z])+np.array(offset, float)
    if prop["shape"] != "box":                                  # nothing can start inside the palm or the ball of the thumb, so an offset ends where it touches
        r, (hx, hz) = wide/2, K["at"]
        x = min(x, P["x"][0]-P["skin"]-r)
        if abs(x-hx) < K["radius"]+r:
            z = min(z, hz-math.sqrt((K["radius"]+r)**2-(x-hx)**2))
    return q, np.array([x, y, z])


def turn_for(knuckle_deg):
    """The angle of the spool at which the fingers are open to a knuckle angle."""
    t = np.linspace(0, digits.OPEN, 551)
    p = digits.model().pose(np.radians(t))
    return float(np.interp(-math.radians(knuckle_deg), -p["index"], t))


def retain(links, prop, down="hanging", friction=None, offset=(0, 0, 0), turned=0., seconds=None, **k):
    """Test 1: somebody lays the prop into the hand while its palm is up. The fingers close on it, and then the hand turns within a second until down is where it is asked to be."""
    q, spot = spot_for(prop, offset)
    b = Bench(links, prop=prop, spot=spot, turned=turned, down="palm up", friction=friction, servo_on=False, **k)
    b.pose(turn_for(math.degrees(q)+0.)+1.5)
    b.possible()
    b.d.ctrl[b.servo] = 0.
    b.let_go()
    b.run(.5)
    settled = len(b.rows)-1
    start, end = (np.array(DOWN[n], float) for n in ("palm up", down))
    side = end if abs(start@end) < .5 else np.array([0., 0, -1])          # over the hanging hand, if it has to turn right round
    turn = math.acos(start@end)

    def tip(t):
        a = turn*soft(t, 0, 1.)
        way = start*math.cos(a)+side*math.sin(a) if turn else start
        b.m.opt.gravity[:] = G*way
    b.run(1.+(seconds or B["hold_s"]), each=tip)
    return b, dict(test="retain", down=down, **held(b.rows[settled:], b.rows[settled]))


def posts(prop, spot, flat=False):
    """Two posts under the ends of a prop, outside of the hand. A notch keeps a round prop from rolling off, unless the posts are flat."""
    r = prop["size"][0]/2
    half = prop["size"][-1]/2 if prop["shape"] != "sphere" else 0
    top, out = spot[2]-r, []
    for s in (1, -1):
        end = half+s*spot[1]                                    # how far it sticks out on this side
        if end < EDGE+2.5:
            return None
        near = max(EDGE+1.5, end-2.5)
        y = sorted((s*near, s*(near+3)))
        out.append(((spot[0]-9, y[0], top-14), (spot[0]+9, y[1], top)))
        if not flat:
            out += [((spot[0]+a, y[0], top), (spot[0]+b, y[1], top+.4*r)) for a, b in ((-r-2.5, -r-.6), (r+.6, r+2.5))]
    return out


def tabletop(prop, spot):
    """A table on which a prop lies while the hand comes from above with its palm down. For things too short to stick out of the hand."""
    x = spot[0]-prop["size"][0]/2
    return [((x-6, -60, spot[2]-60), (x, 60, spot[2]+60))]


def grasp(links, prop, friction=None, offset=(0, 0, 0), turned=0., carry=True, flat=False, back=True, **k):
    """Tests 2 to 4 in one go: close around a prop on two posts or on a table, lift it, carry it aside, put it back and let go. Everything goes through the command layer.

    carry=False ends after test 2. back=False still puts the prop back, but only tests 2 and 3 count."""
    q, spot = spot_for(prop, offset)
    if turned:                                                  # it lies askew, so only one of its ends can touch the palm. Notches would keep it from turning
        spot, flat = np.array([spot[0]-(EDGE-1.5)*math.sin(math.radians(abs(turned))), spot[1], min(spot[2], K["at"][1]-K["radius"]-prop["size"][0]/2-.1)]), True
    on, up_, aside_ = posts(prop, spot, flat), np.array([0, 0, 1.]), np.array([1., 0, 0])
    table_ = on is None
    if table_:                                                  # the palm looks down, so up is where its back is
        on, up_, aside_ = tabletop(prop, spot+np.array([-.6, 0, 0])), np.array([1., 0, 0]), np.array([0, 0, 1.])
        k["down"] = "palm down"
    b = Bench(links, prop=prop, spot=spot+np.array([-.6, 0, 0]), turned=turned, friction=friction, support=on, **k)
    b.pose(digits.OPEN)
    b.possible()
    hand = hand_command.Hand("one")
    hand.plan, hand.name = [(-1., -.5, 0., digits.OPEN)], "open"
    clock = b.d.time
    now = lambda: b.d.time-clock
    follow = lambda t: hand.at(now())
    b.run(.3, follow)
    hand.ask("grasp", seconds=.7, now=now())
    b.run(1.4, follow)
    out = dict(test="grasp", support="table" if table_ else "flat posts" if flat else "notched posts")
    before = len(b.rows)-1
    # Test 2: the support sinks away.
    top = [b.d.mocap_pos[i].copy() for i in range(len(on))]

    def sink(t):
        for i, p in enumerate(top):
            b.d.mocap_pos[i] = p-60*MM*up_*soft(t, 0, .5)
    if not carry:
        b.run(.6, follow, each=sink)
        first = len(b.rows)-1
        b.run(B["hold_s"], follow)
        out["close"] = held(b.rows[first:], b.rows[before])
        return b, dict(out, ok=out["close"]["ok"])
    # Tests 3 and 4: the support stays, and the hand goes up, aside and back.
    up, aside = B["lift_mm"], 30.
    lift = lambda t: up_*up*soft(t, 0, B["lift_s"])
    b.run(B["lift_s"], follow, lift)
    first = len(b.rows)-1
    b.run(.8, follow, lambda t: up_*up+aside_*aside*soft(t, 0, .8))
    b.run(B["hold_s"], follow)
    out["lift"] = held(b.rows[first:], b.rows[before])
    b.run(.8, follow, lambda t: up_*up+aside_*aside*(1-soft(t, 0, .8)))
    b.run(1.2, follow, lambda t: up_*up*(1-soft(t, 0, 1.2)))
    hand.ask("release", now=now())
    b.run(1.1, follow)
    first = len(b.rows)
    b.run(.6, follow, lambda t: (18*soft(t, 0, .6), 0, 0))      # back off, away from the prop
    b.run(B["released_s"], follow)
    late = b.rows[-round(B["released_s"]/STEP/EVERY):]
    free = not any(not n.startswith("support") for r in late for n in r["push"])
    world = np.array([np.array(r["prop"])+r["carriage"] for r in late])
    out["release"] = dict(free=free, on_the_posts=bool(all(any(n.startswith("support") for n in r["push"]) for r in late[-20:])), moved_mm=round(min(float(np.linalg.norm(world[-1]-(spot+[-.6, 0, 0]))), 100.), 1), ok=False)
    out["release"]["ok"] = bool(free and out["release"]["on_the_posts"])
    return b, dict(out, ok=out["lift"]["ok"] and (out["release"]["ok"] or not back))


def gestures(links, **k):
    """No prop: each gesture from closed and back. The servo has to get to where it was asked to be, and the fingers to where mechanism.py puts them for that. Also how long the fastest closing takes."""
    b = Bench(links, **k)
    out, h = dict(test="gestures", reached={}), b.rig.h
    for name in ("open", "point", "relax", "present"):
        hand = hand_command.Hand("one")
        t0 = b.d.time
        hand.ask(name, now=0.)
        b.run(hand.plan[-1][1]+.5, lambda t: hand.at(b.d.time-t0))
        got = {n: b.rows[-1]["hand"][i] for i, n in enumerate(b.q)}
        want = {kk: float(v) for kk, v in h.angles(np.array(got["spool"])).items()}
        out["reached"][name] = dict(spool=round(got["spool"], 1), short_deg=round(abs(hand.plan[-1][3]-got["spool"]), 1), off_deg=round(max(abs(got[n]-want[n]) for n in got if n != "drum"), 1), torque_mNm=round(b.rows[-1]["torque"], 2), says_mNm=round(float(h.servo_torque(math.radians(got["spool"]), 0)), 2))
        t0 = b.d.time
        hand.plan = [(0., .5, got["spool"], 0.)]
        b.run(.9, lambda t: hand.at(b.d.time-t0))
    # Closing as fast as the servo lets go: from open, the target jumps to closed.
    b.run(.6, lambda t: digits.OPEN)
    first = len(b.rows)
    b.run(1., lambda t: 0.)
    q = [r["hand"][list(b.q).index("index_knuckle")] for r in b.rows[first:]]
    opened = abs(q[0]-float(h.angles(np.array(digits.OPEN))["index_knuckle"])) < 6                  # a hand that never opened is closed at once
    out["close_s"] = round(next((i*EVERY*STEP for i, v in enumerate(q) if v > F["close_deg"]-4), math.inf), 2) if opened else math.inf
    out["ok"] = bool(all(v["off_deg"] < 6 and v["short_deg"] < 3 for v in out["reached"].values()) and out["close_s"] <= RULES["gates"]["close_time_s"]["max"])
    return b, out


def second_look(links, **k):
    """The same hand worked out twice: forces and angles from MuJoCo without any friction, next to the sums in mechanism.py, which know nothing of it."""
    b = Bench(links, **k)
    b.m.dof_frictionloss[:] = 0
    b.m.tendon_frictionloss[:] = 0
    h, rows, names = b.rig.h, [], list(b.q)
    for turn in np.linspace(digits.POINT, digits.OPEN, 12):
        b.pose(turn)
        b.run(.35, lambda t: turn)
        spool = b.rows[-1]["hand"][names.index("spool")]
        want = h.angles(np.array(spool))
        off = max((abs(b.rows[-1]["hand"][i]-float(want[n])), n) for i, n in enumerate(names) if n != "drum")         # the drum lies loose within its lost motion while the hand points
        rows.append(dict(spool=round(spool, 2), servo_mNm=round(b.rows[-1]["torque"], 2), sums_mNm=round(float(h.servo_torque(math.radians(spool), 0)), 2), off_deg=round(off[0], 2), where=off[1]))
    most = max(abs(abs(r["servo_mNm"])-r["sums_mNm"]) for r in rows)
    top = max(r["sums_mNm"] for r in rows)
    return b, dict(test="second look", rows=rows, torque_off=round(most/top, 3), angle_off_deg=max(r["off_deg"] for r in rows), ok=bool(most/top < .08 and max(r["off_deg"] for r in rows) < 3))


def curls(links, **k):
    """The springs' push at one fingertip, measured with a wall in front of it, and what it takes to pull a hand without power open."""
    box = ((-60, -30, -60), (-19.4, 30, -20))
    b = Bench(links, obstacle=box, servo_on=False, **k)
    b.pose(digits.OPEN)
    b.let_go()
    b.run(1.5)
    push = {n: round(float(np.mean([r["push"].get(n, 0.) for r in b.rows[-20:]])), 3) for n in sorted({n for r in b.rows for n in r["push"]})}
    both = all(any(n.startswith(digit) and v > 0 for n, v in push.items()) for digit in ("index", "fingers"))           # what never gets to the wall does not push gently
    out = dict(test="wall", push_n=push, most_n=max(push.values(), default=0.), ok=bool(both and max(push.values()) <= RULES["gates"]["touch_force_n"]["max"]))
    return b, out


def failures(links):
    """What goes wrong, one thing at a time, and what the hand does then."""
    out = {}
    limit = RULES["gates"]["touch_force_n"]["max"]
    names = [n for n, *_ in digits.joints("one")]
    of = lambda b, n: b.rows[-1]["hand"][names.index(n)]

    def reach(b, k=-1):
        return {n: round(b.rows[k]["hand"][names.index(n)], 1) for n in ("index_knuckle", "fingers_knuckle", "thumb", "spool")}
    for grease, rub in (("easy gears", 2.), ("stiff gears", 14.)):                 # power lost while open. Nobody states how hard an FS0307 is to turn back
        b = Bench(links)
        b.m.dof_frictionloss[b.v["spool"]] = rub*1e-3
        b.pose(digits.OPEN)
        b.run(.3, lambda t: digits.OPEN)
        b.let_go()
        b.run(2.)
        out[f"power lost while open, {grease} ({rub:g} mN.m)"] = dict(after=reach(b), harmless=True, says="falls shut softly" if of(b, "index_knuckle") > 60 else "stays open until the servo or somebody closes it")
    for part, what in (("index string", "open"), ("group string", "open"), ("thumb string", "open"), ("index spring", "closed"), ("group spring", "closed")):
        b = Bench(links, rig=tendons.Rig(broken=(part,)))
        hand = hand_command.Hand("one")
        hand.ask("open", now=0.)
        b.run(1., lambda t: hand.at(b.d.time))
        opened = reach(b)
        t0 = b.d.time
        hand.ask("closed", now=t0)
        b.run(1., lambda t: hand.at(b.d.time))
        out[f"{part} broken"] = dict(asked_open=opened, asked_closed=reach(b), harmless=True)
    # A finger is held back while the hand closes, then while it opens.
    wall = ((-12, 7.2, -60), (-7, 13.2, -34))
    b = Bench(links, obstacle=wall)
    b.pose(digits.OPEN)
    hand = hand_command.Hand("one")
    hand.plan = [(-1., -.5, 0., digits.OPEN)]
    b.run(.2, lambda t: hand.at(b.d.time))
    hand.ask("grasp", now=b.d.time)
    b.run(1.5, lambda t: hand.at(b.d.time))
    push = max(sum(r["push"].values()) for r in b.rows[-40:])
    out["index held back while closing"] = dict(after=reach(b), push_n=round(push, 3), harmless=bool(0 < push <= limit and of(b, "fingers_knuckle") > 70))
    b = Bench(links, obstacle=((-60, -30, -33), (-19.2, 30, -20)))
    hand = hand_command.Hand("one")
    hand.ask("open", now=0.)
    b.run(1.2, lambda t: hand.at(b.d.time))
    late = b.rows[-40:]
    by = {}
    for r in late:
        for n, v in r["push"].items():
            digit = n.split("2")[0].split("1")[0]               # the three fused fingers are one digit
            by.setdefault(digit, {}).setdefault(r["t"], []).append(v)
    push, torque = {n: round(max(map(sum, v.values())), 2) for n, v in by.items()}, max(abs(r["torque"]) for r in late)
    amps = digits.currents()["jammed"]
    out["fingers held back while opening"] = dict(after=reach(b), push_n=push, servo_mNm=round(torque, 1), of_rated=round(torque/b.rig.servo["rated"], 2), harmless=bool(max(push.values()) <= limit), says=f"the servo is blocked and draws {amps:g} A. It lets go {hand_command.BLOCKED_S:g} s later, once the controller has seen that current")
    b.let_go()                                                  # what the command layer does then
    b.run(1.)
    out["fingers held back while opening"]["after letting go"] = dict(**reach(b), push_n=round(sum(b.rows[-1]["push"].values()), 2))
    b = Bench(links)                                            # gears that jam while the hand is open
    b.pose(digits.OPEN)
    jam(b)
    b.run(.5, lambda t: 0.)
    out["servo jammed while open"] = dict(after=reach(b), harmless=True, says="stays open, and the fingers can still be pushed shut")
    for digit in ("index1", "fingers1"):
        r = pulled_open(links, digit, jammed=True)
        out[f"servo jammed while closed, {digit[:-1]} pulled open by hand"] = dict(most_n=r["most_n"], left_deg=r["left_deg"], harmless=r["ok"], says="the strings go slack, so nobody gets caught")
    for v in out.values():
        for n in ("after", "asked_open", "asked_closed"):
            if n in v and not all(math.isfinite(x) for x in v[n].values()):
                raise ValueError("The simulated hand broke off, so it says nothing")
    return dict(test="failures", cases=out, ok=bool(all(v["harmless"] for v in out.values())))


def jam(b):
    """Gears that do not turn any more."""
    b.m.dof_damping[b.v["spool"]] = 100.


def pulled_open(links, digit="index1", jammed=False):
    """How hard one has to pull at a finger to straighten it with no power, in N at the end of the finger. Slowly, so that only springs and friction count."""
    b = Bench(links, servo_on=False)
    b.let_go()
    if jammed:
        jam(b)
    tip = b.m.body(b.rig.name("index2" if digit.startswith("index") else "fingers2")).id
    peak = []

    def pull(t):
        R, o = b.d.xmat[tip].reshape(3, 3), b.d.xpos[tip]
        k = b.q["index_knuckle" if digit.startswith("index") else "fingers_knuckle"]
        want = math.radians(F["close_deg"])*(1-t/2)
        q, v = b.d.qpos[k], b.d.qvel[b.v["index_knuckle" if digit.startswith("index") else "fingers_knuckle"]]
        f = float(np.clip(6*(q-want)+.05*(v+math.radians(F["close_deg"])/2), 0, 5))
        way = R@np.array([1., 0, 0])                            # square to the finger, towards the back of the hand
        b.d.qfrc_applied[:] = 0
        mujoco.mj_applyFT(b.m, b.d, f*way, np.zeros(3), o+R@np.array([0, 0, -F["outer"]*MM]), tip, b.d.qfrc_applied)
        peak.append(f)
    b.run(1.9, each=pull)
    open_ = float(np.degrees(b.d.qpos[b.q["index_knuckle" if digit.startswith("index") else "fingers_knuckle"]]))
    return dict(test="pull open", digit=digit, most_n=round(max(peak), 2), left_deg=round(open_, 1), ok=bool(max(peak) <= RULES["gates"]["manual_open_n"]["max"] and open_ < 15))


def fast_wave(links, open_close_hz, elbow_swing_deg, elbow_hz, seconds=3.):
    """Opening and closing as fast as asked while the forearm swings. Every finger joint has to stay inside its stops and near where it was asked to be."""
    b = Bench(links, swing=True)
    travel = {n: limits[1]-limits[0] for n, _, _, _, _, limits, _ in digits.joints("one") if n != "drum"}
    asked = lambda t: digits.OPEN*(1-math.cos(2*math.pi*open_close_hz*t))/2
    b.run(seconds, asked, elbow=lambda t: elbow_swing_deg/2*math.sin(2*math.pi*elbow_hz*t))
    names, worst, out_of = list(b.q), {}, 0.
    limits = {n: v for n, _, _, _, _, v, _ in digits.joints("one")}
    for r in b.rows[1:]:
        want = digits.angles(r["asked"])
        for n in travel:
            a = r["hand"][names.index(n)]
            worst[n] = max(worst.get(n, 0.), abs(a-want[n])/travel[n])
            if not n.endswith("_wire"):
                out_of = max(out_of, limits[n][0]-a, a-limits[n][1])
    return b, dict(test="fast wave", off_share={n: round(v, 3) for n, v in worst.items()}, past_a_stop_deg=round(out_of, 2), ok=bool(max(worst.values()) <= .25 and out_of <= 1.))


# --- all of it -----------------------------------------------------------------

WEAK = dict(spring_rate=.8, spring_preload_mm=-.5, tendon_friction=.25, hinge_friction=.4, print_mm=-.15)               # the softest grip of all mixes
STIFF = dict(spring_rate=1.2, spring_preload_mm=.5, tendon_friction=.25, hinge_friction=.4, print_mm=-.15, servo_torque=.8)         # the hardest hand to open


def jobs():
    """Every test with its name, as (name, kind, arguments)."""
    out = [("second look", "second_look", {}), ("gestures", "gestures", {}), ("wall", "curls", {}), ("failures", "failures", {}), ("pull the index open", "pulled_open", dict(digit="index1")), ("pull the three open", "pulled_open", dict(digit="fingers1"))]
    out += [("gestures, weak springs and much friction", "gestures", dict(assumed=WEAK)), ("gestures, strong springs, much friction and a weak battery", "gestures", dict(assumed=STIFF))]
    out += [(f"lift {n}, weak springs, friction {mu:g}", "grasp", dict(prop=PROPS[n], friction=mu, assumed=WEAK)) for n in ("rod", "handle") for mu in RANGES["prop_friction"][:2]]
    out += [(f"retain {n}, {down}, weak springs, friction 0.3", "retain", dict(prop=PROPS[n], down=down, friction=.3, assumed=WEAK)) for n in ("rod", "handle") for down in DOWN]
    for n, p in PROPS.items():
        for down in DOWN:
            for mu in RANGES["prop_friction"]:
                out.append((f"retain {n}, {down}, friction {mu:g}", "retain", dict(prop=p, down=down, friction=mu)))
        if p["shape"] != "sphere":
            for mu in RANGES["prop_friction"]:
                out.append((f"close around {n}, friction {mu:g}", "grasp", dict(prop=p, friction=mu, carry=False)))
                out.append((f"lift {n}, friction {mu:g}", "grasp", dict(prop=p, friction=mu)))
            for off in ((0, 4, 0), (-1.5, 0, 1), (-1, 0, -2), (-3, 0, 0)):        # the hand comes down a little beside where it should
                out.append((f"lift {n} from {off[0]:g}, {off[1]:g}, {off[2]:g} mm beside", "grasp", dict(prop=p, offset=off)))
            out.append((f"lift {n} from posts without a notch", "grasp", dict(prop=p, offset=(-1.5, 0, 1), flat=True)))
    return out


def held_out():
    """The cases that were written down before the first hand was tuned."""
    h = RULES["held_out"]
    block, rod, wave = h["block"], h["thin_rod"], h["fast_wave"]
    return [("held out: block, posts or table sink away", "grasp", dict(prop=block, friction=block["prop_friction"], offset=block["offset_mm"], carry=False)), ("held out: block, lift and release", "grasp", dict(prop=block, friction=block["prop_friction"], offset=block["offset_mm"])),
            ("held out: thin rod, posts sink away", "grasp", dict(prop=rod, friction=rod["prop_friction"], turned=rod["turned_deg"], carry=False)), ("held out: thin rod, lift", "grasp", dict(prop=rod, friction=rod["prop_friction"], turned=rod["turned_deg"], back=False)),
            ("held out: fast wave", "fast_wave", {k: wave[k] for k in ("open_close_hz", "elbow_swing_deg", "elbow_hz")})]


def one(job):
    name, kind, more = job
    links = table()
    try:
        got = globals()[kind](links, **more)
    except ValueError as e:                                     # broke off, or could not even begin. That is a failure and no gap in the list
        return dict(name=name, test=kind, why=str(e), ok=False), []
    b, r = got if isinstance(got, tuple) else (None, got)
    return dict(name=name, **r), (b.rows if b else [])


def everything(only=None, crew=None, todo=None):
    todo = [j for j in (todo or jobs()) if not only or only in j[0]]
    table()                                                     # drawn before the processes start
    if crew:
        return list(crew.map(one, todo))
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        return list(crew.map(one, todo))


def plain(v):
    if isinstance(v, dict):
        return {k: plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    return v.item() if isinstance(v, np.generic) else v


def surprises(rows, kept):
    """What ends differently than in the results that are kept. A failure that is known stays a failure, and one that is new must not go unnoticed."""
    known = {r["name"]: r["ok"] for r in kept}
    return [f"   {r['name']}: {'passes' if r['ok'] else 'fails'}, {'was not there' if r['name'] not in known else 'used to '+('pass' if known[r['name']] else 'fail')}" for r in rows if known.get(r["name"]) != r["ok"]]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--held-out", action="store_true", help="the frozen cases instead of the usual ones")
    p.add_argument("--only", help="tests whose name holds this")
    p.add_argument("--write", action="store_true", help="run both and keep the results in design/hands/bench.json")
    p.add_argument("--out", type=Path, default=body.ROOT/"runs"/"hands")
    a = p.parse_args(argv)
    t = time.time()
    if a.write:
        old = json.loads(KEPT.read_text(encoding="utf-8")) if KEPT.exists() else {}
        found = everything(todo=jobs()+held_out())
        rows = [plain(r) for r, _ in found]
        kept = dict(note="Written by engine/character/hand_bench.py --write. Simulated, nothing here was measured. held_out_first_run stays as it came out of the one run that counts.",
                    tests=[r for r in rows if not r["name"].startswith("held out")], held_out_first_run=old.get("held_out_first_run"), held_out=[r for r in rows if r["name"].startswith("held out")])
        KEPT.write_text("{\n"+",\n".join(f' "{k}": '+(json.dumps(v) if not isinstance(v, list) else "[\n"+",\n".join("  "+json.dumps(x) for x in v)+"\n ]") for k, v in kept.items())+"\n}\n", encoding="utf-8")
        print(f"{sum(r['ok'] for r in rows)} of {len(rows)} pass, {time.time()-t:.0f} s")
        return
    found = everything(a.only, todo=held_out() if a.held_out else None)
    (a.out/"traces").mkdir(parents=True, exist_ok=True)
    for r, rows in found:
        print("ok  " if r["ok"] else "FAIL", r["name"], {k: v for k, v in r.items() if k not in ("name", "ok", "test")})
        if rows:
            (a.out/"traces"/f"{re.sub(r'[^a-zA-Z0-9.]+', '-', r['name'])}.json").write_text(json.dumps(plain(rows)), encoding="utf-8")
    (a.out/("held-out.json" if a.held_out else "bench.json")).write_text(json.dumps(plain([r for r, _ in found]), indent=1)+"\n", encoding="utf-8")
    print(f"{sum(r['ok'] for r, _ in found)} of {len(found)} pass, {time.time()-t:.0f} s")
    new = surprises([r for r, _ in found], json.loads(KEPT.read_text(encoding="utf-8"))["held_out" if a.held_out else "tests"])
    if new:
        sys.exit("\n".join(["Not what design/hands/bench.json says. If that is meant, --write keeps the new results:", *new]))
    print("Every test ends as design/hands/bench.json has it, the failures too.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
