"""One geared arm on a simulated bench, with the torso clamped: does the wrist carry a loose thing in real fingers, how far do the joints give, and what happens when something fails?

    python engine/character/arm_bench.py                    everything, about two minutes
    python engine/character/arm_bench.py --only grip        the rod in the hand: carry, fetch, and the things that are expected to fall
    python engine/character/arm_bench.py --write            keep the results in design/arms/bench.json

grip    The hand of hand_bench.py, with its strings, springs and contacts, on the arm of the walking trials, with its motors and their play. A prop is a
        free body from the first moment to the last. It starts on the open palm, looking up, and the fingers close on it. Nothing glues it or guides it.
play    A push of 1 g at the palm, one way and then the other, while the arm holds a pose. What the hand moves in between is what a person feels as loose.
circle  Two joints at once: the palm draws a circle, forward and backward. Compared with the fork arm at equal settings.
faults  Power off, a broken spring, worn gears, a weak supply, a wrong zero, a blocked joint, a servo that runs backward and one that falls silent.
        The last three go through feel() of arm_command.py, which has to notice them.

What this cannot show: how a printed gear really wears, how a lead pulls at the wrist, and how soft TPU grips.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import dataclasses
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import bench
import digits
import geared
import hand_bench as hb
import hand_command
import plant as pl
import robot as rb
import servos
import tendons
from arm_command import DESIGN, DRIVE, SCENES, Arms, BadZero, Fault, tracks
from hand_study import same

MM = 1e-3
KEPT = DESIGN/"bench.json"
RULES = json.loads((DESIGN/"requirements.json").read_text(encoding="utf-8"))
HANDS = json.loads((DESIGN.parent/"hands"/"requirements.json").read_text(encoding="utf-8"))
PROPS = {k: v for k, v in {**HANDS["props"], **HANDS["held_out"]}.items() if isinstance(v, dict) and "shape" in v}
OURS, FORK, STANDS = ("articulate",), ("expressive",), ("legs=stand",)
PUSH = .01                      # N, the weight of 1 g
SLIP = RULES["scenes"]["carry"]["slip_mm"]
PLACED = RULES["scenes"]["fetch"]["placed_mm"]


def ready(config):
    return bench.ready(dict(config=list(config)))


def without(robot, springs=True, play_mm=None, efficiency=None):
    """The same body with its hinge springs broken, or with other gears."""
    d = dict(robot.dims)
    if not springs:
        d["springs"] = {}
    if play_mm is not None or efficiency is not None:
        t = geared.SPEC["stage"]
        d["gears"] = {k: dict(v, play_deg=v["play_deg"]*(play_mm or t["play_mm"])/t["play_mm"], efficiency=efficiency or v["efficiency"]) for k, v in d["gears"].items()}
    return dataclasses.replace(robot, dims=d)


# --- the arm with a hand that grips ----------------------------------------------

STEP = 2e-4
EVERY = 50


def model(robot, table, rig, length, prop, spot, start, friction, posts=(), case=None):
    """The clamped body as text, with the fingers of the right hand set free and a prop lying on its palm. start is the pose of the arm, spot the place of the prop in the frame of the hand."""
    root = ET.fromstring(servos.clamped(robot, table, case or {}))
    root.find("option").set("timestep", f"{STEP}")
    hand = next(b for b in root.iter("body") if b.get("name") == "right_hand")
    children = {}
    for name, parent, child, at, axis, limits, closed in digits.joints("one"):
        children.setdefault(parent, []).append((name, child, at, axis, limits))
    for b in hand.findall("body"):
        if b.get("name").removeprefix("right_") in digits.LINKS:
            hand.remove(b)
    into = lambda node, text: node.extend(ET.fromstring(f"<x>{text}</x>"))

    def fill(node, name):
        if name != "forearm":
            row = table["links"][f"right_{name}"]
            m, p, i = row["mass_g"]*1e-3, np.array(row["centre_mm"])*MM, np.array(row["inertia_kgm2"])
            i = i-m*((p@p)*np.eye(3)-np.outer(p, p))+np.eye(3)*1e-12
            into(node, f'<inertial pos="{tendons.fmt(p)}" mass="{m:.6g}" fullinertia="{tendons.fmt((i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]))}"/>')
        into(node, "".join(f'<geom name="{n}" {x}/>' for n, x in hb.shapes(name))+"".join(rig.sites(name)))
        for joint, child, at, axis, limits in children.get(name, []):
            b = ET.SubElement(node, "body", name=rig.name(child), pos=tendons.fmt(at, MM))
            into(b, rig.joint(joint, axis, limits))
            fill(b, child)
    fill(hand, "forearm")
    world = root.find("worldbody")
    f = rb.frames(robot, rb.complete(robot, start))
    r, o = f["right_hand"]
    if prop:
        b = ET.fromstring(hb.prop_xml(prop, spot, 0.))
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, r.ravel())
        b.set("pos", tendons.fmt((r@np.array(spot)+o)*MM+[0, 0, .145]))
        b.set("quat", " ".join(f"{v:.9g}" for v in quat))
        world.append(b)
    for i, (centre, half, turn) in enumerate(posts):
        into(world, f'<body name="support {i}" pos="{tendons.fmt(np.array(centre)*MM+[0, 0, .145])}" quat="{math.cos(turn/2):.8g} 0 0 {math.sin(turn/2):.8g}"><geom name="support {i}" type="box" size="{tendons.fmt(half, MM)}"/></body>')
    contact = ET.SubElement(root, "contact")
    if prop:
        rub = f'condim="4" friction="{friction} {friction} {friction*.0008:.6g} 0.0001 0.0001" solref="0.004 1" solimp="0.9 0.98 0.0005"'
        into(contact, "".join(f'<pair geom1="{n}" geom2="prop" {rub}/>' for l in ("forearm", "thumb", *hb.FINGERS) for n, _ in hb.shapes(l)))
        into(contact, "".join(f'<pair geom1="support {i}" geom2="prop" condim="4" friction="0.3 0.3 0.0003 0.0001 0.0001" solref="0.004 1"/>' for i in range(len(posts))))
        into(contact, "".join(f'<pair geom1="{n}" geom2="support {i}" condim="3" friction="0.3 0.3 0.0001 0.0001 0.0001" solref="0.004 1"/>' for l in ("forearm", "thumb", *hb.FINGERS) for n, _ in hb.shapes(l) for i in range(len(posts))))
    into(root.find("tendon"), "".join(rig.tendons(length)))
    into(root.find("equality"), "".join(rig.wires()))
    into(root.find("actuator"), rig.servo_xml())
    return ET.tostring(root, encoding="unicode")


class Grip:
    """The clamped arm, its motors, the hand and a prop. The arm goes where arm_command.py sends it, the fingers where hand_command.py does."""

    def __init__(self, start, prop, friction=None, posts=(), case=None, opened=None, robot=None):
        base, self.table = ready(OURS+STANDS)
        self.robot = robot or base
        self.rig, self.prop_spec = tendons.Rig(), prop
        q, spot = hb.spot_for(prop) if prop else (0., (0, 0, 0))
        self.start = {**rb.rest(self.robot), **{f"right_{k}": v for k, v in start.items()}}
        mu = friction if friction is not None else hb.RANGES["prop_friction"][1]
        text = lambda long: model(self.robot, self.table, self.rig, long, prop, spot, self.start, mu, posts, case)
        m = mujoco.MjModel.from_xml_string(text(1.))
        d = mujoco.MjData(m)
        self.names = [j.name for j in self.robot.driven]
        self.pose(m, d, digits.CLOSED)
        long = float(d.ten_length[m.tendon(self.rig.name("index string")).id])
        self.m = m = mujoco.MjModel.from_xml_string(text(long))
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_AUTORESET             # as in plant.py: a blown-up run must end, not start over unnoticed
        self.d = d = mujoco.MjData(m)
        self.opened = opened if opened is not None else digits.CLOSED if not prop else digits.OPEN if prop["shape"] == "box" else hb.turn_for(math.degrees(q))+1.5        # what can roll away leans on the fingers from the start
        self.pose(m, d, self.opened)
        servo = [pl.servo_model(self.robot, j, pl.settings(case)) for j in self.robot.driven]
        pick = lambda k: np.array([s[k] for s in servo])
        self.electric, self.grain, self.stall = pick("electric"), pick("step"), pick("stall")
        self.zero = np.array([-s["play"]/2 if j.name in self.robot.dims["springs"] else 0. for s, j in zip(servo, self.robot.driven)])        # as in plant.py
        self.volts = pl.settings(case)["supply_v"]/pl.VOLTS
        self.kp = self.robot.upper_spec["controller"]["duty_per_rad"]
        self.rq = np.array([m.jnt_qposadr[m.joint(n+" rotor").id] for n in self.names])
        self.lq = np.array([m.jnt_qposadr[m.joint(n).id] for n in self.names])
        self.spool, self.hand, self.prop = m.actuator(self.rig.name("spool")).id, m.body("right_hand").id, m.body("prop").id if prop else 0        # 0 is the world
        self.arm = Arms.of(self.robot)["right"]
        self.arm.wake({k: self.start[f"right_{k}"] for k in ("front", "side", "elbow")})
        self.arm.plan["turn"] = [(-math.inf, -math.inf, self.start["right_turn"], self.start["right_turn"])]       # the test begins with the hand turned up
        self.fingers = hand_command.Hand("one")
        self.fingers.plan, self.fingers.name = [(-1., -.5, 0., self.opened)], "open"
        self.rows, self.waiting = [], []

    def pose(self, m, d, turn):
        full = rb.complete(self.robot, self.start)
        for j in self.robot.joints:
            if not j.fixed:
                d.qpos[m.joint(j.name).qposadr[0]] = math.radians(full[j.name])
        for n in self.names:
            d.qpos[m.joint(n+" rotor").qposadr[0]] = math.radians(full[n])
        for k, v in digits.angles(turn).items():
            d.qpos[m.joint(self.rig.name(k)).qposadr[0]] = math.radians(v)
        root = m.joint("root").qposadr[0]
        d.qpos[root:root+7] = 0, 0, .145, 1, 0, 0, 0
        mujoco.mj_forward(m, d)

    def possible(self):
        deep = [(-c.dist*1e3, self.m.geom(c.geom1).name, self.m.geom(c.geom2).name) for c in (self.d.contact[i] for i in range(self.d.ncon)) if c.dist < -hb.START*MM]
        if deep:
            raise ValueError("This start is impossible: "+", ".join(f"{b} is {d:.1f} mm inside {a}" for d, a, b in deep))

    def go(self, seconds):
        m, d, n, start = self.m, self.d, len(self.names), self.d.time
        late = round(pl.CASE["delay_ms"]/1e3/STEP)
        gain, bias = m.actuator_gainprm[self.spool].copy(), m.actuator_biasprm[self.spool].copy()
        for i in range(round(seconds/STEP)):
            t = d.time
            if i % 5 == 0:                                      # the controller speaks a thousand times a second at most
                want = dict(self.start, **{f"right_{j}": self.arm.deg(j, t) for j in self.arm.joints})
                self.target = np.radians([want[k] for k in self.names])
                s = self.fingers.at(t)
            self.waiting.append(self.target)
            target = self.waiting.pop(0) if len(self.waiting) > late else self.waiting[0]
            seen = np.round((d.qpos[self.rq]+self.zero)/self.grain)*self.grain
            d.ctrl[:n] = self.electric*np.clip(self.kp*(target-seen), -1, 1)*self.volts
            on = s.pulse_us is not None
            m.actuator_gainprm[self.spool], m.actuator_biasprm[self.spool] = (gain, bias) if on else (0*gain, 0*bias)
            d.ctrl[self.spool] = math.radians(s.spool_deg)
            mujoco.mj_step(m, d)
            if i % EVERY == 0:
                self.note()
        m.actuator_gainprm[self.spool], m.actuator_biasprm[self.spool] = gain, bias
        blown = d.warning[mujoco.mjtWarning.mjWARN_BADQPOS].number+d.warning[mujoco.mjtWarning.mjWARN_BADQVEL].number+d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number
        if blown or not np.isfinite(d.qpos).all() or abs(d.time-start-round(seconds/STEP)*STEP) > STEP/2:
            raise ValueError("The simulated arm broke off, so it says nothing")

    def note(self):
        d, o, r = self.d, self.d.xpos[self.hand], self.d.xmat[self.hand].reshape(3, 3)
        push, f = {}, np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            names = self.m.geom(c.geom1).name, self.m.geom(c.geom2).name
            if "prop" in names:
                mujoco.mj_contactForce(self.m, d, i, f)
                if f[0] > 1e-5:
                    n = next(n for n in names if n != "prop")
                    push[n] = push.get(n, 0.)+float(f[0])
        at = {n.removeprefix("right_"): round(math.degrees(d.qpos[a]), 2) for n, a in zip(self.names, self.lq) if n.startswith("right_")and n.split("_")[1] in ("front", "side", "elbow", "turn")}
        k = self.m.body_dofadr[self.prop] if self.prop else 0
        lift = float(d.qfrc_constraint[k+2]/(self.m.body_mass[self.prop]*9.81)) if self.prop else 0.         # what contacts carry of the prop, as a share of its weight
        self.rows.append(dict(lift=lift, t=round(d.time, 4), prop=(r.T@(d.xpos[self.prop]-o)*1e3).tolist(), turn=(r.T@d.xmat[self.prop].reshape(3, 3)).ravel().tolist(), world=((d.xpos[self.prop]-[0, 0, .145])*1e3).tolist(),
                              wturn=d.xmat[self.prop].tolist(), push=push, arm=at, asked=round(self.arm.deg("turn", d.time), 2), hand=[round(math.degrees(d.qpos[self.m.joint(self.rig.name(k)).qposadr[0]]), 2) for k, *_ in digits.joints("one")]))


def stays(rows, first, limit=SLIP):
    """How far a prop slipped and tilted in the hand between two moments, by the rule of hand_bench.py with the limit of the arm."""
    h = hb.held(rows, first)
    lift = float(np.mean([r["lift"] for r in rows]))            # without weight nothing can fall, so then nothing is proved
    return dict({k: h[k] for k in ("slip_mm", "tilt_deg", "contacts", "only_the_hand")}, lift=round(lift, 2), kept=bool(abs(lift-1) < .15 and "fell" not in h and h["contacts"] >= 1 and h["only_the_hand"] and h["tilt_deg"] <= hb.B["tilt_deg"] and h["slip_mm"] <= limit))


def carry(name="rod", friction=None, speed=1., case=None, **k):
    """A rod in the hand while the wrist goes through its whole range in steps, and then once at full speed."""
    g = Grip(SCENES["poses"]["present"] | {"says": 0} and {j: SCENES["poses"]["present"][j] for j in ("front", "side", "elbow", "turn")}, PROPS[name], friction, case=case, **k)
    g.possible()
    g.go(.3)
    g.fingers.ask("grasp", seconds=.5, now=g.d.time)
    g.go(1.)
    first = len(g.rows)-1
    lags = []
    for turn in (60, 30, 0, -30, -60, -90, -45, 0, 45, 90):
        end = g.arm.ask({"turn": turn}, now=g.d.time, seconds=.45/speed)
        g.go(end-g.d.time+.35)
        lags.append(abs(g.rows[-1]["arm"]["turn"]-turn))
    steps = stays(g.rows[first:], g.rows[first])
    now = len(g.rows)-1
    for turn in (-90, 90):
        end = g.arm.ask({"turn": turn}, now=g.d.time)
        g.go(end-g.d.time+.3)
    fast = stays(g.rows[now:], g.rows[now])
    return g, dict(test="carry", prop=name, friction=friction, **steps, turn_off_deg=round(max(lags), 2), fast={x: fast[x] for x in ("slip_mm", "tilt_deg", "kept")}, ok=steps["kept"])


def fetch(name="rod", friction=None, case=None, **k):
    """The scene fetch with a rod: laid into the hand, held near the chest, taken out, put down on two posts, let go."""
    robot, _ = ready(OURS+STANDS)
    s = tracks("fetch", Arms.of(robot)["right"])
    laid = {j: SCENES["poses"]["present"][j] for j in ("front", "side", "elbow", "turn")}
    prop = PROPS[name]
    end = {j: next(v for (t, v) in reversed(p) if t <= 3.2) for j, p in s.items()}
    f = rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **{f"right_{j}": v for j, v in end.items()}}))
    r, o = f["right_hand"]
    _, spot = hb.spot_for(prop)
    where, along = r@np.array(spot)+o, r@np.array([0., 1., 0.])
    half, rad = prop["size"][-1]/2, prop["size"][0]/2
    flat = np.array([along[0], along[1], 0.])/math.hypot(along[0], along[1])
    turn, side = math.atan2(-flat[0], flat[1]), np.array([flat[1], -flat[0], 0.])
    posts = []
    for e in (1, -1):                                           # a trough under each end, wider than the rod so that it may land a little beside
        c = where+along*e*(half-2.)-np.array([0, 0, rad+POST_GAP])
        posts.append((c-np.array([0, 0, 10.]), (9., 2., 10.), turn))
        posts += [(c+w*side*(rad+3.5)+np.array([0, 0, 1.5]), (1.2, 2., 3.), turn) for w in (1, -1)]
    g = Grip(laid, prop, friction, posts, case, **k)
    g.possible()
    g.go(.3)
    g.fingers.ask("grasp", seconds=.5, now=g.d.time)
    g.go(1.)
    first = len(g.rows)-1
    chest = {j: next(v for (t, v) in p if t >= 1.4) for j, p in s.items()}
    done = g.arm.ask(chest, now=g.d.time, seconds=1.4)
    g.go(done-g.d.time+.4)
    zero = g.d.time-1.8
    g.arm.follow({j: [[t-1.8, v] for t, v in p if t >= 1.8] if p[0][0] >= 1.8 or any(t == 1.8 for t, _ in p) else [[0., chest[j]], *[[t-1.8, v] for t, v in p if t > 1.8]] for j, p in s.items()}, now=g.d.time)
    g.go(zero+3.5-g.d.time)
    kept = stays([x for x in g.rows[first:] if x["t"] <= zero+3.2-.15 or not any(n.startswith("support") for n in x["push"])], g.rows[first])
    g.fingers.ask("release", now=g.d.time)
    g.go(zero+SCENES["scenes"]["fetch"]["end_s"]-g.d.time)
    late = g.rows[-60:]
    free = not any(not n.startswith("support") for x in late for n in x["push"])
    on = all(any(n.startswith("support") for n in x["push"]) for x in late)
    placed = float(np.linalg.norm((np.array(g.rows[-1]["world"])-where)))
    out = dict(test="fetch", prop=name, friction=friction, **kept, released=bool(free), on_the_posts=bool(on), placed_mm=round(min(placed, 100.), 1), posts=[[np.round(c, 2).tolist(), list(h), round(a, 4)] for c, h, a in posts])
    return g, dict(out, ok=bool(kept["kept"] and free and on and placed <= PLACED))


def gesture():
    """The hand opens, points and closes while the wrist turns under it. Do both do their own thing, and does the rest of the arm stay where it is?"""
    level = {j: SCENES["poses"]["present"][j] for j in ("front", "side", "elbow", "turn")}
    fingers = {}
    for name in ("still", "together"):
        g = Grip(level, None)
        g.go(.4)
        begin = dict(g.rows[-1]["arm"])
        g.rows.clear()
        for turn, what in ((0, "open"), (-90, "point"), (0, "relax"), (90, "open")):
            t = g.d.time
            g.fingers.ask(what, seconds=.6, now=t)
            if name == "together":
                g.arm.ask({"turn": turn}, now=t, seconds=.6)
            g.go(1.1)
            g.rows[-1]["end"] = turn
        fingers[name] = np.array([r["hand"] for r in g.rows if "end" in r])
    ends = [abs(r["arm"]["turn"]-r["end"]) for r in g.rows if "end" in r]
    others = max(abs(r["arm"][j]-begin[j]) for r in g.rows for j in ("front", "side", "elbow"))
    palm = math.degrees(math.acos(min(1., -float(np.array(g.d.xmat[g.hand]).reshape(3, 3)[2, 0]))))       # the palm looks along -x of the hand
    fingers, limit = float(abs(fingers["still"]-fingers["together"]).max()), RULES["scenes"]["gates"]
    return g, dict(test="gesture", says="opens, points and relaxes while the wrist turns 270 deg", turn_off_deg=round(max(ends), 2), other_joints_deg=round(others, 2), palm_from_up_deg=round(palm, 1), fingers_differ_deg=round(fingers, 2),
                   ok=bool(max(ends) <= limit["wrist_rms_deg"] and others <= limit["other_joint_deg"] and palm <= limit["palm_turn_deg"] and fingers <= 3.))


POST_GAP = 1.5                  # mm between the rod and the posts when the hand stops above them


# --- joints -------------------------------------------------------------------------

class Joints:
    """The clamped body as in servos.py, driven through the command layer, which hears what the servos report 50 times a second."""

    def __init__(self, config, case=None, robot=None, side="right", tamper=None):
        base, self.table = ready(tuple(config)+STANDS)
        self.robot = robot or base
        self.p = pl.Plant(self.robot, self.table, case, text=servos.clamped(self.robot, self.table, case or {}))
        self.arm, self.side, self.rows = Arms.of(self.robot)[side], side, []
        self.tip = self.robot.palm(side)
        self.hand = self.p.m.body(self.tip[0]).id
        self.brake = self.p.m.dof_damping[self.p.rv].copy()     # what a turning motor brakes by itself, which takes a closed bridge
        self.at = {j: self.p.names.index(f"{side}_{j}") for j in self.arm.joints}
        self.rest, self.push, self.tamper, self.silent, self.power, self.fault = rb.rest(self.robot), None, tamper, set(), True, None

    def begin(self, pose):
        """Hold a pose from the first moment. It gets a second to settle."""
        full = {**self.rest, **{f"{self.side}_{j}": v for j, v in pose.items()}}
        self.p.place(rb.complete(self.robot, full))
        self.p.d.qpos[:3] = 0, 0, .145
        self.p.d.qvel[:] = 0
        self.arm.wake({j: v for j, v in {k: full[f"{self.side}_{k}"] for k in self.arm.joints}.items() if j != "turn"})
        for j in self.arm.joints:
            v = full[f"{self.side}_{j}"]
            self.arm.plan[j] = [(-math.inf, -math.inf, v, v)]
        self.full = full
        self.waiting = []
        self.run(1.)

    def told(self, t):
        q = dict(self.full, **{f"{self.side}_{j}": self.arm.deg(j, t) for j in self.arm.joints})
        return np.radians([q[n] for n in self.p.names])

    def run(self, seconds, listen=False, each=None):
        p, late = self.p, round(pl.CASE["delay_ms"]/1e3/self.p.step_s)
        for i in range(round(seconds/p.step_s)):
            t = p.d.time
            self.waiting.append(self.told(t))
            target = self.waiting.pop(0) if len(self.waiting) > late else self.waiting[0]
            if self.tamper:
                self.tamper(self, i, t)
            p.d.xfrc_applied[self.hand] = 0
            if self.push is not None:
                r, o = p.d.xmat[self.hand].reshape(3, 3), p.d.xpos[self.hand]
                lever = r@np.array(self.tip[1])*MM+o-p.d.xipos[self.hand]
                p.d.xfrc_applied[self.hand, :3] = self.push
                p.d.xfrc_applied[self.hand, 3:] = np.cross(lever, self.push)
            off = np.isin(np.arange(len(target)), [self.at[j] for j in self.arm.off])
            p.m.dof_damping[p.rv] = np.where(off | (not self.power), 0., self.brake)
            if self.power:                                      # a servo that is switched off does not drive, and it does not brake either
                p.advance(np.where(off, p.encoders(), target))
            else:                                               # nor does any of them without power. Only friction is left
                p.d.ctrl[:] = 0
                mujoco.mj_step(p.m, p.d)
            if listen and i % 40 == 0 and not self.fault:
                seen = {j: math.degrees(p.d.qpos[p.rq[k]]) for j, k in self.at.items() if j not in self.silent and j != "turn"}
                duty = p.kp*abs(target-p.encoders())
                amps = float(np.clip(duty, 0, 1)[self.at["turn"]]*p.amps[self.at["turn"]]) if "turn" in self.at and p.d.qvel[p.rv[self.at["turn"]]] ** 2 < .01 else 0.
                why = self.arm.feel(seen, t, amps)
                if why:
                    self.fault = (round(t, 3), why)
            if i % 20 == 0:
                self.rows.append([t, *(math.degrees(p.d.qpos[p.lq[k]]) for k in self.at.values()), *(self.arm.deg(j, t) for j in self.at), *(p.output_torque()[k]*1e3 for k in self.at.values()), *self.palm()])
            if each:
                each(self, t)
        if not np.isfinite(p.d.qpos).all():
            raise ValueError("The bench broke off, so it says nothing")

    def palm(self):
        return (self.p.d.xmat[self.hand].reshape(3, 3)@np.array(self.tip[1])*MM+self.p.d.xpos[self.hand]-[0, 0, .145])*1e3

    def series(self):
        a, n = np.array(self.rows), len(self.at)
        return a[:, 0], a[:, 1:1+n], a[:, 1+n:1+2*n], a[:, 1+2*n:1+3*n], a[:, 1+3*n:]


POSES = {"hanging": dict(front=0, side=25, elbow=10), "level to the front": dict(front=90, side=25, elbow=0), "level to the side": dict(front=0, side=90, elbow=0), "forearm up": dict(front=20, side=25, elbow=110)}


def play(config, change=None, pose="hanging"):
    """How far each joint and the palm give to 1 g, one way and the other."""
    robot = ready(tuple(config)+STANDS)[0]
    b = Joints(config, robot=without(robot, **change) if change else None)
    b.begin(POSES[pose])
    f = rb.frames(b.robot, rb.complete(b.robot, b.full))
    out = {}
    for j in b.at:
        joint = b.robot.joint(f"right_{j}")
        r, o = f[joint.child]
        axis = r@np.array(joint.axis, float)
        tip = f[b.tip[0]][0]@np.array(b.tip[1])+f[b.tip[0]][1]
        way = np.cross(axis, tip-o)
        if np.linalg.norm(way) < 20:                            # a wrist: the palm is hardly beside its axis
            continue
        way = way/np.linalg.norm(way)
        ends = []
        for s in (1, -1, 1, -1):
            b.push = s*PUSH*way
            b.run(.35)
            ends.append((math.degrees(b.p.d.qpos[b.p.lq[b.at[j]]]), b.palm()))
        b.push = None
        out[j] = dict(deg=round(abs(ends[-2][0]-ends[-1][0]), 3), mm=round(float(np.linalg.norm(ends[-2][1]-ends[-1][1])), 2))
    return dict(test="play", config=list(config), change=change or {}, pose=pose, gives=out)


def hold(config, pose, grams):
    """The torque that every joint gives to hold a pose with a weight in the palm: from the simulator, and from weights, levers and springs on paper."""
    b = Joints(config, case=dict(hand_load_g=grams))
    b.begin(dict(POSES[pose], elbow=max(POSES[pose]["elbow"], 8)))          # a straight elbow leans on its stop, and then the servo gives nothing
    b.run(.6)
    f, links = rb.frames(b.robot, rb.complete(b.robot, b.full)), b.table["links"]
    out, last = {}, np.array(b.rows[-200:])
    n = len(b.at)
    for i, j in enumerate(b.at):
        joint = b.robot.joint(f"right_{j}")
        r, o = f[joint.child]
        axis, moment = r@np.array(joint.axis, float), 0.
        for k, row in links.items():                            # everything that hangs on the far side of this joint
            up = k
            while up not in ("torso", joint.child):
                up = next(x.parent for x in b.robot.joints if x.child == up)
            if up == joint.child:
                moment += axis@np.cross(f[k][0]@np.array(row["centre_mm"])+f[k][1]-o, [0, 0, row["mass_g"]*9.81e-3])
        tip = f[b.tip[0]]
        moment += axis@np.cross(tip[0]@np.array(b.tip[1])+tip[1]-o, [0, 0, grams*9.81e-3])
        s = b.robot.dims["springs"].get(joint.name)
        spring = s["zero"]+s["rate"]*b.full[joint.name] if s else 0.
        out[j] = dict(simulated=round(float(last[:, 1+2*n+i].mean()), 1), on_paper=round(float(moment+spring), 1), off_deg=round(float((last[:, 1+i]-last[:, 1+n+i]).mean()), 2))
    return dict(test="hold", config=list(config), pose=pose, load_g=grams, joints=out, most_apart_mNm=round(max(abs(v["simulated"]-v["on_paper"]) for v in out.values()), 1))


def steps(config, seconds):
    """Every joint there and back on its own, in a given time: how late it is, how far it swings over, how long until it is quiet."""
    out = {}
    for j, (a, z) in dict(front=(20, 80), side=(25, 80), elbow=(15, 90), turn=(-60, 60)).items():
        b = Joints(config)
        if j not in b.at:
            continue
        b.begin(dict(front=20, side=25, elbow=15) | {j: a})
        b.rows.clear()
        i, found = list(b.at).index(j), []
        for goal in (z, a):
            end = b.arm.ask({j: goal}, now=b.p.d.time, seconds=seconds)
            began = b.p.d.time
            b.run(end-began+.8)
            t, q, asked, _, _ = b.series()
            on = t >= began
            t, off, way = t[on], (q-asked)[on, i], 1 if goal > a or goal == z else -1
            late = np.flatnonzero(abs(off-off[-1]) > .3)
            found.append((float(np.abs(off).max()), float(max(0., (way*(off-off[-1]))[t >= end-.05].max())), max(0., float(t[late[-1]]-end)) if len(late) else 0., float(off[-1])))
        out[j] = dict(takes_s=round(end-began, 2), behind_deg=round(max(v[0] for v in found), 1), over_deg=round(max(v[1] for v in found), 2), quiet_s=round(max(v[2] for v in found), 2), there_and_back_differ_deg=round(abs(found[0][3]-found[1][3]), 2))
    return dict(test="steps", config=list(config), seconds=seconds, joints=out)


def circle(config, change=None, hz=.6, case=None):
    """Shoulder joints and elbow at once: how far the palm is from its path, one way round and then the other."""
    robot = ready(tuple(config)+STANDS)[0]
    b = Joints(config, robot=without(robot, **change) if change else None)
    if case:
        b = Joints(config, case=CASES[case], robot=b.robot)
    middle, wide = dict(front=55., side=45., elbow=55.), dict(front=18., side=14., elbow=12.)
    b.begin({**middle, "elbow": middle["elbow"]+wide["elbow"], "side": middle["side"]})
    start, T = b.p.d.time, 1/hz
    b.rows.clear()

    def deg(j, t):
        s = t-start
        turn = 2*math.pi*hz*(s if s < 2*T else 4*T-s)
        slow = min(1., s/T)
        lead = {"front": math.sin(turn), "side": math.sin(turn+math.pi/2)-1., "elbow": math.cos(2*turn)-1.}
        return middle[j]+wide[j]*slow*lead[j]+(wide["elbow"] if j == "elbow" else 0.) if j in middle else 0.
    b.arm.deg = deg
    b.run(4*T)
    t, q, asked, torque, palm = b.series()
    names = [f"right_{j}" for j in b.at]
    want = np.array([place(b, dict(zip(names, v))) for v in asked[::4]])
    off = np.linalg.norm(palm[::4]-want, axis=1)[round(len(want)/4):]
    err = (q-asked)[round(len(q)/4):]
    # The same without what stands still: a constant offset can be calibrated away, what changes with the direction cannot.
    steady = np.linalg.norm((palm[::4]-want)[round(len(want)/4):]-(palm[::4]-want)[round(len(want)/4):].mean(0), axis=1)
    return dict(test="circle", config=list(config), change=change or {}, case=case, hz=hz, off_mm=round(float(np.sqrt((off**2).mean())), 2), most_mm=round(float(off.max()), 2), wander_mm=round(float(np.sqrt((steady**2).mean())), 2),
                rms_deg={j: round(float(np.sqrt((err[:, i]**2).mean())), 2) for i, j in enumerate(b.at)})


def place(b, pose):
    f = rb.frames(b.robot, rb.complete(b.robot, {**b.full, **pose}))
    r, o = f[b.tip[0]]
    return r@np.array(b.tip[1])+o


def power_off(config, change=None, keep=False):
    """The arm is stretched out level to the side when the power goes. How long until it hangs, and how fast the palm gets."""
    robot = ready(tuple(config)+STANDS)[0]
    b = Joints(config, robot=without(robot, **change) if change else None)
    b.begin(POSES["level to the side"])
    b.rows.clear()
    b.power = False
    b.run(1.5)
    t, q, _, _, palm = b.series()
    speed = np.linalg.norm(np.gradient(palm, t, axis=0), axis=1)
    side = q[:, list(b.at).index("side")]
    down = next((float(a-t[0]) for a, v in zip(t, side) if v < 35), None)
    out = dict(test="power off", config=list(config), change=change or {}, down_s=None if down is None else round(down, 2), top_mm_s=round(float(speed.max())), ends_at_deg=round(float(side[-1]), 1))
    return (b, out) if keep else out


def pushes(seen, step):
    """What a servo does to something in its way, from rows of time, torque, speed of its motor in deg/s and whether it is off: the most it pushes with for 50 ms while it is on, and
    how fast the motor was when it was stopped hardest. That knock lasts a few ms. Its force hangs on how stiff the stop is, which nobody has measured, so only its speed is kept."""
    on, n, m = seen[seen[:, 3] == 0], round(.05/step), round(.003/step)
    push = np.lib.stride_tricks.sliding_window_view(on[:, 1], n).min(1).max() if len(on) >= n else 0.
    change = np.abs(seen[m:, 2]-seen[:-m, 2])
    i = int(change.argmax())
    return float(push), dict(knock_deg_s=round(abs(float(seen[i, 2]))), knock_when_off=bool(seen[i, 3])) if change[i] > 50 else dict(knock_deg_s=0, knock_when_off=False)


def bad(kind, keep=False):
    """One fault and what the command layer makes of it."""
    config = OURS
    if kind == "wrong zero":
        b = Joints(config)
        try:
            b.arm.wake(dict(front=0., side=100.+30, elbow=10.))
        except BadZero as e:
            return dict(test="fault", fault=kind, noticed=True, says=str(e), moved_deg=0.)
        return dict(test="fault", fault=kind, noticed=False)
    b = Joints(config, case=dict(limit_a=0.))
    m, elbow = b.p.m, b.at["elbow"]
    b.begin(POSES["hanging"] | dict(side=20))
    b.run(.2, listen=True)                                      # all is well until now, and the arm has just been heard
    t0, begin = b.p.d.time, float(b.series()[1][-1][elbow_of(b)])
    b.rows.clear()
    if kind == "blocked elbow":                                 # something holds the forearm at 60 deg
        m.jnt_range[m.joint("right_elbow").id][1] = math.radians(60)
        b.arm.ask({"elbow": 110}, now=t0, seconds=.8)
    elif kind == "servo runs backward":
        m.actuator_gear[elbow][0] = -1
        b.arm.ask({"elbow": 60}, now=t0, seconds=.8)
    elif kind == "elbow falls silent":
        b.silent.add("elbow")
        b.arm.ask({"elbow": 60}, now=t0, seconds=.8)
    elif kind == "blocked wrist":
        m.jnt_range[m.joint("right_turn").id][1] = math.radians(20)
        b.arm.ask({"turn": 80}, now=t0, seconds=.6)
    limit = {j: DRIVE["torque_mNm"][j]*1e-3 for j in b.at}
    most = np.zeros(len(b.p.names))
    for j, k in b.at.items():
        most[k] = limit[j]
    full = b.p.electric.copy()
    b.p.electric = np.where(most > 0, np.minimum(full, most+[s["friction"] for s in b.p.servos]), full)       # the torque limit that the command layer writes into each servo
    which, seen = "turn" if "wrist" in kind else "elbow", []
    k = b.at[which]
    b.run(2.5, listen=True, each=lambda b, t: seen.append((t, abs(b.p.output_torque()[k])*1e3, math.degrees(b.p.d.qvel[b.p.rv[k]]), which in b.arm.off)))
    t, q, asked, torque, _ = b.series()
    i = list(b.at).index(which)
    push, knock = pushes(np.array(seen, float), b.p.step_s)
    out = dict(test="fault", fault=kind, noticed=b.fault is not None, after_s=None if not b.fault else round(b.fault[0]-t0, 2), says=b.fault and b.fault[1], push_mNm=round(push, 1), **knock, later_mNm=round(float(np.abs(torque[-20:, i]).mean()), 1), moved_deg=round(float(np.ptp(q[:, i])), 1))
    refused = False
    try:
        b.arm.ask("rest", now=t[-1])
    except Fault:
        refused = True
    out["refuses_until_cleared"] = refused
    return (b, out) if keep else out


def elbow_of(b):
    return list(b.at).index("elbow")


# --- all of it ------------------------------------------------------------------------

BROKEN, LOOSE, STIFF = dict(springs=False), dict(play_mm=.25), dict(efficiency=.8)
CASES = {k: v for k, v in json.loads((DESIGN.parent/"trials.json").read_text(encoding="utf-8"))["cases"].items() if isinstance(v, dict)}


def jobs():
    out = [("carry", dict(name="rod")), ("carry", dict(name="handle")), ("carry", dict(name="thin_rod", friction=.4)), ("carry", dict(name="rod", friction=.3)), ("carry", dict(name="ball")), ("carry", dict(name="block", friction=.3)), ("fetch", dict(name="rod")), ("fetch", dict(name="thin_rod", friction=.4))]
    out += [("play", dict(config=c, change=v, pose=p)) for c, v in ((OURS, None), (OURS, BROKEN), (OURS, LOOSE), (OURS, dict(BROKEN, **LOOSE)), (FORK, None)) for p in POSES]
    out += [("circle", dict(config=c, change=v)) for c, v in ((OURS, None), (OURS, BROKEN), (OURS, LOOSE), (OURS, STIFF), (FORK, None))]
    out += [("circle", dict(config=c, case=k)) for c in (OURS, FORK) for k in ("weak supply", "worn", "soft servo")]
    out += [("steps", dict(config=c, seconds=s)) for c in (OURS, FORK) for s in (.3, .6, 1.2)]
    out += [("hold", dict(config=c, pose=p, grams=g)) for c in (OURS, FORK) for p in POSES for g in (0, 20)]
    out += [("gesture", {})]
    out += [("power_off", dict(config=c, change=v)) for c, v in ((OURS, None), (OURS, BROKEN), (FORK, None))]
    out += [("bad", dict(kind=k)) for k in ("wrong zero", "blocked elbow", "servo runs backward", "elbow falls silent", "blocked wrist")]
    return out


KINDS = dict(grip=("carry", "fetch", "gesture"), play=("play", "hold"), circle=("circle", "steps"), faults=("power_off", "bad"))


def one(job):
    kind, k = job
    found = globals()[kind](**k)
    return found[1] if isinstance(found, tuple) else found


def everything(only=None, crew=None):
    todo = [j for j in jobs() if not only or j[0] in KINDS[only]]
    return list((crew.map if crew else map)(one, todo))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--only", choices=KINDS)
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)
    ready(OURS+STANDS), ready(FORK+STANDS)                      # drawn once, not by four at the same time
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        rows = json.loads(json.dumps(everything(a.only, crew), default=float))
    for r in rows:
        print({k: v for k, v in r.items() if k != "posts"})
    if a.write:
        if a.only:
            raise SystemExit("--write keeps everything, so it does not go with --only")
        kept = json.loads(KEPT.read_text(encoding="utf-8")) if KEPT.exists() else {}
        KEPT.write_text(json.dumps(dict(kept, note="Simulated, nothing here was measured. joints is written by engine/character/arm_bench.py --write", joints=rows), indent=1)+"\n", encoding="utf-8")
    elif KEPT.exists() and not a.only:
        odd = same(json.loads(KEPT.read_text(encoding="utf-8")).get("joints"), rows)
        print("bench.json still fits." if not odd else "bench.json is out of date:\n"+"\n".join(odd[:20]))
        raise SystemExit(1 if odd else 0)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
