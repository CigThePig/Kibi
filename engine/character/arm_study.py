"""Compares every shoulder, elbow, wrist and arm of design/arms/candidates.json by the same rules, and writes design/arms/study.json and the tables in design/arms/README.md.

    python engine/character/arm_study.py             work everything out and say whether the files still fit
    python engine/character/arm_study.py --write     write them

First the gates of requirements.json, then, among those that pass, who is better at anything without being worse at something else. There is no
single score. Drawn joints are measured on the drawing. For the others there are only sums or lower bounds, and the tables say so.

How the loads are worked out, per joint, at the joint:

    hold     the arm stretched out level with 20 g in the palm. Weight and lever come from the drawing. A share of the RATED torque that arrives
    worst    the same with the worst mix of the uncertainties in requirements.json: 10 percent heavier, a warm servo, stiff gears, weak or strong spring
    play     of the servo, plus that of each pair of gears along its pitch line. A spring that is stronger than a push of 1 g at the palm closes both. A string adds its stretch
    tooth    bending of one tooth by Lewis at the torque limit that the command layer sets, as if one tooth carried everything. Or the load of the string
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import itertools
import json
import math
from multiprocessing import get_context
import os
from pathlib import Path
import re
import sys

import numpy as np

import body                     # noqa: E402  puts the other folders on the path
import digits
import geared
import mass
import robot as rb
from arm_command import SCENES
from bay import Bay
from hand_study import same

ROOT = Path(__file__).resolve().parents[2]/"design"
HOME = ROOT/"arms"
read = lambda f: json.loads((HOME/f).read_text(encoding="utf-8"))
BOOK, RULES, PARTS = read("candidates.json"), read("requirements.json"), read("parts.json")
ALL = json.loads((ROOT/"parts.json").read_text(encoding="utf-8"))
CAD, SERVOS = ALL["usd_cad"], {**ALL["servos"], "FS0307": geared.wrist_servo(), **BOOK["servos"]}
GATES, RANGES = RULES["gates"], {k: v["range"] for k, v in RULES["uncertainty"].items() if isinstance(v, dict)}
LOW, MID, HIGH = 0, 1, 2
G = 9.81e-3                     # mN per g
CUP = 20.                       # g in the palm
LIMIT = SCENES["drive"]["torque_mNm"]
OUT, READ = HOME/"study.json", HOME/"README.md"
BODIES = {"character": ["character"], "expressive": ["expressive"], "articulate": ["articulate"], "articulate set": ["articulate", "wrists=fixed", "moves.wave_turn_deg=0"]}
PUSH = .01                      # N at the palm: what a play has to stand up to before it counts as closed


# --- measured on the drawing ---------------------------------------------------

def measured(name):
    """Weights, sizes, loads and the parts to buy of the right arm of one body."""
    import files
    r = body.build(BODIES[name])
    links = [k for k in r.links if digits.carrier(k).partition("_")[0] == "right" and digits.carrier(k).partition("_")[2] in ("carrier", "upper", "forearm")]
    rows = [p for p in body.solids(r) if p.link in links]
    arm = [p for p in rows if p.module != "hands"]
    table = mass.table(r)["links"]
    out = dict(arm_g=sum(p.mass for p in rows), without_hand_g=sum(p.mass for p in arm), printed=sum(p.kind == "designed" for p in arm), plastic_g=sum(p.mass for p in arm if p.kind == "designed"), hang_deg=r.dims["config"]["hang_deg"], span_mm=r.dims["span"])
    f = rb.frames(r, rb.complete(r, {**rb.rest(r), "right_front": 90., "right_side": 0., "right_elbow": 0.}))
    centre = lambda k: f[k][0]@np.array(table[k]["centre_mm"])+f[k][1]
    link, tip = r.palm("right")
    palm = f[link][0]@np.array(tip)+f[link][1]
    for joint, first in (("shoulder", "right_carrier"), ("elbow", "right_forearm")):
        at, below = f[first][1], [k for k in links if joint == "shoulder" or digits.carrier(k) == "right_forearm"]
        out[f"hold_{joint}"] = sum(table[k]["mass_g"]*G*(centre(k)[1]-at[1]) for k in below)
        out[f"cup_{joint}"] = CUP*G*(palm[1]-at[1])
        out[f"moved_{joint}_g"] = sum(table[k]["mass_g"] for k in below)
        turn = 0.
        for k in below:
            p, row = centre(k)-at, table[k]
            c = np.array(row["centre_mm"])*1e-3
            own = np.array(row["inertia_kgm2"])-row["mass_g"]*1e-3*((c@c)*np.eye(3)-np.outer(c, c))
            turn += (f[k][0]@own@f[k][0].T)[0, 0]*1e9+row["mass_g"]*(p[1]**2+p[2]**2)
        out[f"inertia_{joint}_kgmm2"] = turn/1e3
    # Sizes with the arm hanging straight, printed parts only, as the baseline in requirements.json was measured. Screw heads come on top and are given as well.
    f = rb.frames(r, rb.complete(r, {**rb.rest(r), "right_front": 0., "right_side": 0., "right_elbow": 0.}))
    place = [(p, np.asarray(p.mesh[0])@f[p.link][0].T+f[p.link][1]) for p in arm]

    def span(axis, low, high, every=False):
        """Extent of everything that lies between two heights, edges that cross them included."""
        found = []
        for p, v in place:
            if p.kind == "designed" or every:
                t = v[p.mesh[1]]
                t = t[(t[:, :, 2].min(1) < high) & (t[:, :, 2].max(1) > low)]
                found += [np.clip(t[:, :, axis], None, None).ravel()]*bool(len(t))
        q = np.concatenate(found)
        return float(np.ptp(q))
    shoulder, elbow = f["right_carrier"][1][2], f["right_forearm"][1][2]
    out.update(shoulder_deep_mm=span(1, shoulder-5, shoulder+5), shoulder_deep_all_mm=span(1, shoulder-5, shoulder+5, True), elbow_wide_mm=span(0, elbow-4, elbow+4), elbow_wide_all_mm=span(0, elbow-4, elbow+4, True))
    shell = next(v for p, v in place if p.name == "right forearm shell")
    out["forearm_mm"] = [float(np.ptp(shell[:, 0])), float(np.ptp(shell[:, 1]))]
    out["buy"] = files.shopping(arm)
    by = {}
    for p in arm:
        link, _, what = digits.carrier(p.link).partition("_")
        by.setdefault("shoulder" if p.link.endswith(("carrier", "rollgear")) or "shoulder" in p.name else "wrist" if "wrist" in p.name else "elbow" if "elbow" in p.name else "limbs", []).append(p.mass)
    out["by_g"] = {k: sum(v) for k, v in by.items()}
    return out


# --- loads -----------------------------------------------------------------------

def lewis(teeth, pressure):
    """Form factor of a tooth for its bending stress, for full-depth teeth. The usual approximation, y = pi (0.154 - 0.912/z), or 0.175 - 0.841/z at 25 deg."""
    return math.pi*(.154-.912/teeth if pressure < 23 else .175-.841/teeth)


def tooth(where, torque):
    """Stress in one tooth in MPa when a joint carries this torque in mN.m."""
    if where == "wrist":
        w = geared.W
        force, wide, module, y = torque/geared.ROTOR.r, w["gear_high"]-w["gear_low"], w["module"], lewis(w["teeth"][1], w["pressure_deg"])
    else:
        g = geared.G
        force, wide, module, y = torque/geared.BEVEL.mean, g["face"], g["module"]*geared.BEVEL.mean/geared.BEVEL.r, lewis(g["teeth"]/math.cos(math.radians(45)), g["pressure_deg"])
    return force/(wide*module*y), force


def drive(joint, c, hold, servo):
    """What the drive of one joint does at the joint, nominal and worst: share of the rated torque, play, load of the teeth or the string, and speed."""
    kind, s = c["drive"], SERVOS[servo]
    ratio = 1. if joint != "wrist" or kind != "spur" else geared.RATIO
    radius = geared.ROTOR.r if joint == "wrist" else geared.BEVEL.mean
    out = {}
    for word, pick in (("", MID), ("_worst", None)):
        bad = pick is None
        eff = {"direct": 1., "rods": 1., "none": 1.}.get(kind, RANGES["gear_efficiency"][LOW if bad else MID])
        if kind == "string":
            eff = 1-2*RANGES["bearing_friction"][HIGH if bad else MID]*.375               # two idlers on ball bearings, or on plain pins of 3 mm in the worst case
        load = hold*(RANGES["mass"][HIGH] if bad else 1.)
        carry = c.get("carry_mNm", 0.)*(RANGES["spring_rate"][LOW] if bad else 1.)
        s_ = geared.spring(joint) if c.get("closed_by") == "spring" else None
        back = (s_["zero"]+90*s_["rate"])*(RANGES["spring_rate"][HIGH] if bad else 1.) if s_ else 0.
        motors = 2. if kind == "differential" else 1.
        crank = math.sin(math.radians(90-c["crank_deg"]/2)) if kind == "rods" else 1.       # what is left of the lever at both ends of the travel
        have = s["rated"]*motors*eff*crank/ratio*(RANGES["servo_torque"][LOW] if bad else 1.)
        need = max(load-carry, 0.)+back
        out[f"hold{word}"], out[f"hold_share{word}"] = need, need/have
        play = RANGES["servo_play_deg"][MID]*(2. if servo == "FS0307" else 1.)*ratio      # one worn servo would fail every candidate alike, so the worst mix is about the gears
        mm = RANGES["gear_play_mm"][HIGH if bad else MID]
        pairs = {"bevel": 1, "spur": 1, "differential": 2}.get(kind, 0)
        play += pairs*math.degrees(mm/radius)
        out[f"play_open{word}"] = play
        if s_:
            low = (s_["zero"]+max(0, GATES[{"shoulder": "range_side_deg", "elbow": "range_elbow_deg"}[joint]]["min"]-8)*s_["rate"])*(RANGES["spring_rate"][LOW] if bad else 1.)
            out["spring_least"] = low
            play = 0. if low > PUSH*{"shoulder": 110., "elbow": 110.-geared.U["long"]}[joint] else play
        if kind == "string":
            force = need/c["drum_mm"]
            play += math.degrees(force/RANGES["string_stiffness_n_per_mm"][LOW if bad else MID]/c["drum_mm"])
        out[f"play_deg{word}"] = play
        limit = LIMIT[{"shoulder": "side", "elbow": "elbow", "wrist": "turn"}[joint]]
        if pairs:
            stress, force = tooth(joint, limit)
            out[f"tooth_share{word}"] = stress/PARTS["strength"]["PA12"]["mpa"][LOW if bad else MID]
            out[f"tooth_share_petg{word}"] = stress/PARTS["strength"]["PETG"]["mpa"][LOW if bad else MID]
            out["tooth_n"] = force
        elif kind == "string":
            out[f"tooth_share{word}"] = limit/c["drum_mm"]/PARTS["strength"]["string"]["n"][LOW if bad else MID]
    out["speed_deg_s"] = s["rpm"]*6*ratio
    out["stall_a"] = (s["motor"]["stall_a"] if "motor" in s else s["stall_a"])*(2 if kind == "differential" else 1)
    return out


def chest_room():
    """Would a second STS3032 fit next to the one that lifts the arm? A box of its size is put on every free side of it, and what it runs into is named."""
    import trimesh
    r = body.build(["articulate"])
    f = rb.frames(r, rb.rest(r))
    solids = [(p, trimesh.Trimesh(np.asarray(p.mesh[0])@f[p.link][0].T+f[p.link][1], p.mesh[1], process=False)) for p in body.solids(r) if p.link == "torso" and p.kind != "cosmetic"]
    own = next(m for p, m in solids if p.name == "right shoulder pitch servo")
    lo, hi = own.bounds
    out = {}
    for name, axis, way in (("in front", 1, 1), ("behind", 1, -1), ("above", 2, 1), ("below", 2, -1)):
        step = np.zeros(3)
        step[axis] = way*(hi-lo)[axis]+way*.3
        box = trimesh.creation.box(bounds=np.array([lo, hi])+step)
        hits = {}
        for p, m in solids:
            if p.name != "right shoulder pitch servo" and (m.bounds[0] < box.bounds[1]).all() and (m.bounds[1] > box.bounds[0]).all():
                v = trimesh.boolean.intersection([m, box], engine="manifold").volume
                if v > 20:
                    hits[p.name] = round(float(v)/1e3, 2)
        out[name] = dict(sorted(hits.items(), key=lambda v: -v[1]))
    return out


# --- money -----------------------------------------------------------------------

def price(buy, plastic_g, gears):
    """US$ for one arm without servos: what goes into it, and whole packs as somebody has to buy them for the first one."""
    used = packs = 0.
    boxes = set()
    for row in buy:
        what, n = row["what"], row["count"]
        if what.endswith(" servo") or "small servo" in what or "Comes with" in row["note"] or "comes with the servo" in what:
            continue
        key = next((k for k in PARTS["bought"] if k in what), None)
        if key is None:
            raise ValueError(f"{what} has no price in design/arms/parts.json")
        p = PARTS["bought"][key]
        used += n*p["usd"]/p["pack"]
        if key not in boxes:
            packs += p["usd"]*(1 if p.get("box") else math.ceil(n/p["pack"]))
            boxes.add(key)
    used, packs = used+plastic_g*PARTS["plastic_usd_per_g"]+3., packs+plastic_g*PARTS["plastic_usd_per_g"]+PARTS["bought"]["leads"]["usd"]
    if gears:
        used, packs = used+PARTS["bought"]["gears"]["both"]/2, packs+PARTS["bought"]["gears"]["usd"]
    return used, packs


def servo_usd(names):
    return sum(SERVOS[n]["usd"] for n in names)


# --- one joint ---------------------------------------------------------------------

def joint_row(joint, name, c, drawn, room):
    base = drawn[c.get("body") or c["near"]]
    servo = c.get("servo") or ("FS0307" if joint == "wrist" else "STS3032")
    m = {}
    if joint != "wrist":
        extra = c.get("added_g", 0.)
        lever = 30. if joint == "shoulder" and c.get("chest_servos") else 0.                # the servo that moves into the chest hung this far below the shoulder
        m["hold_level"] = base[f"hold_{joint}"]+base[f"cup_{joint}"]+extra*G*lever
        m["moved_g"] = base[f"moved_{joint}_g"]+(extra if joint == "shoulder" and lever else 0.)
        m["inertia_kgmm2"] = base[f"inertia_{joint}_kgmm2"]+(extra*lever**2/1e3 if lever else 0.)
        m["added_g"] = base["arm_g"]+extra-drawn["expressive"]["arm_g"]
        size = {"shoulder": "shoulder_deep_mm", "elbow": "elbow_wide_mm"}[joint]
        m[size] = base[size]
        if "wide_mm" in c:
            m[size] = c["wide_mm"]
        if c.get("deep_from") == "horn_out+1.7":
            m[size] = Bay(servo).horn_out+1.7
        if c.get("deep_from") == "drawn+2":
            m[size] += 2.
        m.update(drive(joint, c, m["hold_level"], servo))
        axes = {"shoulder": 1, "elbow": 1}[joint]
        reach = 6.8                                                                          # mm between the middles of the two bearings, at least
        side = (m["hold_level"]/reach+m.get("tooth_n", 0.)*1.2)*axes
        m["bearing_share"] = side/PARTS["bought"]["MR63ZZ"]["static_n"] if c["drive"] in ("bevel", "string", "differential") else None
    else:
        m["added_g"] = base["arm_g"]+c.get("added_g", 0.)-drawn["expressive"]["arm_g"]
        m["forearm_mm"] = base["forearm_mm"]
        if c["drive"] != "none":
            # The hand with a thing in it that sits 15 mm beside the axis, forearm level, and the leads.
            m["hold_level"] = CUP*G*15+20.*G*2.5
            m.update(drive("wrist", c, m["hold_level"], servo))
            wire = RANGES["wire_torque"]
            have = SERVOS[servo]["rated"]/(geared.RATIO if c["drive"] == "spur" else 1.)
            m["hold_share"] += wire[MID]/have
            m["hold_share_worst"] += wire[HIGH]/have/RANGES["servo_torque"][LOW]
    g, rows = GATES, {}

    def row(key, has, ok, wants):
        rows[key] = dict(has=has if has is None or isinstance(has, str) else [round(float(v), 2) for v in has] if isinstance(has, (list, tuple)) else round(float(has), 3), wants=wants, ok=None if has is None else bool(ok))
    if joint == "shoulder":
        row("shoulder_deep_mm", m["shoulder_deep_mm"], m["shoulder_deep_mm"] <= g["shoulder_deep_mm"]["max"], f"at most {g['shoulder_deep_mm']['max']}")
    if joint == "elbow":
        row("elbow_wide_mm", m["elbow_wide_mm"], m["elbow_wide_mm"] <= g["elbow_wide_mm"]["max"], f"at most {g['elbow_wide_mm']['max']}")
    if joint == "wrist":
        row("range_wrist_deg", 0. if c["drive"] == "none" else 90., c["drive"] != "none", "80 to both sides, by itself")
        row("forearm_mm", m["forearm_mm"], all(a <= b+.05 for a, b in zip(m["forearm_mm"], g["forearm_mm"]["max"])), f"at most {g['forearm_mm']['max']}")
    if "hold_share" in m:
        row("hold_share", m["hold_share"], m["hold_share"] <= g["hold_share"]["max"], f"at most {g['hold_share']['max']}")
        row("hold_share, worst mix", m["hold_share_worst"], m["hold_share_worst"] <= g["hold_share"]["worst"], f"at most {g['hold_share']['worst']}")
        p = g["wrist_play_deg"] if joint == "wrist" else g["play_deg"]
        row("play_deg", m["play_deg"], m["play_deg"] <= p["max"], f"at most {p['max']}")
        if joint != "wrist":
            row("play_deg, worst mix", m["play_deg_worst"], m["play_deg_worst"] <= p["worst"], f"at most {p['worst']}")
    if "tooth_share" in m:
        row("tooth_share", m["tooth_share"], m["tooth_share"] <= g["tooth_share"]["max"], f"at most {g['tooth_share']['max']}")
        row("tooth_share, worst mix", m["tooth_share_worst"], m["tooth_share_worst"] <= g["tooth_share"]["worst"], f"at most {g['tooth_share']['worst']}")
    misfit = None
    if c.get("chest_servos"):
        way, hits = min(room.items(), key=lambda v: sum(v[1].values()))
        misfit = f"no room for a second servo on each side of the chest. The best place is {way} the first one, and there it runs into {', '.join(f'{k} ({v} cm3)' for k, v in list(hits.items())[:3])}" if hits else None
    if joint == "wrist" and "long_mm" in c:
        free = -geared.Arm().hand[2]-geared.W["cup_top"]-4.8
        misfit = f"the motor alone is {c['long_mm']} mm long, and {free:.0f} mm are free between the hand and the elbow" if c["long_mm"] > free else None
    if joint == "wrist" and servo == "SC09":
        a, b = sorted(SERVOS["SC09"]["size_mm"])[1:]
        misfit = f"it is {b:g} x {a:g} x {min(SERVOS['SC09']['size_mm']):g} mm, and beside the hand's bearings the forearm has {GATES['forearm_mm']['max'][1]-1.6:g} x {geared.W['behind']*2:.0f} mm"
    if joint == "wrist" and "above the elbow" in name:
        misfit = "both servos of the arm fill the upper arm, and every move of the elbow would turn the hand"
    failed = [k for k, v in rows.items() if v["ok"] is False]+["does not fit"]*bool(misfit)
    m["usd_servos"] = 0. if c["drive"] == "none" else servo_usd([servo])*(1 if joint != "shoulder" else 2)
    clean = {k: round(v, 3) if isinstance(v, float) else [round(x, 1) for x in v] if isinstance(v, list) else v for k, v in m.items()}
    return dict(how=c["how"], says=c["says"], servo=None if c["drive"] == "none" else servo, numbers=clean, gates=rows, failed=failed, open=c.get("open", []), **({"misfit": misfit} if misfit else {}))


def best(rows, key):
    """The names that no other one beats: at least as good in everything and better in something."""
    ok = {n: key(r) for n, r in rows.items() if not r["failed"]}
    return [n for n, k in ok.items() if not any(all(a <= b for a, b in zip(o, k)) and o != k for o in ok.values())]


JOINT_KEYS = {"shoulder": ("shoulder_deep_mm", "added_g", "hold_share", "play_deg", "usd_servos"), "elbow": ("elbow_wide_mm", "added_g", "hold_share", "play_deg", "usd_servos"), "wrist": ("added_g", "hold_share", "play_deg", "usd_servos")}


# --- whole arms ----------------------------------------------------------------------

def arm_rows(drawn, joints):
    of = {"character": "character", "expressive": "expressive", "geared, turning wrist": "articulate", "geared, wrist set by hand": "articulate set"}
    out = {}
    for name, a in BOOK["arms"].items():
        if "config" in a:
            d = drawn[of[name]]
            fork = name in ("character", "expressive")
            j = dict(shoulder="fork" if fork else "bevel gimbal", elbow="fork" if fork else "bevel hinge", wrist="fixed" if fork else "clicks" if "hand" in name else "servo and spur gears")
            n = {k: d[k] for k in ("arm_g", "without_hand_g", "shoulder_deep_mm", "elbow_wide_mm", "forearm_mm", "hang_deg", "span_mm", "inertia_shoulder_kgmm2", "printed")}
            for word in ("", "_worst"):                         # out to the side by the roll servo, or to the front by the pitch servo, which never has gears
                front = (d["hold_shoulder"]+d["cup_shoulder"])/SERVOS["STS3032"]["rated"]*(RANGES["mass"][HIGH]/RANGES["servo_torque"][LOW] if word else 1.)
                n["hold_share"+word] = front if fork else max(front, joints["shoulder"][j["shoulder"]]["numbers"]["hold_share"+word])
            servos, buy, plastic, gears = ["STS3032"]*3+["FS0307"]*(j["wrist"] == "servo and spur gears"), d["buy"], d["plastic_g"], not fork
        else:
            near, j = out[a["near"]], {k: a[k] for k in ("shoulder", "elbow", "wrist")}
            n = dict(near["numbers"])
            for k in ("shoulder", "elbow"):
                c = BOOK["joints"][k][a[k]]
                if c["how"] != "drawn":
                    size = {"shoulder": "shoulder_deep_mm", "elbow": "elbow_wide_mm"}[k]
                    n[size] = joints[k][a[k]]["numbers"][size]
                    for g in ("arm_g", "without_hand_g"):
                        n[g] += c.get("added_g", 0.)
            servos = [*["STS3032"]*2, BOOK["joints"]["elbow"][a["elbow"]].get("servo", "STS3032"), *["FS0307"]*(a["wrist"] == "servo and spur gears")]
            buy, plastic, gears = near["_buy"], near["_plastic"], near["_gears"]
            for k in ("usd_used", "usd_packs", "cad_one", "cad_first", "cad_pair", "servos", "stall_a"):
                n.pop(k, None)
        used, packs = price(buy, plastic, gears)
        extra = PARTS["bought"]["fuse and capacitor"]["usd"]*servos.count("FS0307")
        n.update(servos=", ".join(f"{servos.count(s)} {s}" for s in dict.fromkeys(servos)), stall_a=sum(SERVOS[s]["motor"]["stall_a"] for s in servos), cad_one=(used+extra+servo_usd(servos))*CAD, cad_first=(packs+extra+servo_usd(servos))*CAD, cad_pair=2*(used+extra+servo_usd(servos))*CAD)
        worst = joints["elbow"][j["elbow"]], joints["shoulder"][j["shoulder"]], joints["wrist"][j["wrist"]]
        g, rows = GATES, {}
        for key, has, limit in (("arm_g", n["arm_g"], g["arm_g"]["max"]), ("shoulder_deep_mm", n["shoulder_deep_mm"], g["shoulder_deep_mm"]["max"]), ("elbow_wide_mm", n["elbow_wide_mm"], g["elbow_wide_mm"]["max"]), ("hang_deg", n["hang_deg"], g["hang_deg"]["max"]), ("span_mm", n["span_mm"], g["span_mm"]["max"]), ("hold_share", n["hold_share"], g["hold_share"]["max"]), ("hold_share, worst mix", n["hold_share_worst"], g["hold_share"]["worst"])):
            rows[key] = dict(has=round(has, 3), wants=f"at most {limit}", ok=has <= limit+1e-6)
        turns = 90 if j["wrist"] == "servo and spur gears" else 0
        rows["range_wrist_deg"] = dict(has=turns, wants="80 to both sides, by itself", ok=turns >= 80)
        for w in worst:
            for k, v in w["gates"].items():
                if k.startswith(("play", "tooth")) and v["ok"] is False:
                    rows[f"{k}, a joint"] = v
        out[name] = dict(how="drawn" if "config" in a else "sums", says=a["says"], joints=j, numbers=n, gates=rows, failed=[k for k, v in rows.items() if v["ok"] is False], _buy=buy, _plastic=plastic, _gears=gears)
    for r in out.values():
        r["buy"] = r.pop("_buy") if r["how"] == "drawn" else r.pop("_buy") and None
        r.pop("_plastic"), r.pop("_gears")
        r["numbers"] = {k: round(v, 3) if isinstance(v, float) else [round(x, 1) for x in v] if isinstance(v, list) else v for k, v in r["numbers"].items()}
    return out


def study():
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1), mp_context=get_context("spawn")) as crew:
        room = crew.submit(chest_room)
        drawn = dict(zip(BODIES, crew.map(measured, BODIES)))
        room = room.result()
    joints = {j: {n: joint_row(j, n, c, drawn, room) for n, c in rows.items()} for j, rows in BOOK["joints"].items()}
    for j, rows in joints.items():
        keep = best(rows, lambda r: [r["numbers"].get(k) or 0. for k in JOINT_KEYS[j]])
        for n, r in rows.items():
            r["verdict"] = "fails" if r["failed"] else "nobody beats it" if n in keep else "passes, another one is better"
    arms = arm_rows(drawn, joints)
    keep = best(arms, lambda r: [r["numbers"][k] for k in ("arm_g", "shoulder_deep_mm", "elbow_wide_mm", "hold_share", "cad_one")])
    for n, r in arms.items():
        r["verdict"] = "fails" if r["failed"] else "nobody beats it" if n in keep else "passes, another one is better"
    limits = {j: round(PARTS["strength"]["PETG"]["mpa"][MID]*GATES["tooth_share"]["max"]/tooth(j, 1.)[0]) for j in ("shoulder", "wrist")}
    return dict(note="Written by engine/character/arm_study.py. Do not edit.", usd_cad=CAD, uncertainty=RANGES, chest_room_cm3=room, torque_limit_with_petg_gears_mNm=limits, joints=joints, arms=arms)


WORDS = {"shoulder_deep_mm": "too deep", "elbow_wide_mm": "too wide", "range_wrist_deg": "does not turn by itself", "forearm_mm": "forearm too thick", "hold_share": "servo too weak", "hold_share, worst mix": "servo too weak in the worst mix", "play_deg": "too much play",
         "play_deg, worst mix": "too much play in the worst mix", "tooth_share": "teeth or string too weak", "tooth_share, worst mix": "teeth or string too weak in the worst mix", "does not fit": "does not fit", "arm_g": "too heavy", "hang_deg": "hangs too far out", "span_mm": "shoulders too wide"}


def verdict(r):
    if not r["failed"]:
        return "**"+r["verdict"]+"**" if r["verdict"] == "nobody beats it" else r["verdict"]
    return "fails: "+", ".join(WORDS.get(k.removesuffix(", a joint"), k) for k in r["failed"] if not (k.endswith("worst mix") and k.split(",")[0] in r["failed"]))


def tables(s):
    """The same as two tables for people."""
    known = dict(drawn="CAD", sums="sums", bound="lower bound")
    pair = lambda m, k, f: "–" if k not in m else f"{f.format(m[k])} ({f.format(m[k+'_worst'])})"
    one = ["| Joint | Known from | Size | Arm heavier than now | Holds with, of rated (worst mix) | Play with the spring at work (worst mix) | Play without | Tooth or string, of its strength (worst mix) | Servos | Verdict |", "|---|---|--:|--:|--:|--:|--:|--:|--:|---|"]
    for j, rows in s["joints"].items():
        one.append(f"| **{j}** | | | | | | | | | |")
        for n, r in rows.items():
            m = r["numbers"]
            size = m.get("shoulder_deep_mm") or m.get("elbow_wide_mm")
            size = f"{size:.1f} mm" if size else " × ".join(f"{v:.1f}" for v in m["forearm_mm"])+" mm"
            one.append(f"| {n} | {known[r['how']]} | {size} | {m['added_g']:+.1f} g | {pair(m, 'hold_share', '{:.0%}')} | {pair(m, 'play_deg', '{:.1f}°')} | {pair(m, 'play_open', '{:.1f}°')} | {pair(m, 'tooth_share', '{:.0%}')} | {'CA$'+format(m['usd_servos']*s['usd_cad'], '.0f') if m['usd_servos'] else '–'} | {verdict(r)} |")
    two = ["| Arm | Known from | Weight with hand | Shoulder deep | Elbow wide | Hangs out | Wrist | Shoulder holds with, of rated (worst mix) | One arm | First arm, whole packs | Verdict |", "|---|---|--:|--:|--:|--:|---|--:|--:|--:|---|"]
    for n, r in s["arms"].items():
        m = r["numbers"]
        turn = "±90°" if r["gates"]["range_wrist_deg"]["has"] else "by hand" if r["joints"]["wrist"] == "clicks" else "fixed"
        two.append(f"| {n} | {known[r['how']]} | {m['arm_g']:.0f} g | {m['shoulder_deep_mm']:.1f} mm | {m['elbow_wide_mm']:.1f} mm | {m['hang_deg']:.0f}° | {turn} | {m['hold_share']:.0%} ({m['hold_share_worst']:.0%}) | CA${m['cad_one']:.0f} | CA${m['cad_first']:.0f} | {verdict(r)} |")
    return {"joints": "\n".join(one), "arms": "\n".join(two)}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)
    s = json.loads(json.dumps(study(), default=float))
    shown = tables(s)
    print("\n\n".join(shown.values()))
    if a.write:
        OUT.write_text(json.dumps(s, indent=1)+"\n", encoding="utf-8")
        if READ.exists():
            text = READ.read_text(encoding="utf-8")
            for k, t in shown.items():
                text = re.sub(f"(<!-- {k}: begin -->\n).*?(<!-- {k}: end -->)", lambda m: m[1]+t+"\n"+m[2], text, flags=re.S)
            READ.write_text(text, encoding="utf-8")
        return
    odd = same(json.loads(OUT.read_text(encoding="utf-8")), s) if OUT.exists() else ["there is no study.json yet"]
    if odd:
        raise SystemExit("study.json is out of date. Run again with --write.\n"+"\n".join(odd[:20]))
    print("study.json still fits.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
