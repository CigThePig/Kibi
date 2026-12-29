"""Compares the lower bodies of design/legs/candidates.json by the same rules, and writes design/legs/study.json and the tables in design/legs/README.md.

    python engine/character/leg_study.py             work everything out and say whether the files still fit. About a minute
    python engine/character/leg_study.py --write     write them
    python engine/character/leg_study.py --trials    first play the required trials and the hard cases on every candidate that is not in bench.json yet. About three minutes each

First the gates of requirements.json, then, among those that pass, who is better at anything without being worse at something else. There is no single score.
What holds a pose is worked out twice: from everything below a joint with host.holding, and from everything above it (from_above). The two differ by up to 4 mN.m on bodies
with moving fingers, because host.holding counts the fingers of a hand to the leg below it. It is left as it is: correcting it would change published trials a little.
For the drawn legs the ways of the loads into bearings, screws and rods are in leg_loads.py.

    rest, shifted, single    torque at the servo, as a share of what it is RATED for: both feet, 80 percent of the weight on one, all of it on one with the knees bent by 7 mm
    single_worst             the same with 10 percent more weight, a servo that gives 80 percent, and rods with more friction
    fold                     by what factor gravity could grow before the legs, as springs with nobody balancing, fold up. Forward and back, with servos at full and at half gain
    play                     servo play through the rod, both rod ends, and the bearings, at the joint, nominal and worst
"""
import argparse
import json
import math
import re
import sys

import numpy as np
from scipy.linalg import eig

import body                     # noqa: F401, E402  puts the other folders on the path
import bench
import host
import leg_eight
import leg_tune
import plant as pl
import robot as rb
import rods
from arm_command import DESIGN
from hand_study import same
from leg_moves import PACE, over_foot
from legplan import D

HOME = DESIGN.parent/"legs"
read = lambda f: json.loads((HOME/f).read_text(encoding="utf-8"))
BOOK, RULES, PARTS = read("candidates.json"), read("requirements.json"), read("parts.json")
ALL = json.loads((DESIGN.parent/"parts.json").read_text(encoding="utf-8"))
CAD, SERVOS = ALL["usd_cad"], ALL["servos"]
GATES, RANGES = RULES["gates"], {k: v["range"] for k, v in RULES["uncertainty"].items() if isinstance(v, dict)}
LOW, MID, HIGH = 0, 1, 2
OUT, READ = HOME/"study.json", HOME/"README.md"
GAINS = {"poised": dict(ankle_p=.3, ankle_d=.035, ankle_i=1.5, roll_p=.6, roll_d=.05, sway_d=.1)}         # as in design/configs.json
STILL = dict(ankle_p=0., ankle_d=0., ankle_i=0., hip_p=0.)
BELOW = ("hip", "thigh", "knee", "shin", "ankle", "foot")
KIND = lambda name: name.partition("_")[2]                      # right_hip_roll -> hip_roll
MODULES = ("leg frame", "leg shells")


def ready(name):
    return leg_eight.ready() if name == leg_eight.NAME else bench.ready(dict(config=[name]))


def of_leg(link):
    return link.startswith(("right_", "left_")) and any(w in link for w in BELOW)


# --- sizes, weight and price ------------------------------------------------------

def measured(r, t):
    """Sizes of the right leg in the directions of its own parts, and what one leg weighs."""
    rows, f = body.solids(r) if r.dims["config"]["body"] == "drawn" else None, rb.frames(r, rb.complete(r, rb.rest(r)))
    out = dict(leg_g=sum(v["mass_g"] for k, v in t["links"].items() if k.startswith("right_") and of_leg(k)), all_g=t["total_g"])
    if rows is None:
        return out
    full = body.build([r.dims["config"]["name"]])               # with every crank and rod as a link of its own
    f = rb.frames(full, rb.complete(full, rb.rest(full)))
    placed = [(p, np.asarray(p.mesh[0])@f[p.link][0].T+f[p.link][1], p.mesh[1]) for p in rows if of_leg(p.link)]

    def wide(centre, high, frame, links, axis=0):
        """Width of what lies within high mm above and below a point, by the triangles that reach into that slice."""
        R, o = frame
        got = []
        for p, v, tri in placed:
            if any(w in p.link for w in links):
                w = ((v-o)@R)[tri]
                w = w[(w[:, :, 2].min(1) < centre+high) & (w[:, :, 2].max(1) > centre-high)]
                got.append(w[:, :, axis].ravel())
        got = np.concatenate(got)
        return float(got.max()-got.min())
    upright = np.eye(3), f["right_thigh"][1]
    right = lambda *names: [f"right_{n}" for n in names]
    out["hips_across_mm"] = 2*float(max(v[(v[:, 2] > upright[1][2]-15)][:, 0].max() for p, v, _ in placed if p.link.startswith("right") and (v[:, 2] > upright[1][2]-15).any()))
    out["hip_wide_mm"] = wide(0, 1.5, upright, right("hip", "thigh"))
    out["knee_wide_mm"] = wide(0, 1.5, f["right_shin"], right("thigh", "shin", "knee"))
    out["shin_wide_mm"] = wide(-30, 15, f["right_shin"], right("shin", "knee"))
    out["leg_deep_mm"] = max(wide(-28, 14, f["right_thigh"], right("thigh", "hip_pitch"), 1), wide(-30, 15, f["right_shin"], right("shin", "knee"), 1))
    pelvis = [p for p in rows if p.link == "torso" and ("hip roll" in p.name or "pelvis" in p.name)]
    low = [p for p in rows if of_leg(p.link)]+pelvis
    out.update(pelvis_g=sum(p.mass for p in pelvis), printed_parts=sum(p.kind == "designed" for p in low), plastic_g=sum(p.mass for p in low if p.kind == "designed"))
    out["cost"] = price(low)
    return out


def price(rows):
    """US$ for both legs and the pelvis without servos: what goes into them, and whole packs."""
    import files
    always = [k for k in ("leads", "tape") if k == "leads" or any(p.name.endswith("sole pad") for p in rows)]       # neither is a drawn part
    used, count = sum(PARTS["bought"][k]["usd"] for k in always), {}
    for row in files.shopping([p for p in rows if not p.servo]):
        if "Comes with" in row["note"] or "comes with" in row["what"].lower():
            continue
        key = next((k for k in PARTS["bought"] if k.lower() in row["what"].lower()), None)
        if key is None:
            raise ValueError(f"{row['what']} has no price in design/legs/parts.json")
        p = PARTS["bought"][key]
        pieces = row["count"]*(p.get("each", 1) if not row["what"].startswith("2 x") else 2)
        count[key] = count.get(key, 0)+pieces
        used += pieces*p["usd"]/p["pack"]
    plastic = sum(p.mass for p in rows if p.kind == "designed")*PARTS["plastic_usd_per_g"]
    packs = sum(PARTS["bought"][k]["usd"] for k in always)+sum(PARTS["bought"][k]["usd"]*math.ceil(n/PARTS["bought"][k]["pack"]) for k, n in count.items())
    return dict(used_usd=used+plastic, packs_usd=packs+plastic, count=count)


# --- loads ------------------------------------------------------------------------

def leg_joints(r):
    return [j for j in r.driven if j.name not in r.channels]


def at_servo(r, angles, held, lost=False):
    """From torque at the joints, in N.m, to torque at the cranks, which is what loads the rods. With lost, what the motors have to give for it: that and the friction of the rod ends."""
    train = rods.Train(r)
    q, load = np.radians([angles[n] for n in train.names]), np.array([held.get(n, 0.) for n in train.names])
    return dict(zip(train.names, (train.motor if lost else train.torque)(q, load)))


def sway_for(r, t, share, depth):
    """Sideways way of the body that puts this share of the weight on the right foot, or as far as the hips go. The rest is then a matter of the light foot, which may ease off the floor."""
    low, high = 0., host.sway_limit(r)
    for _ in range(30):
        mid = (low+high)/2
        low, high = (mid, high) if host.static_share(host.static_state(r, t, mid, depth)) < share else (low, mid)
    return high


def loads(r, t):
    """Torque at joint and servo in every pose of requirements.json, in mN.m, and as a share of what the servo is rated for."""
    out = {}
    for name, p in RULES["loads"].items():
        if not isinstance(p, dict):
            continue
        times = p.get("times_weight", 1.)
        try:
            sway = over_foot(r, t, "right", PACE["inside_mm"], None, p["depth"]) if p["share"] == 1. else 0. if p["share"] == .5 else sway_for(r, t, p["share"], p["depth"])
            held = host.holding(r, t, sway, p["depth"], share=p["share"])
            pose = host.static_state(r, t, sway, p["depth"])["angles"]
        except (ValueError, KeyError) as why:                   # a leg that can not take this pose
            out[name] = dict(cannot=str(why).split(". ")[0])
            continue
        servo = at_servo(r, pose, held, lost=True)
        out[name] = {j.name: dict(joint=1e3*held.get(j.name, 0.)*times, servo=1e3*float(servo[j.name])*times, share=abs(1e3*float(servo[j.name]))*times/SERVOS[j.servo]["rated"]) for j in leg_joints(r)}
    return out


def from_above(r, t, sway, depth, share=None):
    """The same torques from the other side of the cut: every weight above the joint and the push of the floor on the other foot, about the axis. host.holding adds up what is below.

    Both agree only when weights and pushes are in balance, so this also checks where the floor is said to push. In mN.m for the right leg: {joint: (from above, host.holding)}.
    """
    st, held = host.static_state(r, t, sway, depth), host.holding(r, t, sway, depth, share=share)
    f, index, mass_g = st["frames"], {k: i for i, k in enumerate(r.links)}, st["masses"]
    on_left = 1-(host.static_share(st) if share is None else share)
    child, out = {j.child: j for j in r.joints}, {}

    def hangs(link, top):
        while link != top and link in child:
            link = child[link].parent
        return link == top
    for j in leg_joints(r):
        if j.name.startswith("right"):
            at, axis = f[j.child][1], f[j.parent][0]@np.array(j.axis, float)
            above = [i for k, i in index.items() if not hangs(k, j.child)]
            moment = sum(np.cross(st["centres"][i]-at, [0, 0, -mass_g[i]]) for i in above)+np.cross(np.array([st["feet"][1][0], st["com"][1], 0.])-at, [0, 0, on_left*mass_g.sum()])
            out[KIND(j.name)] = float(axis@moment)*9.80665e-3, 1e3*held[j.name]
    return out


def fold(r, t, gain):
    """By what factor gravity may grow before the standing legs give way forward, as springs."""
    names = [k for k in ("ankle_pitch", "knee", "hip_pitch") if f"right_{k}" in {j.name for j in r.joints}]
    if "ankle_pitch" not in names or r.joint("right_ankle_pitch").follows:
        return None
    base = rb.complete(r, {**rb.rest_upper(r), **{k: float(v) for k, v in rb.leg_pose(r, 0, 0.).items()}})
    free = [n for n in names if not r.joint(f"right_{n}").follows]
    m = np.array([t["links"][k]["mass_g"] for k in r.links])*1e-3
    at = [np.array(t["links"][k]["centre_mm"]) for k in r.links]

    def height(x):
        a = dict(base)
        for n, v in zip(free, x):
            for s in ("right", "left"):
                a[f"{s}_{n}"] = base[f"{s}_{n}"]+math.degrees(v)
        f = rb.frames(r, rb.complete(r, a))
        R, p = f["right_foot"]
        c = sum(k*(f[link][0]@q+f[link][1]) for k, q, link in zip(m, at, r.links))/m.sum()
        return float((R.T@(c-p))[2])*1e-3*m.sum()*9.81
    n, e = len(free), 2e-3
    E, H = np.eye(n)*e, np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            H[i, j] = (height(E[i]+E[j])-height(E[i]-E[j])-height(E[j]-E[i])+height(-E[i]-E[j]))/(4*e*e)
    train = rods.Train(r)
    J = train.slope(np.radians([base[k] for k in train.names]))
    k = np.array([pl.servo_model(r, j, pl.settings())["electric"]*getattr(r, "upper_spec", ALL)["controller"]["duty_per_rad"]*gain for j in r.driven])
    K, ix = J.T@np.diag(k)@J, [list(train.names).index(f"right_{x}") for x in free]
    springs = r.dims.get("springs", {}).get("right_knee")
    K = 2*K[np.ix_(ix, ix)]
    if springs and "knee" not in free:                          # the spring at a coupled knee adds its rate, seen from the hip
        K[free.index("hip_pitch"), free.index("hip_pitch")] += 2*springs["rate"]*1e-3*math.degrees(1)*leg_eight.RATIO**2
    w = np.real(eig(K, -H)[0])
    return float(min(x for x in w[np.isfinite(w)] if x > 0))


# --- play and rods ------------------------------------------------------------------

def play(r, ends=None):
    """Play at each joint in deg, nominal and worst, as drawn or with other rod ends."""
    out = {}
    for j in leg_joints(r):
        row = (r.dims.get("rods") or {}).get(j.name)
        if not row:
            own = SERVOS[j.servo]["motor"]["lash_deg"] if "motor" in SERVOS[j.servo] else .5
            out[KIND(j.name) or j.name] = [max(own, RANGES["servo_play_deg"][MID]), RANGES["servo_play_deg"][HIGH]]
            continue
        rod = rods.Rod(row)
        q = np.radians(np.linspace(*j.limits, 41))[:, None]
        slope, shape = np.abs(rod(q)[1][:, 0]), rod.shape(q)
        lever = row["radius"]*shape["crank_sine"]*slope         # mm that the rod moves per rad of the joint
        kind = ends or D.get(KIND(j.name), {}).get("end", "ball")
        both = []
        for k in (MID, HIGH):
            end = RANGES["rod_end_play_mm" if kind == "ball" else "bearing_play_mm"][k]
            loose = 2*end+2*RANGES["bearing_play_mm"][k]
            both.append(float(np.max(RANGES["servo_play_deg"][k]/slope+np.degrees(loose/lever))))
        out[KIND(j.name)] = both
    return out


def rod_rows(r):
    """Smallest sine and largest force of every rod over the travel of its joint, at the torque limit set in its servo."""
    out = {}
    for j in leg_joints(r):
        row = (r.dims.get("rods") or {}).get(j.name)
        if row and j.name.startswith("right"):
            rod = rods.Rod(row)
            q = np.radians(np.linspace(*j.limits, 91))[:, None]
            s, slope = rod.shape(q), np.abs(rod(q)[1][:, 0])
            most = r.dims["torque_limits"][j.name]*SERVOS[j.servo]["stall"]
            out[KIND(j.name)] = dict(sine=float(min(s["crank_sine"].min(), np.min(s["lever_sine"]))), force_n=float(np.max(most/(row["radius"]*s["crank_sine"]))), length_mm=rod.length, leverage=[float(slope.min()), float(slope.max())])
    return out


# --- one candidate ------------------------------------------------------------------

def can(r, load):
    """What its joints allow, before any trial."""
    names = {KIND(j.name) for j in leg_joints(r)} | {j.name for j in leg_joints(r)}
    ok = lambda k: "cannot" not in load[k] and all(v["share"] <= SERVOS[r.joint(n).servo]["stall"]/SERVOS[r.joint(n).servo]["rated"]*.7 for n, v in load[k].items())
    return dict(dip=ok("dip"), lean="hip_pitch" in names and not any(j.follows and "knee" in j.name for j in r.joints), balance_forward="ankle_pitch" in names, one_foot="hip_roll" in names and ok("single"),
                step={"hip_pitch", "knee"} <= names, turn="hip_yaw" in names)


def candidate(name, c, kept):
    r, t = ready(c["body"])
    load = loads(r, t)
    legs = leg_joints(r)
    drives = len(legs)-2*len(c.get("still", []))
    row = dict(name=name, family=c["family"], how=c["how"], says=c["says"], servos=drives, servos_all=len(r.driven)-2*len(c.get("still", [])), mass_g=t["total_g"])
    size = measured(r, t)
    row["size"] = {k: v for k, v in size.items() if k != "cost"}
    usd = sum(SERVOS[j.servo]["usd"] for j in legs)*drives/len(legs)
    if c["how"] != "simulated":
        row["cost"] = dict(servos_cad=usd*CAD, rest_cad=size["cost"]["used_usd"]*CAD, packs_cad=size["cost"]["packs_usd"]*CAD, count=size["cost"]["count"])
    else:
        row["cost"] = dict(servos_cad=usd*CAD)
        if c["body"] != leg_eight.NAME:
            row["size"] = dict(leg_g=size["leg_g"])
    worst = lambda k, by=1.: None if "cannot" in load[k] else max(v["share"] for v in load[k].values())*by
    more = RANGES["mass"][HIGH]/RANGES["servo_torque"][LOW]*(RANGES["rod_efficiency"][MID]/RANGES["rod_efficiency"][LOW] if r.dims.get("rods") else 1.)
    row["hold"] = dict(rest=worst("rest"), shifted=worst("shifted"), dip=worst("dip"), deep=worst("deep"), single=worst("single"), single_worst=worst("single", more), landing=worst("landing"))
    row["hold_at"] = {k: None if "cannot" in v else KIND(max(v, key=lambda n: v[n]["share"])) or max(v, key=lambda n: v[n]["share"]) for k, v in load.items()}
    row["cannot"] = {k: v["cannot"] for k, v in load.items() if "cannot" in v}
    row["loads"] = {k: v if "cannot" in v else {n: {q: round(x, 3) for q, x in d.items()} for n, d in v.items() if not n.startswith("left_")} for k, v in load.items()}
    row["fold"] = [fold(r, t, g) for g in (1., .5)]
    row["play"] = play(r, c.get("ends"))
    row["rods"] = rod_rows(r)
    row["can"] = can(r, load)
    row["trials"] = kept.get("candidates", {}).get(name)
    row["misses"] = misses(row, r, kept)
    return row


def misses(row, r, kept):
    """Every gate that this candidate does not meet, with number and limit."""
    out = []
    def most(what, value, limit, unit="", least=False):
        if value is not None and (value < limit-1e-9 if least else value > limit+1e-9):
            out.append(dict(gate=what, value=round(value, 3), limit=limit, unit=unit))
    for k in ("hips_across_mm", "hip_wide_mm", "knee_wide_mm", "shin_wide_mm", "leg_deep_mm"):
        most(k, row["size"].get(k), GATES[k]["max"], "mm")
    most("leg_g", row["size"]["leg_g"], GATES["leg_g"]["max"], "g")
    for k in ("rest", "shifted", "single", "single_worst"):
        most(f"hold {k}", row["hold"][k], GATES["hold_share"][k], "of rated")
    for k, why in row["cannot"].items():
        out.append(dict(gate=f"hold {k}", value=None, limit=GATES["hold_share"].get(k), unit=why))
    if row["fold"][1] is None:
        out.append(dict(gate="stiffness", value=0., limit=GATES["stiffness"]["min"], unit="no ankle joint forward"))
    else:
        most("stiffness", row["fold"][1], GATES["stiffness"]["min"], "times gravity", True)
    for i, k in enumerate(("max", "worst")):
        most(f"play {k}", max(v[i] for v in row["play"].values()), GATES["play_deg"][k], "deg")
    if row["rods"]:
        most("rod sine", min(v["sine"] for v in row["rods"].values()), GATES["rod"]["sine"], "", True)
        most("rod force", max(v["force_n"] for v in row["rods"].values()), GATES["rod"]["force_n"], "N")
    if row["how"] == "drawn" and row["rods"]:
        weak = [v for v in kept.get("strength", {}).get("rows", []) if "blocked" not in v["kind"]]
        for k, least in (("nominal", GATES["strength"]["nominal"]), ("worst", GATES["strength"]["worst"])):
            for v in weak:                                      # every part, not only the weakest
                most(f"strength {k}, {v['part']}", v[k], least, "times", True)
    limits = {KIND(j.name): j.limits for j in r.joints if j.name.startswith("right_")}
    lost = []
    for k, (a, b) in ((k, v) for k, v in GATES["range_deg"].items() if k != "why"):
        lo, hi = limits.get(k, (0, 0))
        lo, hi = (-hi, -lo) if k == "knee" else (lo, hi)
        if lo > a+1e-6 or hi < b-1e-6:
            lost.append(f"{k} {lo:g} to {hi:g} instead of {a} to {b}" if k in limits else f"no {k}")
    if lost:
        out.append(dict(gate="range", value=None, limit=None, unit="; ".join(lost)))
    got = row["trials"]
    if got:
        most("required trials", got["required"]["passed"], got["required"]["of"], "", True)
        most("hard cases", got["hard"]["passed"], GATES["hard_cases"]["min"], "of 36", True)
        most("falls", got["hard"]["falls"], GATES["hard_cases"]["falls"])
    return out


def excluded():
    out = []
    for c in BOOK["rejected"]:
        value = sum(v for _, v in c["sum"])/(sum(v for _, v in c["over"]) if "over" in c else 1.)
        g = GATES[c["gate"]]
        limit = c.get("limit", g.get("max", g.get("min")))
        fails = value < limit if c.get("least") else value > limit
        if not fails:
            raise ValueError(f"{c['name']} would pass its gate now: {value:g} against {limit:g}. Look at it again")
        out.append(dict(name=c["name"], family=c["family"], gate=c["gate"], value=value, limit=limit, unit=c["unit"], sum=c["sum"], says=c.get("says", "")))
    return out


COMPARE = {"mass": (lambda r: r["mass_g"], 5), "hips": (lambda r: r["size"].get("hips_across_mm"), .5), "cost": (lambda r: r["cost"]["servos_cad"]+r["cost"].get("rest_cad", 0), 2),
           "rest": (lambda r: r["hold"]["rest"], .01), "one foot": (lambda r: r["hold"]["single"], .01), "hard": (lambda r: r["trials"] and -r["trials"]["hard"]["passed"], 1),
           "falls": (lambda r: r["trials"] and r["trials"]["hard"]["falls"], 0), "leaned": (lambda r: r["trials"] and r["trials"]["hard"]["lean_deg"], .1),
           **{k: (lambda r, k=k: -int(r["can"][k]), 0) for k in ("dip", "lean", "balance_forward", "one_foot", "step", "turn")}}


same_top = lambda r: r["how"] != "simulated" or BOOK["bodies"][r["name"]]["body"] == leg_eight.NAME


def beaten(rows):
    """Who is beaten by another one in everything listed. What nobody knows of one of the two cannot count against either."""
    for r in rows:
        r["beaten_by"] = []
        if not same_top(r):                                     # drawn with simple shapes, another upper body and no shells: weights and leans say nothing about the legs alone
            r["beaten_by"] = None
            continue
        for o in rows:
            if o is r or not same_top(o):
                continue
            better = worse = False
            for f, give in COMPARE.values():
                a, b = f(o), f(r)
                if a is None or b is None:
                    continue
                better, worse = better or a < b-give, worse or a > b+give
            if better and not worse:
                r["beaten_by"].append(o["name"])
    return rows


# --- all of it ------------------------------------------------------------------------

def one(job):
    ready(job["build"]["config"][0])
    return bench.one(job)


def trials(write=print):
    """Plays what bench.json does not hold yet. Each body runs with its own settings, and the borrowed ones with those of the rod legs."""
    kept = json.loads(leg_tune.KEPT.read_text(encoding="utf-8"))
    have = kept.get("candidates", {})
    with bench.pool() as crew:
        for name, c in BOOK["bodies"].items():
            if name in have or c["how"] == "sums":
                continue
            build = dict(config=[c["body"]])
            r, _ = ready(c["body"])
            control = GAINS["poised"] if c["body"] == leg_eight.NAME else None
            if c.get("still"):
                control = dict(control or {}, **STILL)
            if c["body"] == "twelve":
                control = dict(ankle_d=.08)
            exp = r.exp or __import__("trials").experiment()
            jobs = [dict(j, control=control, gaps=False) for j in bench.required(build, exp=exp)], leg_tune.hard(build, exp, control)
            rows = list(crew.map(one, [*jobs[0], *jobs[1]]))
            have[name] = dict(control=control, required=leg_tune.summed(rows[:len(jobs[0])]), hard=leg_tune.summed(rows[len(jobs[0]):]))
            write(name, have[name]["required"]["passed"], "of", have[name]["required"]["of"], "required,", have[name]["hard"]["passed"], "of 36 hard,", have[name]["hard"]["falls"], "falls,", have[name]["hard"]["lean_deg"], "deg")
            leg_tune.keep(candidates={name: have[name]})


def study():
    kept = json.loads(leg_tune.KEPT.read_text(encoding="utf-8"))
    rows = beaten([candidate(n, c, kept) for n, c in BOOK["bodies"].items()])
    checks = []
    for n in ("articulate", "poised"):
        r, t = ready(n)
        for pose, sway, depth, share in (("both feet", 0, 0, None), ("both feet, 14 mm down", 0, 14, None), ("leaning, 20 mm", 20, 0, None), ("one foot", over_foot(r, t, "right", PACE["inside_mm"], None, 7), 7, 1.)):
            for j, (a, b) in from_above(r, t, sway, depth, share).items():
                checks.append(dict(body=n, pose=pose, joint=j, from_above_mNm=round(a, 2), holding_mNm=round(b, 2)))
    return dict(note="Written by engine/character/leg_study.py --write. Do not edit.", candidates=rows, rejected=excluded(), checks=checks)


def written():
    """study.json by the names of the candidates, for pictures and test parts."""
    return {c["name"]: c for c in json.loads(OUT.read_text(encoding="utf-8"))["candidates"]}


F = lambda v, d=0, unit="": "–" if v is None else f"{v:.{d}f}{unit}"
P = lambda v: "–" if v is None else f"{100*v:.0f}%"
MARK = {"drawn": "drawn", "simulated": "simulated", "sums": "sums"}


PLAIN = {"hips_across_mm": "hips {v:.0f} mm across, {l:g} allowed", "hip_wide_mm": "one hip {v:.0f} mm wide, {l:g} allowed", "knee_wide_mm": "knee {v:.0f} mm wide, {l:g} allowed", "shin_wide_mm": "shin {v:.0f} mm wide, {l:g} allowed",
         "leg_deep_mm": "leg {v:.0f} mm deep, {l:g} allowed", "leg_g": "one leg {v:.0f} g, {l:g} allowed", "hold rest": "standing takes {p:.0f}% of rated torque, {q:.0f} allowed", "hold shifted": "80% on one foot takes {p:.0f}%, {q:.0f} allowed",
         "hold single": "one foot takes {p:.0f}%, {q:.0f} allowed", "hold single_worst": "with a heavy body and warm servos {p:.0f}%, {q:.0f} allowed", "stiffness": "with soft servos the ankles are {v:.1f} times as stiff as gravity, {l:g} asked",
         "play max": "{v:.1f}° of play, {l:g} allowed", "play worst": "{v:.1f}° of play at its worst, {l:g} allowed", "rod sine": "a rod too near its dead point", "rod force": "{v:.0f} N in a rod, {l:g} allowed",
         "required trials": "{v:.0f} of {l:g} required trials", "hard cases": "{v:.0f} hard cases, {l:g} asked", "falls": "{v:.0f} falls, {l:g} allowed"}


def verdict(r):
    if not r["misses"]:
        return "Meets every limit"
    out = []
    for m in r["misses"]:
        k, v, lim = m["gate"], m["value"], m["limit"]
        if k.startswith("strength"):                            # the weakest of them says it. leg_loads.py has them all
            continue
        out.append(m["unit"].replace("_", " ") if k == "range" else "cannot bring its weight over one foot" if v is None else "nothing holds the ankles forward and back" if k == "stiffness" and not v else PLAIN[k].format(v=v, p=100*v, l=lim, q=100*lim))
    weak = [m for m in r["misses"] if m["gate"].startswith("strength nominal")]
    if weak:
        out.append(f"{len(weak)} parts bear less than {weak[0]['limit']:g} times their load, the weakest {min(m['value'] for m in weak):.1f} times")
    said = "; ".join(dict.fromkeys(out))
    return said[0].upper()+said[1:]


def tables(s):
    rows = s["candidates"]
    t = ["| | Leg servos | All of Kibi | Legs cost | Holds at rest | 80% on one foot | On one foot | Fold-up factor, soft servos | Required | Hard cases | Falls | Mean lean in them |", "| --- | --: | --: | --: | --: | --: | --: | --: | --: | --: | --: | --: |"]
    for r in rows:
        g = r["trials"]
        t.append(f"| **{r['name']}**, {MARK[r['how']]} | {r['servos']} | {F(r['mass_g'])} g | CA${F(r['cost']['servos_cad']+r['cost'].get('rest_cad', 0))}{'' if 'rest_cad' in r['cost'] else ' + frame'} | {P(r['hold']['rest'])} | {P(r['hold']['shifted'])} | {P(r['hold']['single'])} | "
                 f"{F(r['fold'][1], 2)} | {g['required']['passed'] if g else '–'} | {g['hard']['passed'] if g else '–'} | {g['hard']['falls'] if g else '–'} | {F(g and g['hard']['lean_deg'], 1, '°')} |")
    gates = ["| | What it is | What it can do | Limits it misses | Beaten by |", "| --- | --- | --- | --- | --- |"]
    words = dict(dip="dip", lean="lean at the hips", balance_forward="catch itself forward and back", one_foot="stand on one foot", step="put a foot ahead", turn="turn on its feet")
    for r in rows:
        gates.append(f"| **{r['name']}** | {r['says']} | {', '.join(w for k, w in words.items() if r['can'][k])} | {verdict(r)} | {'not compared, another upper body' if r['beaten_by'] is None else ', '.join(r['beaten_by']) or 'nobody'} |")
    out = ["| Not drawn | Fails | Comes to | Limit | Why |", "| --- | --- | --: | --: | --- |"]
    for x in s["rejected"]:
        out.append(f"| {x['name']} | {x['gate']} | {x['value']:.3g} {x['unit']} | {x['limit']:g} | {' + '.join(f'{k} {v:g}' if k[-1] not in '0123456789' else k for k, v in x['sum'])}. {x['says']} |")
    a, b = (next(r for r in rows if r["name"] == n) for n in ("forks", "rods"))
    size = ["| | Forks, `articulate` | Rods, `poised` | Gate | Concept art |", "| --- | --: | --: | --: | --: |"]
    art = RULES["baseline"]["concept_art"]
    for k, label, d in (("hips_across_mm", "Hips, side to side", art["hips_across_mm"]), ("hip_wide_mm", "One hip, over its turning parts", f"{art['thigh_mm'][0]}, the thigh"), ("knee_wide_mm", "Knee, width", art["knee_wide_mm"]),
                        ("shin_wide_mm", "Shin, width", art["shin_mm"][0]), ("leg_deep_mm", "Leg, front to back", art["shin_mm"][1])):
        size.append(f"| {label} | {a['size'][k]:.0f} mm | {b['size'][k]:.0f} mm | {GATES[k]['max']} mm | {d} mm |".replace(", the thigh mm", " mm, the thigh"))
    size += [f"| One leg | {a['size']['leg_g']:.0f} g | {b['size']['leg_g']:.0f} g | {GATES['leg_g']['max']} g | |", f"| All of Kibi | {a['mass_g']:.0f} g | {b['mass_g']:.0f} g | | |", f"| Printed parts, legs and pelvis | {a['size']['printed_parts']} | {b['size']['printed_parts']} | | |",
             f"| Ten servos | CA${a['cost']['servos_cad']:.0f} | CA${b['cost']['servos_cad']:.0f} | | |", f"| The rest, as much as goes in | CA${a['cost']['rest_cad']:.0f} | CA${b['cost']['rest_cad']:.0f} | | |", f"| The rest, in whole packs | CA${a['cost']['packs_cad']:.0f} | CA${b['cost']['packs_cad']:.0f} | | |"]
    names = [("hip_roll", "Hip, sideways"), ("hip_pitch", "Hip, forward"), ("knee", "Knee"), ("ankle_pitch", "Ankle, forward"), ("ankle_roll", "Ankle, sideways")]
    size.append(f"| Servos and joints in the legs | {a['servos']} | {b['servos']} | | |")
    ends = [{j.name: j.limits for j in body.build([n]).joints} for n in ("articulate", "poised")]
    for j, label in names:                                      # a knee bends to -100 in the drawings, and people count that as 100
        now = [sorted(abs(v) for v in e[f"right_{j}"]) if j == "knee" else e[f"right_{j}"] for e in ends]
        size.append(f"| {label}, turns from | {now[0][0]:g} to {now[0][1]:g}° | {now[1][0]:g} to {now[1][1]:g}° | {GATES['range_deg'][j][0]} to {GATES['range_deg'][j][1]}° | |")
    load = ["| Share of rated torque at the servo | "+" | ".join(f"{w}<br>forks / rods" for w in ("Standing", "80% on one foot", "On one foot", "25 mm down"))+" | Play at the joint, new<br>forks / rods | Play, all at its worst<br>forks / rods |", "| --- |"+" --: |"*6]
    share = lambda r, k, j: P(None if "cannot" in r["loads"][k] else r["loads"][k][f"right_{j}"]["share"])
    for j, label in names:
        load.append(f"| {label} | "+" | ".join(f"{share(a, k, j)} / {share(b, k, j)}" for k in ("rest", "shifted", "single", "deep"))+f" | {a['play'][j][0]:.2f}° / {b['play'][j][0]:.2f}° | {a['play'][j][1]:.2f}° / {b['play'][j][1]:.2f}° |")
    rod = ["| Rod | Torque of the servo arrives | Smallest sine at its ends (0.35 asked) | Most it carries (60 N allowed) |", "| --- | --: | --: | --: |"]
    for j, label in names[:4]:
        v = b["rods"][j]
        rod.append(f"| {label} | {v['leverage'][0]:.2f} to {v['leverage'][1]:.2f} times | {v['sine']:.2f} | {v['force_n']:.0f} N |")
    return dict(compare="\n".join(t), gates="\n".join(gates), rejected="\n".join(out), sizes="\n".join(size), loads="\n".join(load), rods="\n".join(rod))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--write", action="store_true")
    p.add_argument("--trials", action="store_true")
    a = p.parse_args(argv)
    if a.trials:
        trials()
    s = json.loads(json.dumps(study(), default=float))
    shown = tables(s)
    print("\n\n".join(shown.values()))
    apart = max(s["checks"], key=lambda c: abs(c["from_above_mNm"]-c["holding_mNm"]))
    print("Loads from above and from below differ most at", json.dumps(apart))
    if a.write:
        OUT.write_text(json.dumps(s, indent=1, ensure_ascii=False)+"\n", encoding="utf-8")
        put(shown)
        return
    odd = same(json.loads(OUT.read_text(encoding="utf-8")), s) if OUT.exists() else ["there is no study.json yet"]
    if odd:
        raise SystemExit("study.json is out of date. Run again with --write.\n"+"\n".join(odd[:20]))
    print("study.json still fits.")


def put(shown):
    """Tables into the README, between their marks."""
    if READ.exists():
        text = READ.read_text(encoding="utf-8")
        for k, t in shown.items():
            text = re.sub(f"(<!-- {k}: begin -->\n).*?(<!-- {k}: end -->)", lambda m: m[1]+t+"\n"+m[2], text, flags=re.S)
        READ.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
