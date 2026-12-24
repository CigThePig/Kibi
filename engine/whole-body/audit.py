"""Cross-checks that do not trust the model: the same quantity worked out a second way, for one robot.

    python audit.py [L2-SC09 ...]

Each check returns its numbers and ok. A robot whose audit fails gets no verdict from its trials.
"""
import math

import cadquery as cq
import mujoco
import numpy as np

import cad
import clearances
import costs
import host
import mass
import plant as pl
import robot as rb
import trials

PLAY = ("roll play",)
POSE = {"L2": dict(waist=4., squat=21.), "L10": {**{f"{s}_{k}": v for s in ("right", "left") for k, v in (("hip_roll", 5.), ("hip_pitch", 21.), ("knee", -38.), ("ankle_pitch", 15.), ("ankle_roll", -3.))}, "left_knee": -30.}}
ARMS = dict(yaw=17., right_front=30., right_side=75., left_front=12., left_side=40.)


def row(ok, **more):
    return dict(ok=bool(ok), **more)


def by_mesh(shape):
    """Volume and centre from a surface mesh, without the CAD kernel's own integrals."""
    v, t = shape.tessellate(.03, .15)
    p = np.array([q.toTuple() for q in v])[np.array(t)]
    six = np.einsum("ij,ij->i", p[:, 0], np.cross(p[:, 1], p[:, 2]))
    return six.sum()/6, (six[:, None]*p.sum(1)).sum(0)/4/six.sum()


def masses(robot, table, rows, plant):
    """One total from the part list, one from the links, one from the physics, and the upper body against PR 2."""
    parts = sum(r.mass for r in rows)
    links = sum(v["mass_g"] for v in table["links"].values())
    model = plant.mass*1e3
    upper = sum(r.mass for r in rows if r.group == "upper")
    merged = costs.merged()["mass_g"]
    ok = abs(parts-links) < .01 and abs(parts-model) < .01 and abs(upper-merged) < .5 and len({r.name for r in rows}) == len(rows)
    return row(ok, parts_g=round(parts, 3), links_g=round(links, 3), physics_g=round(model, 3), upper_g=round(upper, 2), merged_upper_g=merged)


def pieces(robot, rows):
    """Every servo and every electronics record exactly once."""
    servos = [r for r in rows if r.colour == "servo"]
    want = sum(rb.actuator(robot.upper_spec, j.servo)["mass"] for j in robot.driven)
    have = sum(r.mass for r in servos)
    boxes = sorted(r.name for r in rows if r.group == "electronics")
    return row(len(servos) == len(robot.driven) and abs(want-have) < .01 and boxes == sorted(robot.design["torso_contents"]), servos=len(servos), driven_joints=len(robot.driven), servo_g=round(have, 2), expected_servo_g=round(want, 2), electronics=boxes)


def centres(robot, rows, plant):
    """Centre of mass of all placed solids, integrated over their meshes, against the physics."""
    placed = clearances.posed(robot, rows, rb.rest(robot))
    m = np.array([r.mass for r in rows])
    c = np.array([by_mesh(s)[1] for s in placed])
    drawn = m@c/m.sum()
    plant.place(rb.rest(robot))
    d = plant.d
    seen = (d.subtree_com[plant.torso]-d.xpos[plant.torso])*1e3
    gap = float(np.linalg.norm(drawn-seen))
    return row(gap < .05, drawn_mm=np.round(drawn, 3).tolist(), physics_mm=np.round(seen, 3).tolist(), apart_mm=round(gap, 4))


def frames(robot, plant):
    """Every link of the physics against plain rotations at an uneven pose. A reversed or misplaced joint shows here."""
    angles = {**ARMS, **POSE[robot.lower]}
    plant.place(angles)
    d, m = plant.d, plant.m
    base_r, base_p = d.xmat[plant.torso].reshape(3, 3), d.xpos[plant.torso]
    want = rb.frames(robot, rb.complete(robot, angles))
    worst, turn, name = 0., 0., ""
    for link, (r, p) in want.items():
        b = m.body(link).id
        off = float(np.linalg.norm(base_r.T@(d.xpos[b]-base_p)*1e3-p))
        a = math.degrees(math.acos(np.clip((np.trace((base_r.T@d.xmat[b].reshape(3, 3)).T@r)-1)/2, -1, 1)))
        if off+a > worst+turn:
            worst, turn, name = off, a, link
    return row(worst < 1e-3 and turn < 1e-3, worst_mm=round(worst, 6), worst_deg=round(turn, 6), link=name)


def axes(robot, rows):
    """Each lower joint's axis must run through a round face drawn on both parts it joins."""
    import exports
    found, bad = {}, []
    for j in robot.joints[5:]:
        def nearest(link, at):
            best = 9.
            for r in rows:
                if r.link != link:
                    continue
                for p, u, radius in exports.cylinders(r.shape):
                    if abs(abs(u@np.array(j.axis, float))-1) < 1e-6:
                        best = min(best, float(np.linalg.norm(np.cross(np.array(at, float)-p, u))))
            return best
        found[j.name] = [round(nearest(j.child, (0, 0, 0)), 4), round(nearest(j.parent, j.at), 4)]
        if max(found[j.name]) > .01:
            bad.append(j.name)
    return row(not bad, off_axis_mm=found, bad=bad)


def free(plant):
    """Nothing may hold the robot up except its soles."""
    m, d = plant.m, plant.d
    roots = [i for i in range(1, m.nbody) if m.body_parentid[i] == 0]
    why = []
    if len(roots) != 1 or roots[0] != plant.torso:
        why.append("more than one body hangs on the world")
    if m.njnt == 0 or m.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE or m.jnt_bodyid[0] != plant.torso or (m.jnt_type == mujoco.mjtJoint.mjJNT_FREE).sum() != 1:
        why.append("the torso does not float freely")
    if m.nmocap or (m.eq_type != mujoco.mjtEq.mjEQ_JOINT).any():
        why.append("a body is tied to a point")
    if m.nu != len(plant.names) or (m.actuator_trntype != mujoco.mjtTrn.mjTRN_JOINT).any() or not all(m.joint(int(j)).name.endswith(" rotor") for j in m.actuator_trnid[:, 0]):
        why.append("something other than a servo drives the robot")
    if m.body_gravcomp.any() or abs(np.linalg.norm(m.opt.gravity)-pl.G) > 1e-6:
        why.append("gravity is reduced")
    if m.dof_damping[:6].any() or m.dof_frictionloss[:6].any() or m.jnt_stiffness[0] or m.opt.viscosity or m.opt.density:
        why.append("the free base is damped")
    if d.xfrc_applied.any() or d.qfrc_applied.any():
        why.append("a force is applied before the start")
    fixed = [m.geom(i).name for i in range(m.ngeom) if m.geom_bodyid[i] == 0]
    if fixed != ["floor"]:
        why.append("the floor is not the only fixed shape")
    allowed = {(plant.floor, int(i)) for i in np.flatnonzero(plant.sole >= 0)}
    held = [i for i in range(m.npair) if (min(m.pair_geom1[i], m.pair_geom2[i]), max(m.pair_geom1[i], m.pair_geom2[i])) in allowed]
    if len(held) != 16 or m.geom_contype.any() or m.geom_conaffinity.any():
        why.append("the soles do not make up the declared contact")
    return row(not why, why=why)


def standing(robot, table, text=None, seconds=2.5):
    """After settling, the floor carries exactly the weight and every servo holds what moments by hand predict."""
    move = host.Motion("audit", trials.grid(seconds))
    rec = trials.run(robot, table, move, text=text, control=dict(balance=False))
    if rec["ended"] != "complete":
        return row(False, why=rec["ended"]), row(False, why=rec["ended"])
    last = rec["time"] > seconds-.5
    down = float(rec["load"][last].sum(1).mean())
    weight = sum(p["mass_g"] for p in table["parts"])*1e-3*pl.G
    w = row(abs(down/weight-1) < .005, floor_n=round(down, 4), weight_n=round(weight, 4))
    # Hand calculation with the lean and loads the trial really ended with.
    up = rec["up"][-1]
    tilt = math.degrees(math.acos(min(1., up[2])))
    lower = [n for n in rec["names"] if n not in rb.UPPER_JOINTS]
    seen = {n: float(rec["torque"][last][:, rec["names"].index(n)].mean()) for n in lower}
    hand = by_hand(robot, table, rec, last)
    apart = {n: abs(seen[n]-hand[n]) for n in lower}
    rated = {j.name: rb.actuator(robot.upper_spec, j.servo)["rated"]*1e-3 for j in robot.driven}
    name = max(apart, key=lambda n: apart[n]/rated[n])
    t = row(apart[name] < .05*rated[name], torque_mNm={n: round(v*1e3, 2) for n, v in seen.items()}, by_hand_mNm={n: round(v*1e3, 2) for n, v in hand.items()}, worst=name, apart_mNm=round(apart[name]*1e3, 3), tilt_deg=round(tilt, 3))
    return w, t


def by_hand(robot, table, rec, last):
    """Moments about each servo axis from the saved pose, the link masses and the measured floor forces."""
    import score
    k = np.flatnonzero(last)[-1]
    q = rec["qpos"][k].astype(float)
    angles = {j.name: math.degrees(q[rec["joints"][j.name]]) for j in robot.joints}
    f = rb.frames(robot, angles, (score.matrix(q[3:7]), q[:3]*1e3))
    if robot.lower == "L2":
        # Virtual work for one servo at a time, with every foot free to follow. The floor moves nothing, so only heights count.
        out = {}
        for n in ("waist", "squat"):
            e = .05
            level = []
            for s in (-e, e):
                a = dict(angles)
                for j in robot.joints:
                    if j.name == n:
                        a[j.name] += s
                    elif j.follows and j.follows[0] == n:
                        a[j.name] += s*j.follows[1]
                g = rb.frames(robot, a)
                r, p = g["right_foot"] if n == "squat" else g["pelvis"]
                r0, p0 = f["right_foot"] if n == "squat" else f["pelvis"]
                turn = r0@r.T                       # keep the standing part where it is
                c = sum(table["links"][l]["mass_g"]*(turn@(g[l][0]@np.array(table["links"][l]["centre_mm"])+g[l][1]-p)+p0) for l in robot.links)
                level.append(c[2])
            out[n] = (level[1]-level[0])/math.radians(2*e)*pl.G*1e-6
        return out
    out = {}
    for i, side in enumerate(("right", "left")):
        chain = [j for j in robot.joints if j.child.startswith(f"{side}_") and j.name not in rb.UPPER_JOINTS]
        load = float(rec["load"][k][i])
        at_floor = np.array([*rec["cop"][k][i], 0.])
        for n, j in enumerate(chain):
            at = f[j.child][1]
            axis = f[j.parent][0]@np.array(j.axis, float)
            moment = np.cross(at_floor-at, [0, 0, load])*1e-3
            for q_ in chain[n:]:
                l = table["links"][q_.child]
                r, p = f[q_.child]
                moment = moment+np.cross(r@np.array(l["centre_mm"])+p-at, [0, 0, -l["mass_g"]*1e-3*pl.G])*1e-3
            out[j.name] = -float(axis@moment)
    return out


def check(robot, table=None, rows=None, text=None):
    """Every cross-check for one robot. rows and text let the tests hand in a broken robot."""
    table = table or mass.table(robot)
    rows = rows or cad.everything(robot)
    plant = pl.Plant(robot, table, text=text)
    out = dict(mass=masses(robot, table, rows, plant), pieces=pieces(robot, rows), free_base=free(plant), centre=centres(robot, rows, plant), frames=frames(robot, plant), axes=axes(robot, rows))
    out["weight_on_floor"], out["holding_torque"] = standing(robot, table, text)
    return dict(id=robot.id, ok=all(v["ok"] for v in out.values()), checks=out)


def job(build):
    return check(rb.build(**build))


if __name__ == "__main__":
    import json
    import sys
    book = rb.read("candidates")["candidates"]
    for cid in sys.argv[1:] or book:
        c = book[cid]
        r = check(rb.build(c["lower"], c["servos"]))
        print(r["id"], "ok" if r["ok"] else "PROBLEM")
        for k, v in r["checks"].items():
            print("  ", "ok " if v["ok"] else "BAD", k, json.dumps({a: b for a, b in v.items() if a != "ok"})[:420])
