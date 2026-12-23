"""Second opinions: hand calculation, a smaller step, MuJoCo for motion and distance, CadQuery for distance and STEP."""
import numpy as np

import design as dm
import drive
import gaps as g
import scan as sc


def static_hold(key, spec, body, load_g=20., seconds=1.5):
    """Hold the arm straight out. The simulated drive torque must equal weight times lever, worked out from the parts list."""
    n = round(seconds*1000)+1
    batch = drive.Batch()
    path = np.tile([0., 90.], (n, 1))
    batch.add(key, spec, body, "arm", path, 0*path, load_g)
    r = batch.run()
    q = np.degrees(r["q"][-1, 0])
    # Weight times horizontal lever about the side axis. Lever is measured along the arm, then across it.
    arm, reach = body["arm"], spec["arm"]["length"]
    side, front = np.radians(q[1]), np.radians(q[0])
    along, across = -arm["centre_mm"][2], arm["centre_mm"][0]
    hand = 9.80665e-3*np.cos(front)*(arm["mass_g"]*(along*np.sin(side)-across*np.cos(side))+load_g*reach*np.sin(side))
    got = abs(float(r["torque"][-1, 0, 1])*1e3)
    out = dict(design=spec[key]["id"], load_g=load_g, angle_deg=float(q[1]), hand_calculation_mnm=float(hand), simulated_mnm=got,
               relative=abs(got-hand)/hand, front_drive_mnm=float(r["torque"][-1, 0, 0]*1e3))
    # Weight about the front axis: arm and carrier, sideways by how far their centres sit off it.
    c = body["carrier"]
    off = arm["mass_g"]*arm["centre_mm"][1]+c["mass_g"]*c["centre_mm"][1]
    drop = c["mass_g"]*c["centre_mm"][2]+arm["mass_g"]*(np.sin(side)*across-np.cos(side)*along)-load_g*reach*np.cos(side)
    front_hand = 9.80665e-3*(np.cos(front)*off-np.sin(front)*drop)
    if key == "A":                                  # the fork also carries the reaction of the side drive
        front_hand -= float(r["torque"][-1, 0, 1]*1e3)
    out["front_hand_calculation_mnm"] = float(front_hand)
    return out


def step_halving(key, spec, body, move, cases, load=(20, 0)):
    """Largest change of any angle when the step is halved."""
    import judge
    batch = drive.Batch()
    for case in cases:
        for i in (0, 1):
            batch.add(key, spec, body, "arm", move.path[:, 1+2*i:3+2*i], move.rate[:, 1+2*i:3+2*i], load[i], judge.CASES[case])
    a, b = batch.run(), batch.run(step=drive.STEP/2)
    d = np.degrees(abs(a["q"]-b["q"])).max((0, 2)).reshape(len(cases), 2).max(1)
    return {c: float(v) for c, v in zip(cases, d)}


def mjcf_shoulder(row):
    """The right shoulder as rigid bodies and two springs with play. Written from the parameters, not from drive.py's equations."""
    def inertial(mass, first, about_origin):
        c = first/mass if mass else first
        own = about_origin-mass*((c@c)*np.eye(3)-np.outer(c, c))
        f = " ".join(f"{v:.17g}" for v in (own[0, 0], own[1, 1], own[2, 2], own[0, 1], own[0, 2], own[1, 2]))
        return f'<inertial mass="{mass:.17g}" pos="{" ".join(f"{v:.17g}" for v in c)}" fullinertia="{f}"/>'
    m = row["masses"]
    t, k, h = row["T"], row["K"], row["half"]
    rotor = lambda i: (f'<body name="servo{i}" pos="0 {.2+.1*i} 0"><joint name="m{i}" axis="1 0 0"/>'
                       f'<inertial mass="1e-3" pos="0 0 0" diaginertia="{row["rotor"][i]:.17g} {row["rotor"][i]:.17g} {row["rotor"][i]:.17g}"/></body>')
    spring = lambda i, joints: (f'<fixed name="t{i}" stiffness="{k[i]:.17g}" damping="{k[i]*drive.SETTLE:.17g}" springlength="{-h[i]:.17g} {h[i]:.17g}">'
                                + "".join(f'<joint joint="{j}" coef="{c:.17g}"/>' for j, c in joints if c)+"</fixed>")
    return f"""<mujoco><compiler angle="radian" autolimits="true" boundmass="0" boundinertia="0"/>
<option timestep="{drive.STEP}" gravity="0 0 -9.80665" integrator="Euler"><flag contact="disable" eulerdamp="disable"/></option>
<worldbody><body name="carrier"><joint name="front" axis="1 0 0"/>{inertial(m[0], row["Hc"], row["Ic"])}
<body name="arm"><joint name="side" axis="0 -1 0"/>{inertial(m[1], row["Ha"], row["J"])}</body></body>{rotor(0)}{rotor(1)}</worldbody>
<tendon>{spring(0, [("m0", 1.), ("front", -t[0, 0]), ("side", -t[0, 1])])}{spring(1, [("m1", 1.), ("front", -t[1, 0]), ("side", -t[1, 1])])}</tendon></mujoco>"""


def second_method(key, spec, body, move, load=20., case=None):
    """The same commands and servo law on a MuJoCo model. Returns the largest angle difference per axis in degrees."""
    import mujoco
    batch = drive.Batch()
    batch.add(key, spec, body, "arm", move.path[:, 1:3], move.rate[:, 1:3], load, case)
    row = batch.rows[0]
    factor = {**drive.NOMINAL, **(case or {})}["mass"]
    row["masses"] = (body["carrier"]["mass_g"]*1e-3*factor, body["arm"]["mass_g"]*1e-3*factor+load*1e-3)
    row["half"], row["K"] = np.array(row["half"]), np.array(row["K"])
    ours = batch.run()
    model = mujoco.MjModel.from_xml_string(mjcf_shoulder(row))
    data = mujoco.MjData(model)
    at = {n: model.joint(n).qposadr[0] for n in ("front", "side", "m0", "m1")}
    qa, qm = [at["front"], at["side"]], [at["m0"], at["m1"]]
    data.qpos[qa], data.qpos[qm] = np.radians(move.path[0, 1:3]), ours["servo"][0, 0]
    ctl, T = row["ctl"], row["T"]
    stall, speed, loss, fric = (np.array(row[k]) for k in ("stall", "speed", "coulomb", "friction"))
    electric, slope, planned = stall+loss, stall/speed, np.array(row["planned"])
    steps, tick, delay = (len(move.time)-1)*10, 100, round(ctl["delay_s"]/drive.STEP)
    # Commands rebuilt here from the path, one servo at a time.
    ahead, last = round(ctl["preview_s"]*1e3), len(move.time)-1
    commands = []
    toward = np.linalg.inv(T).T
    for ms in range(0, last+1, 10):
        i, j = min(ms+ahead, last), min(min(ms+ahead, last)+10, last)
        q, v, w = np.radians(move.path[i, 1:3]), np.radians(move.rate[i, 1:3]), np.radians(move.rate[j, 1:3])
        weight = -toward@drive.gravity(q[:1], q[1:], row["plan"][0][None], row["plan"][1][None])[0]
        lead = ctl["speed_lead"]*slope*(T@v)+ctl["gravity_lead"]*weight+ctl["inertia_lead"]*planned*(T@(w-v))/.01
        commands.append(T@q+lead/(ctl["duty_per_rad"]*electric))
    saved = np.zeros((last+1, 2))
    saved[0] = data.qpos[qa]
    volts = row["volts"]
    for k in range(steps):
        command = commands[min(max(0, (k-delay)//tick), len(commands)-1)]
        duty = np.clip(ctl["duty_per_rad"]*(command-data.qpos[qm]), -1, 1)
        w = data.qvel[qm]
        data.qfrc_applied[qm] = electric*duty*volts-slope*w-fric*np.tanh(w/drive.CREEP)
        mujoco.mj_step(model, data)
        if (k+1) % 10 == 0:
            saved[(k+1)//10] = data.qpos[qa]
    d = np.degrees(abs(saved-ours["q"][:, 0]))
    return dict(design=spec[key]["id"], gesture=move.name, load_g=load, front_deg=float(d[:, 0].max()), side_deg=float(d[:, 1].max()),
                version=mujoco.__version__)


def _mesh(shape):
    return " ".join(f"{x*1e-1:.17g}" for x in shape.v.ravel())


def mujoco_gaps(design, poses, pairs, fore_aft=0., reach=20.):
    """Distances from MuJoCo's own convex routine, in cm there. No answer is returned as nan, never as a contact."""
    import mujoco
    names = sorted({i for p in pairs for i in p})
    assets, bodies = [], {}
    for i in names:
        p = design.parts[i]
        if len(p.shape.v) > 2:
            assets.append(f'<mesh name="p{i}" vertex="{_mesh(p.shape)}" inertia="convex"/>')
            geom = f'<geom name="p{i}" type="mesh" mesh="p{i}"/>'
        else:
            a, b = p.shape.v[0]*.1, p.shape.v[-1]*.1
            geom = f'<geom name="p{i}" type="capsule" size="{p.shape.r*.1:.17g}" fromto="{" ".join(f"{x:.17g}" for x in (*a, *b))}"/>'
        bodies.setdefault(p.link, []).append(geom)
    xml = (f'<mujoco><option><flag gravity="disable"/></option><asset>{"".join(assets)}</asset><worldbody>'
           + "".join(f'<body name="{l}" mocap="true">{"".join(gs)}</body>' for l, gs in bodies.items())+"</worldbody></mujoco>")
    model = mujoco.MjModel.from_xml_string(xml)
    model.opt.ccd_tolerance, model.opt.ccd_iterations = 1e-6, 50
    data = mujoco.MjData(model)
    out = np.full((len(poses), len(pairs)), np.nan)
    for t, q in enumerate(np.atleast_2d(poses)):
        f = dm.frames(q, design.pivot, fore_aft)
        for l in bodies:
            k = model.body(l).mocapid[0]
            r, p = f[l]
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, r[0].ravel())
            data.mocap_quat[k], data.mocap_pos[k] = quat, p[0]*.1
        mujoco.mj_forward(model, data)
        for n, (i, j) in enumerate(pairs):
            a, b = design.parts[i].shape, design.parts[j].shape
            d = mujoco.mj_geomDistance(model, data, model.geom(f"p{i}").id, model.geom(f"p{j}").id, reach*.1, None)*10
            if abs(d) < 1e-12:      # its routine for two meshes sometimes gives up and returns exactly zero
                continue
            # Meshes carry no radius there. Capsules do.
            out[t, n] = d-(a.r if len(a.v) > 2 else 0)-(b.r if len(b.v) > 2 else 0)
    return out


def engine_agreement(design, seed=41, count=60, extra=(), cad=60):
    """Random poses plus any limiting ones, on the pairs that come near each other. Only separated pairs are compared."""
    rng = np.random.default_rng(seed)
    lim = design.spec["limits"]
    low = np.array([lim["yaw"][0], lim["front"][0], lim["side"][0], lim["front"][0], lim["side"][0]])
    high = np.array([lim["yaw"][1], lim["front"][1], lim["side"][1], lim["front"][1], lim["side"][1]])
    poses = np.vstack([low+(high-low)*rng.random((count, 5)), *[np.atleast_2d(e) for e in extra]])
    f = dm.frames(poses, design.pivot)
    pairs, ours = [], []
    for i, j, _ in design.pairs:
        a, b = design.parts[i], design.parts[j]
        v = g.measure(a.shape, b.shape, *f[a.link], *f[b.link])
        if (v < 10).any():
            pairs.append((i, j)), ours.append(v)
    ours = np.array(ours).T
    theirs = mujoco_gaps(design, poses, pairs)
    silent = np.isnan(theirs)
    near = (ours > .05) & (ours < 10) & ~silent
    d = np.where(near, abs(ours-theirs), 0)
    t, n = np.unravel_index(d.argmax(), d.shape)
    # Both must also call the same pairs overlapping.
    clash = int((((ours < -.05) != (theirs < -.05)) & ~silent).sum())
    # Where MuJoCo gave no answer the CAD kernel takes its place, on the nearest separated ones.
    left = sorted(zip(*np.nonzero(silent & (ours > .05))), key=lambda k: ours[k])[:cad]
    other = [abs(cad_gap(design, poses[a], pairs[b])-ours[a, b]) for a, b in left]
    return dict(compared=int(near.sum()), poses=len(poses), largest_mm=float(d.max()), overlap_disagreements=clash,
                without_answer=int((silent & (ours > .05)).sum()), checked_in_cad=len(other), largest_cad_mm=float(max(other, default=0.)),
                pair=[design.parts[k].name for k in pairs[n]], pose=poses[t].tolist())


def cad_shape(shape):
    """A collision shape rebuilt as a boundary solid. The rounded torso keeps its core and its radius apart."""
    import cadquery as cq
    if len(shape.v) == 2:
        a, b = (cq.Vector(*v) for v in shape.v)
        d = b-a
        body = cq.Solid.makeCylinder(shape.r, d.Length, a, d)
        return body.fuse(cq.Solid.makeSphere(shape.r, a, angleDegrees1=-90), cq.Solid.makeSphere(shape.r, b, angleDegrees1=-90)), 0.
    faces = []
    for n, o in zip(shape.n, shape.o):
        on = shape.v[abs(shape.v@n-o) < 1e-7]
        middle = on.mean(0)
        u = on[0]-middle
        u = u/np.linalg.norm(u)
        turn = np.arctan2((on-middle)@np.cross(n, u), (on-middle)@u)
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*p) for p in on[np.argsort(turn)]], close=True)))
    return cq.Solid.makeSolid(cq.Shell.makeShell(faces)), shape.r


def cad_gap(design, pose, pair, fore_aft=0.):
    """The same pair and pose measured by the CAD kernel on rebuilt solids."""
    import cadquery as cq
    f = dm.frames(np.atleast_2d(pose), design.pivot, fore_aft)
    placed, inflate = [], 0.
    for i in pair:
        s, r = cad_shape(design.parts[i].shape)
        m, p = (x[0] for x in f[design.parts[i].link])
        placed.append(s.moved(cq.Location(cq.Plane(cq.Vector(*p), cq.Vector(*m[:, 0]), cq.Vector(*m[:, 2])))))
        inflate += r
    return placed[0].distance(placed[1])-inflate


def real_gap(rows, design, pose, pair, fore_aft=0.):
    """Distance between the actual modelled solids behind a limiting pair. It can only be larger."""
    import solids as sd
    links = [design.parts[i].link for i in pair]
    f = dm.frames(np.atleast_2d(pose), design.pivot, fore_aft)
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    import cadquery as cq
    groups = [cq.Compound.makeCompound(sd.place([r for r in rows if r.link == l], f)) for l in links]
    d = BRepExtrema_DistShapeShape(groups[0].wrapped, groups[1].wrapped)
    return float(d.Value())


def step_roundtrip(rows, design, path):
    """Write one assembly, read it back, and compare every part's size and place with the design."""
    import cadquery as cq
    import solids as sd
    assembly = cq.Assembly(name=design.id)
    placed = sd.place(rows, dm.frames(np.zeros((1, 5)), design.pivot))
    for r, s in zip(rows, placed):
        assembly.add(s, name=r.name, color=cq.Color(*(int(sd.COLOURS[r.colour][i:i+2], 16)/255 for i in (1, 3, 5))))
    assembly.export(str(path), mode="default")
    import fit, moves
    loaded = cq.Assembly.importStep(str(path)).objects
    named = {r.name: loaded[r.name].toCompound() for r in rows}
    interfaces = fit.interfaces(named, design.key, design.spec, moves.experiment()["gates"]["running_gap_mm"]["value"])
    if interfaces["problems"]:
        raise ValueError(f"STEP interface failure: {interfaces['problems']}")
    back = cq.importers.importStep(str(path))
    found = [s for v in back.vals() for s in v.Solids()]
    want = [s for p in placed for s in p.Solids()]
    if len(found) != len(want):
        raise ValueError(f"The STEP file holds {len(found)} solids instead of {len(want)}")
    box = lambda s: np.array([getattr(s.BoundingBox(), k) for k in ("xmin", "xmax", "ymin", "ymax", "zmin", "zmax")])
    key = lambda s: tuple(np.round([*s.Center().toTuple(), s.Volume()], 2))
    worst, volume = 0., 0.
    for a, b in zip(sorted(want, key=key), sorted(found, key=key)):
        worst = max(worst, float(abs(np.array(a.Center().toTuple())-b.Center().toTuple()).max()))
        volume = max(volume, abs(a.Volume()-b.Volume())/a.Volume())
    # Dimensions a person would check first, read from the reimported shapes.
    whole = box(cq.Compound.makeCompound(found))
    spec, h = design.spec, design.spec["head"]
    bearings = sorted(s.Center().x for n, s in named.items() if n.endswith("outer bearing"))
    return dict(interfaces=interfaces, solids=len(found), largest_shift_mm=worst, largest_volume_change=volume,
                width_across_ears_mm=float(max(whole[1]-whole[0], 0)), arm_tip_z_mm=float(min(box(s)[4] for s in found)),
                bearing_centres_mm=bearings, expected=dict(arm_tip_z_mm=-(spec["arm"]["length"]+spec["arm"]["radius"]),
                                                           width_across_ears_mm=h["width"]+2*h["ear_out"]))
