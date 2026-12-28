"""The physical robot in MuJoCo: a free body on a floor, moved only by motor voltage. SI units inside.

Every driven joint is a rotor with its own inertia, back-EMF and dry friction, tied to the link through gear play.
The controller sees the rotor encoder and the IMU, never the true pose. Nothing here holds the robot up except its soles.
"""
import math
from xml.sax.saxutils import quoteattr

import mujoco
import numpy as np

import robot as rb
import rods
from upper import drive

G, MM = 9.80665, 1e-3
VOLTS = 6.
STEP = 5e-4
HARD = 'solimp="0.9995 0.9999 0.0001"'          # light links carry the whole robot, so joints must not give way like soft springs
HARD_L = 'solimplimit="0.9995 0.9999 0.0001"'
IDLE_A = 0.006              # published idle current of the SCS0009, used for every servo
CASE = dict(floor_friction=.7, floor_slope_deg=0., slope_toward_deg=0., mass_factor=1., com_shift_mm=[0., 0.], hand_load_g=0., lash_deg=.5, link_play_deg=.8,
            servo_gain_factor=1., friction_factor=1., rotor_factor=1., supply_v=VOLTS, source_ohm=.1, limit_a=0., delay_ms=10, zero_error_deg=0., cup_g=0.)          # limit_a is what the supply gives at most, 0 for no limit. cup_g is a cup held between both hands, half its weight in each
SPUR_PLAY = math.degrees(.08/6.5)       # gear stage in front of each B2 shoulder's front axis


def settings(case=None):
    out = {**CASE, **(case or {})}
    if set(out) != set(CASE):
        raise ValueError(f"Unknown case setting {set(out)-set(CASE)}")
    return out


def rounded(x, y, r):
    """Eight points where the straight edges of a sole end. The sole can only push inside them."""
    return [(a, b) for a in (x[0], x[1]) for b in (y[0]+r, y[1]-r)]+[(a, b) for a in (x[0]+r, x[1]-r) for b in (y[0], y[1])]


def boxes(robot):
    """Plain collision shapes used to notice contact that should not happen. (link, name, kind, size, position), mm.

    A capsule runs down -Z of its link. Its size is (radius, start, end). A hull is any convex body: its size is (corners, edges, normals, offsets).
    """
    if robot.shapes is not None:
        return robot.shapes
    spec, d = robot.upper_spec, robot.dims
    h, t, arm = spec["head"], spec["torso"], spec["arm"]
    out = [("head", "head", "box", (h["width"]/2, h["depth"]/2, h["height"]/2), (0, 0, h["edge"]+h["height"]/2)),
           ("torso", "torso", "box", (t["half_width"], t["half_depth"], (t["top"]-t["bottom"])/2), (0, 0, (t["top"]+t["bottom"])/2))]
    for side, s in rb.SIDES:
        out.append((f"{side}_arm", f"{side} arm", "capsule", (arm["radius"], -30., -arm["length"]), (0, 0, 0)))
    if robot.lower == "L10":
        q, w = d["d"], d["wide"]
        for side, s in rb.SIDES:
            f = d["foot"]
            fx = sorted((s*f["x"][0], s*f["x"][1]))
            out += [("torso", f"{side} hip housing", "box", (13.4, 14., 7.), (s*(d["leg_x"]-5.7), 12., -145.+q["hip_roll_z"])),
                    (f"{side}_thigh", f"{side} thigh", "box", (w["width"]/2, 7.4, d["half"]/2-3), (0, 0, -d["half"]/2)),
                    (f"{side}_shin", f"{side} shin", "box", (w["width"]/2, 7.4, d["half"]/2-5), (0, 0, -d["half"]/2)),
                    (f"{side}_foot", f"{side} shoe", "box", ((fx[1]-fx[0])/2, (f["y"][1]-f["y"][0])/2, 1.), ((fx[0]+fx[1])/2, sum(f["y"])/2, d["sole_z"]+2.5))]
    else:
        q = d["d"]
        out.append(("pelvis", "pelvis", "box", (16.5, 16., 12.), (0, -2., -7.)))
        for side, s in rb.SIDES:
            f = d["foot"]
            fx = sorted((s*f["x"][0], s*f["x"][1]))
            out += [("thighs", f"{side} thigh", "box", (2., 3.4, d["half"]/2-3), (s*d["leg_x"], 0, -d["half"]/2)),
                    (f"{side}_shin", f"{side} shin", "box", (2., 3.4, d["half"]/2-3), (0, 0, -d["half"]/2)),
                    (f"{side}_foot", f"{side} shoe", "box", ((fx[1]-fx[0])/2, (f["y"][1]-f["y"][0])/2, 1.), ((fx[0]+fx[1])/2, sum(f["y"])/2, d["sole_z"]+3.))]
    return out


def servo_model(robot, joint, case):
    """Motor constants of one driven joint at its output, in SI."""
    a = rb.actuator(robot.upper_spec, joint.servo)
    gear = robot.dims.get("gears", {}).get(joint.name)
    if gear:                                                    # a pair of gears behind the servo: seen from the joint it is quicker or stronger, and part of the torque is lost
        k, share = gear["ratio"], gear["efficiency"]
        a = dict(a, stall=a["stall"]*share/k, rated=a["rated"]*share/k, coulomb=a["coulomb"]/k, no_load_rpm=a["no_load_rpm"]*k, rotor_inertia=a["rotor_inertia"]/k**2, resolution_deg=a["resolution_deg"]*k)
    stall, coulomb, speed = a["stall"]*MM, a["coulomb"]*MM, a["no_load_rpm"]*math.pi/30
    play = case["lash_deg"]*a.get("lash_factor", 1.)+(robot.dims.get("front_gear_deg", SPUR_PLAY) if joint.name.endswith("_front") else 0.)
    play = play*gear["ratio"]+gear["play_deg"] if gear else play
    rod = (robot.dims.get("rods") or {}).get(joint.name)
    if rod:                                                     # a crank and a rod behind the servo. Everything here stays at the servo, and the slope of the rod carries it to the joints
        share = rod.get("efficiency", 1.)
        a = dict(a, rated=a["rated"]*share)
        stall *= share
        play += rod.get("play_deg", 0.)*case["link_play_deg"]/CASE["link_play_deg"]         # balls and bearings wear like the pins of other bodies
    return dict(stall=stall, rated=a["rated"]*MM, electric=stall+coulomb, slope=stall/speed, friction=coulomb*case["friction_factor"], rotor=a["rotor_inertia"]*case["rotor_factor"], volts=a["volts"],
                play=math.radians(play), amps=a["stall_a"], lost=max(0., a.get("no_load_a", 0.)-coulomb/(stall+coulomb)*a["stall_a"]), step=math.radians(a["resolution_deg"]), speed=speed, name=joint.servo)


def reached(robot, name):
    """The joints a servo moves: its own, or those at the end of its rod."""
    rod = (robot.dims.get("rods") or {}).get(name)
    return [name] if not rod else list(rod["joints"]) if rod["kind"] == "ratio" else [c[0] for c in rod["chain"]]


def held(j):
    """How a part that is bolted on at an angle is turned, for the body tag of a model."""
    a = math.radians(j.hold)/2
    return f' quat="{math.cos(a):.12g} {" ".join(f"{math.sin(a)*x:.12g}" for x in j.axis)}"' if j.fixed and j.hold else ""


def sprung(robot, j):
    """The spring around a joint, for its tag in a model. It pushes the joint back to 0, and is wound up already when it gets there."""
    s = robot.dims.get("springs", {}).get(j.name)
    return f' stiffness="{s["rate"]*MM*180/math.pi:.9g}" springref="{-math.radians(s["zero"]/s["rate"]):.9g}"' if s else ""


def xml(robot, table, case=None, step=STEP, contact=1., planner=False):
    """The whole model as text, so it can be read, diffed and saved. planner drops the floor, play and rotors."""
    c = settings(case)
    out = []
    put = out.append
    lean, toward = math.radians(c["floor_slope_deg"]), math.radians(c["slope_toward_deg"])
    # A tilted table seen from the table: gravity leans toward the low side.
    g = (G*math.sin(lean)*math.cos(toward), G*math.sin(lean)*math.sin(toward), -G*math.cos(lean))
    put(f'<mujoco model={quoteattr(robot.id)}><compiler angle="radian" autolimits="true" inertiafromgeom="false" balanceinertia="false" boundmass="0"/>')
    put(f'<option timestep="{step}" gravity="{g[0]:.9g} {g[1]:.9g} {g[2]:.9g}" integrator="implicitfast" cone="elliptic" impratio="10" iterations="60" tolerance="1e-10"/>')
    hulls = [(name, size) for _, name, kind, size, _ in boxes(robot) if kind == "hull"]
    if hulls:
        put('<asset>'+"".join(f'<mesh name={quoteattr(name)} vertex="{" ".join(f"{x*MM:.9g}" for v in size[0] for x in v)}"/>' for name, size in hulls)+'</asset>')
    put('<default><geom contype="0" conaffinity="0"/></default><worldbody>')
    put('<geom name="floor" type="plane" size="1 1 .1"/>')
    children = {}
    for j in robot.joints:
        children.setdefault(j.parent, []).append(j)
    shapes = {}
    for link, name, kind, size, at in boxes(robot):
        shapes.setdefault(link, []).append((name, kind, size, at))
    fmt = lambda v, k=1.: " ".join(f"{float(x)*k:.9g}" for x in v)

    def body(link):
        row = table["links"][link]
        m = row["mass_g"]*1e-3*c["mass_factor"]
        p = np.array(row["centre_mm"])*MM
        inertia = np.array(row["inertia_kgm2"])*c["mass_factor"]
        inertia = inertia-m*((p@p)*np.eye(3)-np.outer(p, p))
        if link == "torso":
            p = p+np.array([*c["com_shift_mm"], 0])*MM
        i = inertia
        put(f'<inertial pos="{fmt(p)}" mass="{m:.9g}" fullinertia="{i[0, 0]:.9g} {i[1, 1]:.9g} {i[2, 2]:.9g} {i[0, 1]:.9g} {i[0, 2]:.9g} {i[1, 2]:.9g}"/>')
        for name, kind, size, at in shapes.get(link, []):
            name = quoteattr(name)                              # a part can have any name, with quotes too
            if kind == "hull":
                put(f'<geom name={name} type="mesh" mesh={name} pos="{fmt(at, MM)}"/>')
            elif kind == "box":
                put(f'<geom name={name} type="box" size="{fmt(size, MM)}" pos="{fmt(at, MM)}"/>')
            else:
                put(f'<geom name={name} type="capsule" size="{size[0]*MM:.9g}" fromto="0 0 {size[1]*MM:.9g} 0 0 {size[2]*MM:.9g}"/>')
        if link.endswith("_foot"):
            s = 1 if link.startswith("right") else -1
            f = robot.dims["foot"]
            for k, (x, y) in enumerate(rounded(f["x"], f["y"], f.get("corner", 6.))):
                put(f'<geom name="{link} sole {k}" type="sphere" size="0.0005" pos="{fmt((s*x, y, robot.dims["sole_z"]+.5), MM)}"/>')
            put(f'<site name="{link}" pos="{fmt((s*sum(f["x"])/2, sum(f["y"])/2, robot.dims["sole_z"]), MM)}" size="0.001"/>')
        if link == "torso":
            put(f'<site name="imu" pos="0 0 {robot.dims.get("imu_z", -46.)*MM:.9g}" size="0.001"/>')
        for j in children.get(link, []):
            put(f'<body name="{j.child}" pos="{fmt(j.at, MM)}"{held(j)}>')
            if j.fixed:
                body(j.child)
                put('</body>')
                continue
            put(f'<joint name="{j.name}" type="hinge" axis="{fmt(j.axis)}" range="{math.radians(j.limits[0]):.9g} {math.radians(j.limits[1]):.9g}" solreflimit="0.004 1" {HARD_L} armature="1e-7"{sprung(robot, j)}/>')
            if j.play and not planner:
                half = math.radians(c["link_play_deg"])/2
                put(f'<joint name="{j.child} roll play" type="hinge" axis="0 1 0" range="{-half:.9g} {half:.9g}" solreflimit="0.002 1" {HARD_L} armature="1e-7" damping="1e-5"/>')
            body(j.child)
            put('</body>')
            if j.servo and not planner:
                s = servo_model(robot, j, c)
                put(f'<body name="{j.name} rotor" pos="{fmt(j.at, MM)}"><inertial pos="0 0 0" mass="1e-9" diaginertia="1e-12 1e-12 1e-12"/>'
                    f'<joint name="{j.name} rotor" type="hinge" axis="{fmt(j.axis)}" armature="{s["rotor"]:.9g}" damping="{s["slope"]:.9g}" frictionloss="{s["friction"]:.9g}" solreffriction="0.002 1"/></body>')

    put('<body name="torso" pos="0 0 0.145"><freejoint name="root"/>')
    body("torso")
    put('</body>')
    for link, tip, m in ([(*robot.palm("right"), c["hand_load_g"]*1e-3)] if c["hand_load_g"] > 0 else [])+([(*robot.palm(s), c["cup_g"]/2*1e-3) for s, _ in rb.SIDES] if c["cup_g"] > 0 else []):
        if planner:
            break
        text = "".join(out)
        tag = f'<body name="{link}"'
        a = text.index(tag)
        # After the arm's own joint and inertia, as a body of its own at the fingertip.
        b = text.index('/>', text.index('<inertial', a))+2
        what = "payload" if link.startswith("right") and "payload" not in text else f"payload {link}"
        load = f'<body name="{what}" pos="0 0 {tip[2]*MM:.9g}"><inertial pos="0 0 0" mass="{m:.9g}" diaginertia="{m*2.5e-5:.9g} {m*2.5e-5:.9g} {m*2.5e-5:.9g}"/></body>'
        # MuJoCo wants geoms before bodies only by habit, not by rule.
        out[:] = [text[:b]+load+text[b:]]
    put('</worldbody>')
    if not planner:
        ref = .004*contact
        mu = c["floor_friction"]
        put('<contact>')
        for side, _ in rb.SIDES:
            for k in range(8):
                put(f'<pair geom1="floor" geom2="{side}_foot sole {k}" condim="3" friction="{mu} {mu} 0.005 0.0001 0.0001" solref="{ref:.9g} 1"/>')
        for a, b in stray_pairs(robot):
            put(f'<pair geom1={quoteattr(a)} geom2={quoteattr(b)} condim="3" friction="0.4 0.4 0.005 0.0001 0.0001" solref="0.004 1"/>')
        put('</contact><tendon>')
        train = rods.Train(robot)
        slope = train.slope(np.radians([rb.rest(robot)[n] for n in train.names])) if train else None
        for i, j in enumerate(robot.driven):
            half = servo_model(robot, j, c)["play"]/2
            other = "".join(f'<joint joint="{n}" coef="{-slope[i, k]:.9g}"/>' for k, n in enumerate(train.names) if n in reached(robot, j.name)) if train else f'<joint joint="{j.name}" coef="-1"/>'
            put(f'<fixed name="{j.name} gear" range="{-half-1e-6:.9g} {half+1e-6:.9g}" solreflimit="0.002 1" {HARD_L}><joint joint="{j.name} rotor" coef="1"/>{other}</fixed>')
        for j in robot.joints:
            if j.play:
                half = math.radians(c["link_play_deg"])/2
                put(f'<fixed name="{j.name} play" range="{-half:.9g} {half:.9g}" solreflimit="0.002 1" {HARD_L}><joint joint="{j.name}" coef="1"/><joint joint="{j.follows[0]}" coef="{-j.follows[1]}"/></fixed>')
        put('</tendon>')
    links = [j for j in robot.joints if j.follows and not (j.play and not planner)]
    if links and not planner:
        put('<equality>')
        for j in links:
            put(f'<joint joint1="{j.name}" joint2="{j.follows[0]}" polycoef="0 {j.follows[1]} 0 0 0" solref="0.002 1" {HARD}/>')
        put('</equality>')
    if not planner:
        put('<actuator>')
        for j in robot.driven:
            put(f'<motor name="{j.name}" joint="{j.name} rotor"/>')
        put('</actuator><sensor><gyro name="gyro" site="imu"/><accelerometer name="accel" site="imu"/></sensor>')
    put('</mujoco>')
    return "\n".join(out)


def stray_pairs(robot):
    """Shapes that must never meet. Neighbours along one leg are covered by the CAD clearances instead."""
    if robot.clear_of is not None:
        return robot.clear_of
    names = [n for _, n, *_ in boxes(robot)]
    floor = [("floor", n) for n in names if "shoe" not in n]
    legs = [n for n in names if n.split()[-1] in ("thigh", "shin", "shoe")]
    cross = [(a, b) for a in legs for b in legs if a.startswith("right") and b.startswith("left")]
    if robot.lower == "L2":
        cross = [(a, b) for a, b in cross if not ("thigh" in a and "thigh" in b)]
    arms = [(f"{s} arm", n) for s in ("right", "left") for n in legs+[n for n in names if "hip housing" in n or n == "pelvis"]]
    head = [("head", n) for n in legs]
    return floor+cross+arms+head


class Plant:
    """A compiled robot and its running state. Control reaches it only through command()."""

    def __init__(self, robot, table, case=None, step=STEP, contact=1., text=None):
        self.robot, self.case, self.step_s = robot, settings(case), step
        self.m = mujoco.MjModel.from_xml_string(text or xml(robot, table, case, step, contact))
        self.m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_AUTORESET      # a blown-up run must end, not start over unnoticed
        self.d = mujoco.MjData(self.m)
        self.joints = robot.driven
        self.names = [j.name for j in self.joints]
        self.servos = [servo_model(robot, j, self.case) for j in self.joints]
        pick = lambda k: np.array([s[k] for s in self.servos])
        self.electric, self.slope, self.amps, self.rotor, self.grain = pick("electric"), pick("slope"), pick("amps"), pick("rotor"), pick("step")
        self.cap = np.array([robot.dims.get("torque_limits", {}).get(n, 1.) for n in self.names])       # what a torque limit written into a servo leaves of its duty
        self.rating = pick("volts")                     # the voltage each motor's published figures belong to
        jid = lambda n: self.m.joint(n).id
        self.rq = np.array([self.m.jnt_qposadr[jid(n+" rotor")] for n in self.names])
        self.rv = np.array([self.m.jnt_dofadr[jid(n+" rotor")] for n in self.names])
        self.lq = np.array([self.m.jnt_qposadr[jid(n)] for n in self.names])
        self.all_q = {j.name: self.m.jnt_qposadr[jid(j.name)] for j in robot.joints if not j.fixed}
        self.friction_row = {int(v): k for k, v in enumerate(np.flatnonzero(self.m.dof_frictionloss > 0))}
        self.fr = np.array([self.friction_row[int(v)] for v in self.rv])
        self.kp = robot.upper_spec["controller"]["duty_per_rad"]*self.case["servo_gain_factor"]
        zero = math.radians(self.case["zero_error_deg"])
        self.zero = np.array([zero if n not in robot.channels else 0. for n in self.names])
        self.train = rods.Train(robot)
        if self.train:                                  # a jig sets a joint to within this error, whatever sits between the joint and its servo
            self.zero = self.train.slope(np.radians([rb.rest(robot)[n] for n in self.names]))@self.zero
            self.cord = np.array([self.m.tendon(f"{n} gear").id for n in self.names])
            self.half = pick("play")/2+1e-6
            self.wraps = np.array([(i, self.names.index(n), int(self.m.tendon_adr[t])+1+k) for i, t in enumerate(self.cord) for k, n in enumerate(sorted(reached(robot, self.names[i]), key=self.names.index))]).T
        # A spring holds its joint on one side of the play for good. So a servo whose zero is set with the joint at 0 knows that half, as arm_command.Calibration
        # asks for. It is the play of a new arm: what wear adds later stays unknown.
        springs = robot.dims.get("springs", {})
        self.zero -= [math.copysign(servo_model(robot, j, CASE)["play"]/2, springs[j.name]["zero"]) if j.name in springs else 0. for j in robot.driven]
        self.torso = self.m.body("torso").id
        self.sites = [self.m.site(f"{s}_foot").id for s, _ in rb.SIDES]
        self.foot_bodies = [self.m.body(f"{s}_foot").id for s, _ in rb.SIDES]
        self.lost = np.array([s["lost"]/s["speed"] for s in self.servos])       # A per rad/s: what a turning servo takes by its data sheet beyond the friction in the model
        self.supply = self.case["supply_v"]*(robot.volts/VOLTS)
        self.volts = self.supply
        self.sole = np.zeros(self.m.ngeom, int)-1
        for i, (s, _) in enumerate(rb.SIDES):
            for k in range(8):
                self.sole[self.m.geom(f"{s}_foot sole {k}").id] = i
        self.floor = self.m.geom("floor").id
        self.mass = float(self.m.body_subtreemass[self.torso])

    def place(self, angles, tilt=(0., 0.), joint_error=0.):
        """Both soles on the floor at the given joint angles, at rest. The only time the state is ever written."""
        mujoco.mj_resetData(self.m, self.d)
        full = rb.complete(self.robot, angles)
        sign = 1.
        for j in self.robot.joints:
            if not j.fixed:
                self.d.qpos[self.all_q[j.name]] = math.radians(full[j.name])
        for i, n in enumerate(self.names):
            q = math.radians(full[n])
            if joint_error and n not in self.robot.channels:
                q += math.radians(joint_error)*sign
                sign = -sign
                self.d.qpos[self.lq[i]] = q
            self.d.qpos[self.rq[i]] = q
        if self.train:
            self.d.qpos[self.rq] = self.train.turn(self.d.qpos[self.lq])
            self.pull()
        if joint_error:                                 # linked joints follow the disturbed ones
            now = {n: math.degrees(self.d.qpos[self.all_q[n]]) for n in self.all_q}
            for j in self.robot.joints:
                if j.follows:
                    self.d.qpos[self.all_q[j.name]] = math.radians(j.follows[1]*now[j.follows[0]])
        r = rb.rotation((1, 0, 0), tilt[0])@rb.rotation((0, 1, 0), tilt[1])
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, r.ravel())
        self.d.qpos[3:7] = quat
        self.d.qpos[:3] = 0, 0, 0
        mujoco.mj_forward(self.m, self.d)
        low = min(self.d.geom_xpos[g][2] for g in np.flatnonzero(self.sole >= 0))-.0005
        self.d.qpos[2] = -low
        mujoco.mj_forward(self.m, self.d)

    def pull(self):
        """Lay the rods where the joints are now. Between two steps a rod acts like a gear with the ratio it has at that moment."""
        q = self.d.qpos[self.lq]
        turn, slope = self.train.both(q)
        off = turn-slope@q
        i, k, at = self.wraps
        self.m.wrap_prm[at] = -slope[i, k]
        self.m.tendon_range[self.cord, 0], self.m.tendon_range[self.cord, 1] = off-self.half, off+self.half

    def push(self, force, point):
        """A force in N at a point fixed in the torso, given in the torso frame in m."""
        r = self.d.xmat[self.torso].reshape(3, 3)
        lever = self.d.xpos[self.torso]+r@point-self.d.xipos[self.torso]
        self.d.xfrc_applied[self.torso, :3] = force
        self.d.xfrc_applied[self.torso, 3:] = np.cross(lever, force)

    def encoders(self):
        """What the servos report: their own angle in whole encoder steps, including any zero error."""
        return np.round((self.d.qpos[self.rq]+self.zero)/self.grain)*self.grain

    def advance(self, command):
        """One physics step. command is the servo target in rad. Returns the wanted and the real duty, output torque, the supply current that makes torque, and the rotor speeds."""
        d, m = self.d, self.m
        w = d.qvel[self.rv].copy()
        seen = self.encoders()
        want = self.kp*(command-seen)
        duty = np.clip(want, -self.cap, self.cap)
        force = self.electric*duty*self.volts/self.rating
        d.ctrl[:] = force
        if self.train:
            self.pull()
        mujoco.mj_step(m, d)
        # The motor's current follows its torque, and the bridge draws duty times that from the supply.
        drawn = lambda volts: float(np.maximum(duty*(self.electric*duty*volts/self.rating-self.slope*w)/self.electric*self.amps, 0).sum())+IDLE_A*len(self.names)
        amps, limit = drawn(self.volts), self.case["limit_a"]
        # A real supply also feeds what turning servos lose. The plain supply of the trials has no limit and leaves that out, as it always did.
        extra = float(self.lost@np.abs(w)) if limit > 0 else 0.
        target = max(self.supply-self.case["source_ohm"]*(amps+extra), 2.)
        if drawn(target)+extra > limit > 0:                                 # a regulator at its limit lets the voltage go until the current fits
            low, high = 0., target
            for _ in range(12):
                middle = (low+high)/2
                low, high = (low, middle) if drawn(middle)+extra > limit else (middle, high)
            target = low
        self.volts += (target-self.volts)*min(1., self.step_s/1e-3)
        out = self.output_torque()
        return want, duty, out, amps, w

    def output_torque(self):
        """Torque handed through the gears to the link, in N.m. Read from the play constraint."""
        d = self.d
        free = d.efc_force[d.ne+self.fr]
        return -(d.qfrc_constraint[self.rv]-free)

    def feet(self):
        """Normal force and centre of pressure per foot in the world, and any contact that should not exist."""
        d = self.d
        load, moment = np.zeros(2), np.zeros((2, 2))
        stray = []
        f = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            k = max(self.sole[c.geom1], self.sole[c.geom2])
            if k >= 0 and self.floor in (c.geom1, c.geom2):
                mujoco.mj_contactForce(self.m, d, i, f)
                load[k] += f[0]
                moment[k] += f[0]*c.pos[:2]
            elif c.dist < 0:
                stray.append((self.m.geom(c.geom1).name, self.m.geom(c.geom2).name))
        return load, np.where(load[:, None] > 1e-6, moment/np.maximum(load[:, None], 1e-9), np.nan), stray
