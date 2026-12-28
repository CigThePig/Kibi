"""What the robot's own controller does: plan a motion from nominal masses, then correct it from the IMU.

Everything here could run on an ESP32. It never reads the simulator's true state. Angles in deg outside, rad inside.
"""
import math

import numpy as np

import mass as mass_mod
import robot as rb
import rods
from upper import dm, drive, mv

RATE = 100                      # commands per second
MS = 1e-3
CONTROL = dict(
    lash_lead=1.0,              # share of the published 0.5 deg play that is taken up in the direction of the load
    leg_gravity_lead=1.0, preview_s=.02, balance=True,
    ankle_p=.3, ankle_d=.03, ankle_i=1.5, hip_p=0., roll_p=.2, roll_d=.03, roll_i=0., sway_d=.08, waist_p=.6, waist_d=.04, waist_i=1.5,
    recentre=.6,                # L2 only: share of a sideways offset of the pelvis that the torso leans back against
    recentre_tau_s=.8, limit_deg=12., tau_s=.6, slew_deg=3.)
CHANNELS = ("sway", "depth", "pitch")


class Motion:
    """A requested motion on a 1 ms grid: five upper joints in deg and three body channels."""

    def __init__(self, name, time, upper=None, sway=None, depth=None, pitch=None, move=None, marks=None, rest=None, feet=None):
        n = len(time)
        flat = lambda v: np.zeros(n) if v is None else np.asarray(v, float)
        self.name, self.time = name, time
        self.upper = np.tile(list((rest or mv.REST).values()), (n, 1)).astype(float) if upper is None else np.asarray(upper, float)
        self.sway, self.depth, self.pitch = flat(sway), flat(depth), flat(pitch)
        self.move, self.marks = move, marks or {}
        self.feet = feet and {s: tuple(np.asarray(v, float) for v in feet[s]) for s, _ in rb.SIDES}       # {side: (mm ahead of rest, mm up)}, for feet that leave their place
        for v in (self.upper, self.sway, self.depth, self.pitch, *(v for f in (self.feet or {}).values() for v in f)):
            if len(v) != n or not np.isfinite(v).all():
                raise ValueError(f"{name}: a channel is short or not finite")

    @property
    def end(self):
        return float(self.time[-1])


def static_state(robot, table, sway, depth, upper=None, pitch=0., feet=None):
    """Nominal pose resting on level feet: centre of mass over the floor, foot centres and link frames, in mm, all seen from the right sole."""
    a = rb.rest_upper(robot)
    if upper is not None:
        a.update(zip(robot.channels, upper))
    a = rb.complete(robot, {**a, **{k: float(v) for k, v in rb.leg_pose(robot, sway, depth, pitch, feet).items()}})
    f = rb.frames(robot, a)
    r, p = f["right_foot"]
    level = {k: (r.T@m, r.T@(q-p)) for k, (m, q) in f.items()}         # seen from the right sole
    masses = np.array([table["links"][k]["mass_g"] for k in robot.links])
    centres = np.array([level[k][0]@np.array(table["links"][k]["centre_mm"])+level[k][1] for k in robot.links])
    com = masses@centres/masses.sum()
    mid = lambda s, sg: level[f"{s}_foot"][1]+level[f"{s}_foot"][0]@np.array([sg*sum(robot.dims["foot"]["x"])/2, sum(robot.dims["foot"]["y"])/2, robot.dims["sole_z"]])
    return dict(angles=a, frames=level, centres=centres, masses=masses, com=com, feet=(mid("right", 1), mid("left", -1)))


def static_share(state):
    """Load on the right foot as a share of both, with each foot pushing at its centre."""
    (xr, xl), x = (f[0] for f in state["feet"]), state["com"][0]
    return float((x-xl)/(xr-xl))


def sway_limit(robot):
    """The largest sway request the joints allow, with 0.5 deg kept free at the stop."""
    if robot.legs == "stand":
        return 0.
    d = robot.dims["d"]
    if robot.legs == "linked":
        return d["limits"]["waist"][1]-.5
    rest = d["hip_roll_z"]-d["ankle_roll_z"]
    straight = 2*robot.dims["half"] if robot.legs == "six" else (d["hip_roll_z"]-d["hip_pitch_z"])+(d["ankle_pitch_z"]-d["ankle_roll_z"])+2*robot.dims["half"]
    return min(rest*math.tan(math.radians(d["limits"]["hip_roll"][1]-.5)), math.sqrt(straight**2-rest**2)-.1)


def sway_for_share(robot, table, share, depth=0.):
    """The sway request that puts this share of the weight on the right foot. Bisection on the static model.

    A body that cannot get there sways as far as its joints allow, and the load gates judge what that achieves.
    """
    lo, hi = 0., sway_limit(robot)
    f = lambda s: static_share(static_state(robot, table, s, depth))-share
    if f(0.) >= 0:
        return 0.
    if f(hi) < 0:
        return hi
    for _ in range(40):
        mid = (lo+hi)/2
        lo, hi = (mid, hi) if f(mid) < 0 else (lo, mid)
    return hi


def holding(robot, table, sway, depth, upper=None, feet=None, pitch=0., share=None):
    """Torque in N.m each lower servo must hand to its link to hold a pose, by moments about its axis. A foot that is up in the air carries nothing.

    share asks what happens when the right foot carries that part of the weight, whatever the pose alone would give.
    """
    g = drive.G*1e-6                # g.mm to N.m
    if robot.legs == "stand":
        return {}
    st = static_state(robot, table, sway, depth, upper, pitch, feet)
    if robot.legs == "linked":
        # Virtual work: turning a servo raises or lowers the centre of mass while both feet stay flat.
        w = st["masses"].sum()
        def height(dw=0., ds=0.):
            a = dict(st["angles"])
            a["waist"] += dw
            a["squat"] += ds
            f = rb.frames(robot, rb.complete(robot, a))
            r, p = f["right_foot"]
            c = np.array([f[k][0]@np.array(table["links"][k]["centre_mm"])+f[k][1] for k in robot.links])
            return (r.T@(st["masses"]@c/w-p))[2]
        e = .05
        slope = lambda **k: (height(**k)-height(**{q: -v for q, v in k.items()}))/math.radians(2*e)
        return {"waist": g*w*slope(dw=e), "squat": g*w*slope(ds=e)}
    out = {}
    given, share = share, np.clip(static_share(st) if share is None else share, 0, 1)
    alone = given in (0., 1.) or bool(feet) and abs(feet["right"][1]-feet["left"][1]) > 1.          # less than that is taken up by play and by legs that give
    if alone and given is None:
        share = float(feet["right"][1] < feet["left"][1])
    index = {k: i for i, k in enumerate(robot.links)}
    order = [j for j in robot.joints]
    for side, load, foot in (("right", share, st["feet"][0]), ("left", 1-share, st["feet"][1])):
        chain = [j for j in order if j.child.startswith(f"{side}_") and j.name not in robot.channels]
        push = np.array([st["com"][0] if alone else foot[0], st["com"][1], foot[2]])         # on one foot the floor pushes right under the weight
        for k, j in enumerate(chain):
            at = st["frames"][j.child][1]
            axis = st["frames"][j.parent][0]@np.array(j.axis, float)
            moment = np.cross(push-at, [0, 0, load*st["masses"].sum()])
            for q in chain[k:]:
                i = index[q.child]
                moment = moment+np.cross(st["centres"][i]-at, [0, 0, -st["masses"][i]])
            # A linked joint has no motor. By virtual work its torque reaches the motor that drives it, times the ratio.
            motor, ratio = j.follows or (j.name, 1.)
            out[motor] = out.get(motor, 0.)-ratio*float(axis@moment)*g
            spring = robot.dims.get("springs", {}).get(j.name)
            if spring:                                          # it pushes toward 0 with this much, so the motor has that much less to do
                out[motor] += ratio*(spring["zero"]+spring["rate"]*st["angles"][j.name])*1e-3
    return out


def carrying(robot, table, angles):
    """Torque in N.m each joint above the waist must hand to its link to carry the arms or head, with the torso upright."""
    f = rb.frames(robot, rb.complete(robot, angles))
    at = {k: f[k][0]@np.array(table["links"][k]["centre_mm"])+f[k][1] for k in robot.links}
    out = {}
    for n in robot.channels:
        j = robot.joint(n)
        axis = f[j.parent][0]@np.array(j.axis, float)
        moment = sum(np.cross(at[k]-f[j.child][1], [0, 0, -table["links"][k]["mass_g"]]) for k in robot.below(n))
        out[n] = -float(axis@moment)*drive.G*1e-6
    return out


class Plan:
    """Servo targets for a whole motion, ready before it starts."""

    def __init__(self, robot, table, motion, control=None):
        self.robot, self.motion = robot, motion
        self.c = c = {**CONTROL, **robot.design.get("control", {}), **(control or {})}
        spec = robot.upper_spec
        ctl = spec["controller"]
        every = 1000//RATE
        n = len(motion.time)
        ticks = np.arange(0, n, every)
        self.names = [j.name for j in robot.driven]
        look = np.minimum(ticks+round(c["preview_s"]*1e3), n-1)
        after = np.minimum(look+every, n-1)
        pose = rb.leg_pose(robot, motion.sway, motion.depth, motion.pitch, motion.feet) if robot.legs in ("ten", "twelve") else rb.leg_pose(robot, motion.sway, motion.depth)
        up = list(robot.channels)
        path = np.stack([motion.upper[:, up.index(k)] if k in up else np.broadcast_to(pose[k], n) for k in self.names], 1)
        self.path = path                                    # requested angle of every servo, deg
        q = np.radians(path)
        rate = np.gradient(q, MS, axis=0)
        kp = ctl["duty_per_rad"]
        servos = [rb.actuator(spec, j.servo) for j in robot.driven]
        electric = np.array([(a["stall"]+a["coulomb"])*1e-3 for a in servos])
        slope = np.array([a["stall"]*1e-3/(a["no_load_rpm"]*math.pi/30) for a in servos])
        rotor = np.array([a["rotor_inertia"] for a in servos])
        # Weight to carry. The arms use PR 2's formula and the legs the static model, sampled every 40 ms.
        coarse = np.unique(np.r_[np.arange(0, n, 40), n-1])
        legs = [k for k in self.names if k not in up]
        found, seen = [], {}
        for i in coarse:
            stand = motion.feet and {s: tuple(round(float(v[i]), 3) for v in f) for s, f in motion.feet.items()}
            key = (round(float(motion.sway[i]), 3), round(float(motion.depth[i]), 3), tuple(np.round(motion.upper[i], 1)), round(float(motion.pitch[i]), 2), *((stand or {}).values()))
            if key not in seen:
                h = holding(robot, table, motion.sway[i], motion.depth[i], motion.upper[i], stand, motion.pitch[i])
                seen[key] = [h[k] for k in legs]
            found.append(seen[key])
        found = np.array(found)
        hold = np.zeros_like(q)
        for m, k in enumerate(legs):
            hold[:, self.names.index(k)] = np.interp(motion.time, motion.time[coarse], found[:, m])
        links = table["links"]
        moment = lambda k: np.array(links[k]["centre_mm"])*1e-3*links[k]["mass_g"]*1e-3
        if up != list(dm.CHANNELS):                         # any arm that is not B2's straight one
            seen, found = {}, []
            for i in coarse:
                key = tuple(np.round(motion.upper[i], 1))
                if key not in seen:
                    h = carrying(robot, table, dict(rb.rest(robot), **dict(zip(up, motion.upper[i]))))
                    seen[key] = [h[k] for k in up]
                found.append(seen[key])
            for m, k in enumerate(up):
                hold[:, self.names.index(k)] = np.interp(motion.time, motion.time[coarse], np.array(found)[:, m])
        for side, s in rb.SIDES if up == list(dm.CHANNELS) else ():
            f, d = (self.names.index(f"{side}_{k}") for k in ("front", "side"))
            flip = np.array([s, 1, 1])                      # PR 2 plans a left shoulder as a mirrored right one
            hc, ha = moment(f"{side}_carrier")*flip, moment(f"{side}_arm")*flip
            hold[:, [f, d]] = -drive.gravity(q[:, f], q[:, d], np.tile(hc, (n, 1)), np.tile(ha, (n, 1)))
        self.train = train = rods.Train(robot)
        if train:                                           # from here on in servo angles and servo torques
            hold = train.torque(q, hold)
            self.bent = q                                   # joint angles asked for, for the corrections
            q = train.turn(q)
            rate = np.gradient(q, MS, axis=0)
        self.hold = hold
        upper = np.array([k in up for k in self.names])
        gravity = np.where(upper, ctl["gravity_lead"], c["leg_gravity_lead"])
        lead = ctl["speed_lead"]*slope*rate[look]+gravity*hold[look]+ctl["inertia_lead"]*rotor*(rate[after]-rate[look])/(every*MS)
        self.command = q[look]+lead/(kp*electric)
        behind = robot.dims.get("rods") or {}               # play of a new rod, as drawn. It is felt at the servo, on top of that of its gears
        lash = np.radians([a["lash_deg"]+behind.get(k, {}).get("play_deg", 0.) for k, a in zip(self.names, servos)])
        self.command += np.where(upper, 0., c["lash_lead"]*lash/2*np.tanh(hold[look]/5e-3))
        if robot.legs == "linked":
            self.lean = np.radians(motion.sway)             # torso direction asked for, about +Y
        else:
            self.lean = np.zeros(n)
        self.nod = -np.radians(motion.pitch)                # about +X
        self.target_roll, self.target_pitch = self.lean[ticks], self.nod[ticks]
        if robot.legs == "linked":
            # Leaning the torso by this much per unit of pelvis lean keeps the whole centre of mass over the feet.
            st = static_state(robot, table, 0., 0.)
            legs = robot.below("waist")
            above = np.array([k not in legs for k in robot.links])
            pivot = robot.dims["d"]["waist_z"]
            height = st["masses"][above]@(st["centres"][above][:, 2]-robot.dims["sole_z"]-pivot)
            self.counter = float(st["masses"].sum()*pivot/height)
        self.low = np.radians([j.limits[0] for j in robot.driven])
        self.high = np.radians([j.limits[1] for j in robot.driven])
        if train:
            self.stops = self.low, self.high
            self.low, self.high = train.span(robot)


class Balance:
    """Tilt from a six-axis IMU by a complementary filter, fed back to the ankles or the waist."""

    def __init__(self, plan, imu, seed=0):
        self.p, self.c, self.imu = plan, plan.c, imu
        self.rng = np.random.default_rng(seed)
        self.tilt = None
        self.sum = np.zeros(2)
        self.last = np.zeros(2)
        self.slope = 0.
        names = plan.names
        self.at = {k: names.index(k) for k in names}

    def read(self, gyro, accel):
        """One noisy sample, as the chip would report it."""
        i = self.imu
        g = gyro+self.rng.normal(0, math.radians(i["gyro_noise_dps"]), 3)+math.radians(i["gyro_bias_dps"])
        a = accel+self.rng.normal(0, i["accel_noise_g"]*drive.G, 3)
        return g, a

    def update(self, k, gyro, accel, seen):
        """Correction in rad for every servo, at tick k. seen holds the encoder readings the servos send back."""
        out = np.zeros(len(self.p.names))
        g, a = self.read(gyro, accel)
        dt = 1/RATE
        # Rotation about +X is pitch and about +Y is roll. Gravity shows up as an upward push.
        level = np.array([math.atan2(a[1], a[2]), math.atan2(-a[0], a[2])])+np.radians(self.imu["mount_error_deg"])
        if self.tilt is None:
            self.tilt = level.copy()
        blend = dt/(self.c["tau_s"]+dt)
        self.tilt = (1-blend)*(self.tilt+g[:2]*dt)+blend*level
        if not self.c["balance"] or self.p.robot.legs == "stand":
            return out
        k = min(k, len(self.p.target_roll)-1)
        error = self.tilt-np.array([self.p.target_pitch[k], self.p.target_roll[k]])
        c, lim = self.c, math.radians(self.c["limit_deg"])
        family = self.p.robot.legs
        if family == "linked" and c["recentre"]:
            # The pelvis hangs on the waist servo, so torso lean plus waist angle tells how far the legs lean.
            self.slope += (self.tilt[1]+seen[self.at["waist"]]-self.slope)*dt/(c["recentre_tau_s"]+dt)
            error[1] += c["recentre"]*self.p.counter*self.slope
        roll = "waist" if family == "linked" else "roll"
        gains = np.array([[c["ankle_p"], c["ankle_d"], c["ankle_i"]], [c[f"{roll}_p"], c[f"{roll}_d"], c[f"{roll}_i"]]])
        self.sum = np.clip(self.sum+error*dt*gains[:, 2], -lim, lim)
        want = np.clip(gains[:, 0]*error+gains[:, 1]*g[:2]+self.sum, -lim, lim)
        most = math.radians(self.c["slew_deg"])
        want = self.last+np.clip(want-self.last, -most, most)
        self.last = want
        if family in rb.HIP_ROLL:
            for side, _ in rb.SIDES:
                if family != "six":                                  # linked knees leave nothing to correct a forward lean with
                    out[self.at[f"{side}_ankle_pitch"]] += want[0]
                    out[self.at[f"{side}_hip_pitch"]] += c["hip_p"]*error[0]
                out[self.at[f"{side}_hip_roll"]] += want[1]          # levels the torso
                out[self.at[f"{side}_ankle_roll"]] += c["sway_d"]*g[1]  # damps sideways swing
        else:
            out[self.at["waist"]] += want[1]
        if self.p.train:
            q = self.p.bent[min(k*(1000//RATE), len(self.p.bent)-1)]
            return self.p.train.turn(np.clip(q+out, *self.p.stops))-self.p.train.turn(q)       # a correction ends at the stop of a joint, as it does without rods
        return out
