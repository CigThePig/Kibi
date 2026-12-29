"""What a program may ask of Kibi's legs, whatever legs are on it. The partner of arm_command.py and hand_command.py, by the same rules.

    legs = Legs(robot)
    legs.stance(depth=14)                               # joint angles in deg that lower the body by 14 mm with both soles flat
    legs.stance(sway=20, feet={"right": (0, 0), "left": (15, 8)})      # weight to the right, left foot 15 mm ahead and 8 mm up
    legs.servos(angles)                                 # what the servos are told for that: deg of each servo, and its bus position
    legs.joints(servos, near=angles)                    # and back, for what the encoders say
    legs.admit(motion, table)                           # a whole planned motion, 1000 poses a second: every angle, speed and torque

A pose is asked for by where the body and the feet should be, because that is the same for every kind of leg. A servo may drive its joint directly or through a rod.
Nothing is bent into shape here. What a leg cannot do raises Refused and says which joint is at fault and by how much: beyond a stop, too near the dead centre of a
rod, parts that would meet, faster than the servo turns or more than it may push. A controller may clip its small corrections at a stop, but never a request.

It needs numpy and rods.py, and nothing of the simulator.
"""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path

import numpy as np

import robot as rb
import rods

DESIGN = Path(__file__).resolve().parents[2]/"design"/"legs"
ASKS = json.loads((DESIGN/"moves.json").read_text(encoding="utf-8"))
JOINTS = ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
SIDES = ("right", "left")
TICKS, COUNTS = 4096/360, 4096          # of an STS3032: per deg, and in a whole turn
SPARE = ASKS["command"]


class Refused(ValueError):
    """A pose or a motion that these legs cannot do."""


@dataclass
class Calibration:
    """How real legs differ from the drawing. zero: bus position of each servo while its joint is at 0 deg, 2048 by design. turned: servos that count the other way round."""
    zero: dict = field(default_factory=dict)
    turned: tuple = ()


class Legs:
    def __init__(self, robot, calibration=None):
        if robot.legs != "ten":
            raise Refused(f"This is for legs with ten servos, and these are: {robot.legs}")
        self.robot, self.calibration = robot, calibration or Calibration()
        self.names = [f"{s}_{j}" for s in SIDES for j in JOINTS]
        unknown = {*self.calibration.zero, *self.calibration.turned}-set(self.names)
        if unknown:
            raise ValueError(f"There is no {', '.join(sorted(unknown))} in these legs")
        self.train = rods.Train(robot)
        self.limits = {n: robot.joint(n).limits for n in self.names}
        self.at = {j.name: i for i, j in enumerate(robot.driven)}
        self.meets = ASKS["meets"] if robot.dims.get("rods") else []

    # --- poses ------------------------------------------------------------------
    def stance(self, sway=0., depth=0., pitch=0., feet=None):
        """{joint: deg} with level soles. sway: mm the body goes to the right. depth: mm it goes down. pitch: deg it leans forward from the hips.
        feet: {side: (mm ahead, mm up)} of where that foot stands at rest. Arrays are allowed."""
        try:
            pose = rb.leg_pose(self.robot, sway, depth, pitch, feet or {s: (0., 0.) for s in SIDES})
        except ValueError as why:
            raise Refused(str(why)) from None
        self.check(pose)
        return pose

    def check(self, pose):
        """Whether every joint may stand there. pose may hold arrays."""
        pose = {n: np.asarray(pose[n], float) for n in self.names if n in pose}
        for n, v in pose.items():
            low, high = self.limits[n]
            if not np.isfinite(v).all():
                raise Refused(f"{n} is asked for an angle that is no number")
            if v.min() < low-1e-9 or v.max() > high+1e-9:
                raise Refused(f"{n} turns from {low:g} to {high:g} deg and would have to go to {v.min() if v.min() < low-1e-9 else v.max():.1f}")
        for n, rod in self.train.rods.items():
            if all(j in pose for j in rod.joints):
                try:
                    f = rod.shape(np.radians(np.stack(np.broadcast_arrays(*(pose[j] for j in rod.joints)), -1)))
                except rods.Unreachable as why:
                    raise Refused(f"{n}: {why}") from None
                sine = min(float(np.min(f["crank_sine"])), float(np.min(f["lever_sine"])))
                if sine < SPARE["least_sine"]:
                    raise Refused(f"The rod of {n} would stand at {math.degrees(math.asin(sine)):.0f} deg to its crank or lever, too near the dead centre")
        for m in self.meets:                                    # parts that meet although every joint is within its own limits
            for side, s in rb.SIDES:
                rows = [(pose.get(f"{side}_{j}"), k*(s if j.endswith("roll") else 1)) for j, k in m["sum"].items()]
                if all(v is not None for v, _ in rows) and np.any(sum(k*v for v, k in rows) > m["over"]):
                    raise Refused(f"{side} leg: {m['says']}")
        if "right_hip_roll" in pose and "left_hip_roll" in pose and np.any(pose["right_hip_roll"]-pose["left_hip_roll"] > SPARE["legs_apart_deg"]):
            raise Refused("The two shins would touch. Swing one leg in only as far as the other goes out")

    # --- servos -----------------------------------------------------------------
    def _all(self, pose):
        q = np.zeros((*np.broadcast_shapes(*(np.shape(pose[n]) for n in self.names)), len(self.at)))
        for n in self.names:
            q[..., self.at[n]] = np.radians(pose[n])
        return q

    def servos(self, pose):
        """{joint: deg of its servo}, counted from where it is with the joint at 0. With a servo on every joint that is the angle of the joint."""
        self.check(pose)
        turn = np.degrees(self.train.turn(self._all(pose)))
        return {n: turn[..., self.at[n]] for n in self.names}

    def joints(self, servos, near):
        """{joint: deg} from what the servos report. near is a pose close by, such as the last one: a rod alone does not tell which of two poses it is in."""
        turn = self.train.turn(self._all(near))
        for n in self.names:
            turn[..., self.at[n]] = np.radians(servos[n])
        q = np.degrees(self.train.joint(turn, self._all(near)))
        return {n: float(q[self.at[n]]) for n in self.names}

    def way(self, n):
        """Which way the servo turns when its angle here grows, seen from its horn: 1 is against the clock."""
        if not self.robot.dims.get("rods"):
            raise Refused("Which way the servos of the older legs turn was never written down")
        rod = self.train.rods.get(n)
        drawn = rod.sign if rod else 1                          # the one in the shoe looks backward and turns with the shoe, while its horn stays with the ankle. Seen from there the horn goes the other way than the shoe
        return drawn*(-1 if n in self.calibration.turned else 1)

    def tell(self, pose):
        """{joint: bus position of its servo}."""
        out = {}
        for n, v in self.servos(pose).items():
            count = round(self.calibration.zero.get(n, COUNTS/2)+self.way(n)*float(v)*TICKS)
            if not 0 <= count < COUNTS:
                raise Refused(f"The servo of {n} would have to go to {count}, and its bus knows 0 to {COUNTS-1}. Put its crank on another tooth")
            out[n] = count
        return out

    def heard(self, counts, near):
        """{joint: deg} from the bus positions the servos report."""
        return self.joints({n: self.way(n)*(counts[n]-self.calibration.zero.get(n, COUNTS/2))/TICKS for n in self.names}, near)

    def fastest(self, n):
        """deg/s that a servo reaches without load. A torque limit caps the duty of its motor, and so its speed as well: at 48% it turns at 46% of what the maker states."""
        a = rb.actuator(self.robot.upper_spec, self.robot.joint(n).servo)
        cap = self.robot.dims.get("torque_limits", {}).get(n, 1.)
        return a["no_load_rpm"]*6*((a["stall"]+a["coulomb"])*cap-a["coulomb"])/a["stall"]

    # --- motions ----------------------------------------------------------------
    def admit(self, motion, table=None):
        """Looks at a whole planned host.Motion before anything moves. Returns the busiest servo by speed and by torque, or raises Refused.

        With the weights of the robot (table) it also works out what each servo has to hold. The limits are shares of what the maker states, less what the torque limit in the servo takes off, in design/legs/moves.json under "command".
        """
        pose = self.stance(motion.sway, motion.depth, motion.pitch, motion.feet)
        turn = self.servos(pose)
        dt = float(motion.time[1]-motion.time[0])
        out = dict(speed_share=(0., None), torque_share=(0., None))
        spec = self.robot.upper_spec
        for n in self.names:
            share = float(np.abs(np.gradient(turn[n], dt)).max())/self.fastest(n)
            out["speed_share"] = max(out["speed_share"], (share, n), key=lambda v: v[0])
        if out["speed_share"][0] > SPARE["speed_share"]:
            share, n = out["speed_share"]
            raise Refused(f"The servo of {n} would have to turn at {share:.0%} of the top speed its torque limit leaves, and {SPARE['speed_share']:.0%} is allowed. Take more time")
        if table is not None:
            import host
            limits = self.robot.dims["torque_limits"]
            for i in range(0, len(motion.time), 40):
                feet = motion.feet and {s: (float(a[i]), float(b[i])) for s, (a, b) in motion.feet.items()}
                held = host.holding(self.robot, table, motion.sway[i], motion.depth[i], motion.upper[i], feet, motion.pitch[i])
                q, load = np.zeros(len(self.at)), np.zeros(len(self.at))
                for n in self.names:
                    q[self.at[n]], load[self.at[n]] = math.radians(float(np.broadcast_to(pose[n], len(motion.time))[i])), held[n]
                load = self.train.motor(q, load)
                for n in self.names:
                    servo = rb.actuator(spec, self.robot.joint(n).servo)
                    share = abs(float(load[self.at[n]]))*1e3/(servo["stall"]*limits.get(n, 1.))
                    out["torque_share"] = max(out["torque_share"], (share, n, round(float(motion.time[i]), 2)), key=lambda v: v[0])
            if out["torque_share"][0] > SPARE["torque_share"]:
                share, n, t = out["torque_share"]
                raise Refused(f"At {t:.2f} s the servo of {n} would have to hold {share:.0%} of the most it may push, and {SPARE['torque_share']:.0%} is allowed")
        return out
