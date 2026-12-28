"""Rods against geometry, against numbers, and against a second model in which crank, rod and lever are bodies of their own."""
import math
from pathlib import Path
import sys
import unittest

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"character")]
import rods                     # noqa: E402

HALF = 52.65
# One rod of each sort: a knee, and one of the two that share an ankle.
KNEE = dict(kind="rod", centre=[6.5, 17.25, -25.], axis=[0, 1, 0], zero=[math.cos(-1.22), 0, math.sin(-1.22)], radius=8.5, ball=[15., 9., -6.3], chain=[["pitch", -1, [0, 0, 0], [1, 0, 0]]])
ANKLE = dict(kind="rod", centre=[-6.5, -17.25, -25.], axis=[0, -1, 0], zero=[-math.cos(.15), 0, math.sin(.15)], radius=8.5, ball=[-15., -13., 11.5],
             chain=[["pitch", 1, [0, 0, -HALF], [1, 0, 0]], ["roll", 1, [0, 0, -8.5], [0, 1, 0]]])


def second_model(row):
    """The same crank, rod and lever as loose bodies in MuJoCo, held together at two balls by constraints. Shares no formula with rods.py."""
    rod = rods.Rod(row)
    s = rod.shape(np.zeros(len(rod.chain)))
    mm = lambda v: " ".join(f"{x*1e-3:.9g}" for x in v)
    mid = (s["tip"]+s["ball"])/2
    inertia = '<inertial pos="0 0 0" mass=".02" diaginertia="2e-6 2e-6 2e-6"/>'
    # Joint axes of the chain, all given at zero.
    chain, at, close = "", np.zeros(3), ""
    for name, sign, step, axis in row["chain"]:
        chain += f'<body name="{name}" pos="{mm(step)}"><joint name="{name}" axis="{" ".join(str(sign*a) for a in axis)}"/>{inertia}'
        close += "</body>"
        at = at+np.array(step, float)
    return rod, mujoco.MjModel.from_xml_string(f'''<mujoco><option gravity="0 0 0" timestep=".0002" iterations="200" tolerance="1e-14" integrator="implicitfast"/><worldbody>
      <body name="crank" pos="{mm(row["centre"])}"><joint name="crank" axis="{" ".join(str(rod.sign*a) for a in row["axis"])}"/>{inertia}<site name="tip" pos="{mm(s["tip"]-np.array(row["centre"]))}"/></body>
      <body name="rod" pos="{mm(mid)}"><freejoint/>{inertia}</body>{chain}<site name="ball" pos="{mm(row["ball"])}"/>{close}</worldbody>
      <equality><connect body1="rod" body2="crank" anchor="{mm(s["tip"]-mid)}" solref=".001 1" solimp=".9999 .9999 .001"/><connect body1="rod" body2="{row["chain"][-1][0]}" anchor="{mm(s["ball"]-mid)}" solref=".001 1" solimp=".9999 .9999 .001"/></equality>
      </mujoco>''')


class Geometry(unittest.TestCase):
    def poses(self, row, n=7):
        pitch = np.radians(np.linspace(-80, 0, n) if row is KNEE else np.linspace(-15, 25, n))
        return pitch[:, None] if row is KNEE else np.stack([a.ravel() for a in np.meshgrid(pitch, np.radians(np.linspace(-9, 9, 5)), indexing="ij")], -1)

    def test_rod_keeps_its_length_and_the_crank_its_circle(self):
        for row in (KNEE, ANKLE):
            rod = rods.Rod(row)
            q = self.poses(row)
            s = rod.shape(q)
            self.assertLess(np.abs(np.linalg.norm(s["ball"]-s["tip"], axis=-1)-rod.length).max(), 1e-9)
            u = s["tip"]-np.array(row["centre"])
            self.assertLess(np.abs(np.linalg.norm(u, axis=-1)-row["radius"]).max(), 1e-9)
            self.assertLess(np.abs(u@np.array(row["axis"], float)).max(), 1e-9)

    def test_slope_is_the_change_of_the_angle(self):
        for row in (KNEE, ANKLE):
            rod, q, e = rods.Rod(row), self.poses(row), 1e-6
            _, slope = rod(q)
            for i in range(q.shape[1]):
                d = np.zeros(q.shape[1])
                d[i] = e
                self.assertLess(np.abs((rod(q+d)[0]-rod(q-d)[0])/(2*e)-slope[:, i]).max(), 1e-5)

    def test_angle_is_zero_at_zero_and_rises_with_the_first_joint(self):
        for row in (KNEE, ANKLE):
            turn, slope = rods.Rod(row)(np.zeros(len(row["chain"])))
            self.assertAlmostEqual(float(turn), 0, 9)
            self.assertGreater(slope[0], 0)

    def test_length_that_is_written_down_gives_the_same_rod(self):
        rod = rods.Rod(KNEE)
        again = rods.Rod(dict(KNEE, length=rod.length, branch=rod.branch))
        q = self.poses(KNEE)
        self.assertLess(np.abs(again(q)[0]-rod(q)[0]).max(), 1e-9)

    def test_pose_out_of_reach_is_refused(self):
        with self.assertRaises(rods.Unreachable):
            rods.Rod(KNEE)(np.radians([-179.]))
        with self.assertRaises(rods.Unreachable):
            rods.Rod(dict(KNEE, length=60.))


class AgainstBodies(unittest.TestCase):
    """The rod as three loose bodies. Whatever rods.py says about angle and torque has to come out there too."""

    def settle(self, row, goal, push):
        """Hold the joints near goal with soft springs, push on the crank with a torque, and wait. Returns joint angles, crank angle, joint torque of the springs."""
        rod, m = second_model(row)
        d = mujoco.MjData(m)
        names = [c[0] for c in row["chain"]]
        jq = [m.joint(n).qposadr[0] for n in names]
        jv = [m.joint(n).dofadr[0] for n in names]
        cq, cv = m.joint("crank").qposadr[0], m.joint("crank").dofadr[0]
        m.dof_damping[:] = 2e-4
        m.dof_damping[jv] = 5e-3
        for k in range(16000):
            aim = np.array(goal)*min(1., k/6000)
            pull = 1.5*(aim-d.qpos[jq])
            d.qfrc_applied[jv] = pull
            d.qfrc_applied[cv] = push*min(1., k/6000)
            mujoco.mj_step(m, d)
        self.assertLess(np.abs(d.qvel).max(), 2e-3)
        return rod, d.qpos[jq].copy(), float(d.qpos[cq]), pull

    def test_crank_angle_and_torque_match(self):
        for row, goal in ((KNEE, [-.4]), (KNEE, [-1.1]), (ANKLE, [.3, .1]), (ANKLE, [-.2, -.12]), (ANKLE, [.25, 0.])):
            rod, q, crank, springs = self.settle(row, goal, .05)
            turn, slope = rod(q)
            self.assertLess(abs(math.degrees(float(turn)-crank)), .1, (goal, math.degrees(turn), math.degrees(crank)))
            self.assertLess(np.abs(springs+slope*.05).max(), 2e-3, (goal, springs, slope*.05))       # N.m, of up to 0.1


class Robot:
    def __init__(self, rows):
        limits = {"right_ankle_pitch": (-15, 25), "right_ankle_roll": (-9, 9), "right_knee": (-85, 0), "waist": (-15, 15)}
        self.driven = [type("J", (), dict(name=n, limits=v))() for n, v in limits.items()]
        self.dims = dict(rods=rows)


def pair():
    chain = [["right_ankle_pitch", *ANKLE["chain"][0][1:]], ["right_ankle_roll", *ANKLE["chain"][1][1:]]]
    other = dict(ANKLE, centre=[6.5, -17.25, -25.], zero=[math.cos(.15), 0, math.sin(.15)], ball=[15., -13., 11.5], chain=chain)
    return {"right_ankle_pitch": dict(ANKLE, chain=chain), "right_ankle_roll": other, "right_knee": dict(KNEE, chain=[["right_knee", *KNEE["chain"][0][1:]]])}


class Together(unittest.TestCase):
    def test_two_servos_share_an_ankle(self):
        t = rods.Train(Robot(pair()))
        k = t.slope(np.radians([5., 0., -24., 0.]))
        self.assertGreater(k[0, 0]*k[1, 0], 0)                  # both turn the same way for pitch
        self.assertLess(k[0, 1]*k[1, 1], 0)                     # and against each other for roll
        self.assertAlmostEqual(k[0, 0], k[1, 0], 9)
        self.assertAlmostEqual(k[0, 1], -k[1, 1], 9)
        self.assertEqual(k[3, 3], 1)                            # the waist sits on its servo

    def test_power_in_is_power_out(self):
        t = rods.Train(Robot(pair()))
        rng = np.random.default_rng(1)
        for _ in range(30):
            q = np.radians(rng.uniform([-15, -9, -80, -10], [25, 9, -2, 10]))
            load, speed = rng.normal(size=4), rng.normal(size=4)
            self.assertAlmostEqual(float(t.torque(q, load)@(t.slope(q)@speed)), float(load@speed), 9)

    def test_joints_come_back_from_the_encoders(self):
        t = rods.Train(Robot(pair()))
        for q in np.radians([[5, 3, -24, 2], [24, -8, -70, 0], [-15, 0, -5, -9]]):
            self.assertLess(np.abs(t.joint(t.turn(q), q+.05)-q).max(), 1e-9)

    def test_span_holds_every_pose(self):
        r = Robot(pair())
        r.driven[0].limits, r.driven[1].limits = (-15, 25), (-9, 9)
        t = rods.Train(r)
        low, high = t.span(r)
        rng = np.random.default_rng(2)
        q = np.radians(rng.uniform([-15, -9, -85, -15], [25, 9, 0, 15], (500, 4)))
        turn = t.turn(q)
        self.assertTrue((turn >= low-1e-3).all() and (turn <= high+1e-3).all())

    def test_robot_without_rods_has_no_train(self):
        self.assertFalse(rods.Train(Robot({})))


class OfALeg(unittest.TestCase):
    """The rods that are drawn, from design/legs/legs.json."""

    @classmethod
    def setUpClass(cls):
        import legplan
        cls.plan = legplan
        cls.rows = {**legplan.Plan().rods("right"), **legplan.Plan().rods("left")}
        lim = legplan.D["limits"]
        cls.limits = {n: np.radians([-lim["knee"][1], -lim["knee"][0]] if n.endswith("knee") else lim[n.split("_", 1)[1]]) for n in cls.rows}

    def test_look_up_gives_what_solving_gives(self):
        solved = [rods.Rod(r) for r in self.rows.values()]
        table = rods.Table(solved, self.limits.values())
        q = np.random.default_rng(3).uniform(*np.array(list(self.limits.values())).T, (400, len(solved)))
        turn, slope = table(q)
        for i, r in enumerate(solved):
            exact = r(q[:, [i]])
            self.assertLess(np.abs(turn[:, i]-exact[0]).max(), 1e-9)
            self.assertLess(np.abs(slope[:, i]-exact[1][:, 0]).max(), 1e-6)

    def test_look_up_never_makes_up_a_pose(self):
        solved = [rods.Rod(r) for r in self.rows.values()]
        table, q = rods.Table(solved, self.limits.values()), np.zeros(len(solved))
        far = math.radians(9.5)                                # beyond the table, and still within reach of the knee's rod
        k = list(self.rows).index("right_knee")
        q[k] = self.limits["right_knee"][1]+far
        self.assertAlmostEqual(float(table(q)[0][k]), float(solved[k](q[[k]])[0]), 12)
        q[k] = math.radians(40)
        with self.assertRaises(rods.Unreachable):
            table(q)

    def test_drawn_crank_and_rod_meet_the_ball_of_the_lever(self):
        for n, row in self.rows.items():
            rod = rods.Rod(row)
            for q in np.linspace(*self.limits[n], 9):
                (R, o), (Q, p) = rods.hung(row, rod, [q])
                ball = rod.lever([q])[0]
                m = row["side"]
                self.assertLess(np.abs(o+R@(m*np.array([row["radius"], 0, 0]))-p).max(), 1e-9, n)
                self.assertLess(np.abs(p+Q@np.array([0, 0, rod.length])-ball).max(), 1e-9, n)
                for r in (R, Q):
                    self.assertLess(np.abs(r@r.T-np.eye(3)).max(), 1e-9)

    def test_left_and_right_are_mirror_images(self):
        for n in self.plan.JOINTS:
            right, left = (rods.Rod(self.rows[f"{s}_{n}"]) for s in ("right", "left"))
            for q in np.linspace(*self.limits[f"right_{n}"], 7):
                a, b = right([q]), left([-q if n == "hip_roll" else q])
                flip = -1 if n == "hip_roll" else 1
                self.assertAlmostEqual(float(a[0]), flip*float(b[0]), 9)
                self.assertAlmostEqual(float(a[1][0]), float(b[1][0]), 9)

    def test_sizing_has_the_right_leverage(self):
        """engine/sizing works without packages, so it reads this number instead of solving the rod."""
        for n in self.plan.JOINTS:
            q = np.linspace(*self.limits[f"right_{n}"], 401)[:, None]
            least = float(np.abs(rods.Rod(self.rows[f"right_{n}"])(q)[1]).min())
            self.assertAlmostEqual(self.plan.D["leverage"][n], least, delta=.011)

    def test_no_rod_comes_near_a_dead_centre_or_its_limit_of_force(self):
        import json
        gate = json.loads((self.plan.FILE.parent/"requirements.json").read_text(encoding="utf-8"))["gates"]["rod"]
        stall = 441.3
        for n in self.plan.JOINTS:
            row = self.rows[f"right_{n}"]
            s = rods.Rod(row).shape(np.linspace(*self.limits[f"right_{n}"], 401)[:, None])
            self.assertGreaterEqual(min(float(s[k].min()) for k in ("crank_sine", "lever_sine")), gate["sine"], n)
            self.assertLessEqual(float((stall*self.plan.D["torque_share"][n]/row["radius"]/s["crank_sine"]).max()), gate["force_n"]+.5, n)


class InTheSimulator(unittest.TestCase):
    """The plant puts a rod in as a gear whose ratio changes with the pose. engine/character/test_legs.py compares that with a model whose rods are bodies."""

    @classmethod
    def setUpClass(cls):
        import bench
        cls.robot, cls.table = bench.ready(dict(lower="L10"))

    def with_ratio(self, k):
        import copy
        r = copy.copy(self.robot)
        r.dims = dict(r.dims, rods={f"{s}_{j}": dict(kind="ratio", joints={f"{s}_{j}": k}) for s in ("right", "left") for j in ("knee", "ankle_pitch")} if k else None)
        return r

    def bent(self, k):
        import trials
        r = self.with_ratio(k)
        return trials.run(r, self.table, trials.motion(r, self.table, "bend"))

    def test_ratio_only_changes_what_the_servo_feels(self):
        plain, same, more = (self.bent(k) for k in (None, 1., 1.6))
        legs = [plain["names"].index(f"{s}_{j}") for s in ("right", "left") for j in ("knee", "ankle_pitch")]
        at = plain["joints"]["right_knee"]
        self.assertLess(np.abs(plain["qpos"][:, at]-same["qpos"][:, at]).max(), 1e-6)          # a ratio of 1 is no ratio
        self.assertLess(np.abs(plain["torque"]-same["torque"]).max(), 1e-6)
        self.assertLess(np.degrees(np.abs(plain["qpos"][:, at]-more["qpos"][:, at]).max()), 2)  # the knee does the same as before
        last = plain["time"] > plain["time"][-1]-.5
        a, b = (np.abs(v["torque"][last][:, legs].mean(0)) for v in (plain, more))
        self.assertAlmostEqual(float(a[0]/b[0]), 1.6, delta=.16)                                # and its servo carries that much less


if __name__ == "__main__":
    unittest.main()
