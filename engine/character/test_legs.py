"""Kibi's rod legs: do the drawing, the command layer, the simulator, the sums and every file mean the same leg, and are planted faults noticed?"""
import contextlib
import copy
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import mujoco
import numpy as np

sys.path.append(str(Path(__file__).resolve().parents[1]))
import body                     # noqa: F401, E402  puts the other folders on the path
import agree
import arm_access
import bench
import benchmark
import cad
import files
import fitting
import host
import leg_access
import leg_command
import leg_eight
import leg_loads
import leg_moves
import leg_report
import leg_study
import leg_tune
import mass
import plant as pl
import replay
import robot as rb
import rods
import size
import trials
from leg_command import Calibration, Legs, Refused

NEW, OLD = "poised", "articulate"
ready = lambda name=NEW: bench.ready(dict(config=[name]))


class Geometry(unittest.TestCase):
    """The rods as sums, as drawn parts, and as a ring of loose bodies in the exported simulator file."""

    @classmethod
    def setUpClass(cls):
        cls.r, cls.t = ready()
        cls.rng = np.random.default_rng(7)

    def poses(self, n):
        for _ in range(n):
            yield {j.name: float(self.rng.uniform(*j.limits)) for j in self.r.driven}

    def test_drawn_bearings_and_balls_meet_the_ends_of_every_rod_in_any_pose(self):
        parts = {p.name: p for p in body.solids(self.r)}
        pairs = {"right_knee": ("right knee rod bearings", "right knee lever pin"), "right_ankle_pitch": ("right ankle pitch rod bearings", "right ankle pitch lever pin")}
        for q in self.poses(6):
            f = rb.frames(self.r, rb.complete(self.r, {**rb.rest(self.r), **q}))
            for joint, (inner, pin) in pairs.items():
                R, p = f[f"{joint}_rod"]
                rod = rods.Rod(self.r.dims["rods"][joint])
                far = R@[0, 0, rod.length]+p                    # where the far bearing of the rod is
                lever = f[parts[pin].link]
                row = self.r.dims["rods"][joint]
                host_R, host_p = f[row["host"]]
                other = lever[0].T@(far-lever[1])
                v = np.asarray(parts[pin].mesh[0])
                near = v[np.abs(v[:, 0]-other[0]) < 1.3]        # the pin runs through the bearing along x
                self.assertLess(np.linalg.norm(near[:, 1:].min(0)/2+near[:, 1:].max(0)/2-other[1:]), .15, f"{joint} at {q[joint]:.0f}")

    def test_the_replay_puts_cranks_and_rods_where_the_robot_has_them(self):
        drawn, poses = replay.layout(self.r), list(self.poses(20))
        angles = {j.name: np.array([q.get(j.name, 0.) for q in poses]) for j in self.r.joints}
        pieces, wrong = replay.linkage(self.r, angles), 0.
        for k in range(len(poses)):
            q = {n: float(v[k]) for n, v in angles.items()}
            want, seen = rb.frames(self.r, q), {"torso": (np.eye(3), np.zeros(3))}
            for j in drawn:
                R, p = seen[j["parent"]]
                turn = pieces[j["rod"][0]][j["rod"][1]][k, j["rod"][2]] if "rod" in j else j.get("hold") or q[j["name"]]
                seen[j["child"]] = R@rb.rotation(j["axis"], float(turn)), p+R@np.array(j["at"])
            wrong = max(wrong, *(float(np.abs(seen[n][1]-want[n][1]).max()) for n in self.r.hung))
        self.assertLess(wrong, 1e-6)

    def test_left_is_the_mirror_image_of_right(self):
        train = rods.Train(self.r)
        names = list(train.names)
        for q in self.poses(5):
            both = {**q, **{n.replace("right_", "left_"): v*(-1 if n.endswith("_roll") else 1) for n, v in q.items() if n.startswith("right_") and n in names}}
            s = dict(zip(names, train.turn(np.radians([both.get(n, 0.) for n in names]))))
            for n in names:
                if n.startswith("right_") and n in self.r.dims["rods"]:
                    self.assertAlmostEqual(abs(s[n]), abs(s[n.replace("right_", "left_")]), places=9)

    def test_no_rod_comes_near_its_dead_centre_and_a_longer_one_does(self):
        for n, row in leg_study.rod_rows(self.r).items():
            self.assertGreater(row["sine"], leg_study.GATES["rod"]["sine"], n)
            self.assertLessEqual(row["force_n"], leg_study.GATES["rod"]["force_n"], n)
        wrong = copy.deepcopy(self.r.dims["rods"]["right_hip_pitch"])
        wrong["ball"] = [1.5*v for v in wrong["ball"]]          # a lever half as long again needs more way than the crank has
        with self.assertRaises((rods.Unreachable, AssertionError)):
            rod = rods.Rod(wrong)
            j = self.r.joint("right_hip_pitch")
            s = rod.shape(np.radians(np.linspace(*j.limits, 40))[:, None])
            self.assertGreater(min(s["crank_sine"].min(), np.min(s["lever_sine"])), leg_study.GATES["rod"]["sine"])

    def test_the_exported_ring_turns_as_the_sums_say_and_a_wrong_rod_shows(self):
        text = self.export()
        errors = self.follow(text)
        self.assertLess(max(errors.values()), .05, errors)
        # The rod of the right knee a millimetre longer: its shin ends somewhere else.
        z = rods.Rod(self.r.dims["rods"]["right_knee"]).length*1e-3
        good = f'<site name="right_knee_rod" pos="0 0 {z:.9g}"'
        self.assertIn(good, text)
        errors = self.follow(text.replace(good, f'<site name="right_knee_rod" pos="0 0 {z+.001:.9g}"'))
        self.assertGreater(errors["right_knee"], 2.)

    def export(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.folder = Path(home.name)
        found = files.simulators(self.r, self.t, body.solids(self.r), self.folder)
        self.assertTrue(found["ok"], found)
        return (self.folder/"Kibi.xml").read_text(encoding="utf-8")

    def follow(self, text):
        """Turn the servos of both legs to a few angles, with Kibi's chest held still and no weight, and compare where the joints end up. In deg."""
        (self.folder/"tried.xml").write_text(text, encoding="utf-8")
        m = mujoco.MjModel.from_xml_path(str(self.folder/"tried.xml"))
        m.opt.gravity[:] = 0
        m.dof_frictionloss[:] = 0
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        start = d.qpos[:7].copy()
        worst = {}
        for knee, hip in ((-10, 5), (-50, 30), (-75, 45)):
            ask = dict(right_knee=knee, right_hip_pitch=hip, right_ankle_pitch=20., right_hip_roll=-6., left_knee=knee+5., left_hip_pitch=hip-3., left_ankle_pitch=15., left_hip_roll=8.)
            for n, v in ask.items():
                d.ctrl[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)] = float(rods.Rod(self.r.dims["rods"][n])([math.radians(ask[c[0]]) for c in self.r.dims["rods"][n]["chain"]])[0])
            for _ in range(1200):
                mujoco.mj_step(m, d)
                d.qpos[:7], d.qvel[:6] = start, 0
            for n, v in ask.items():
                worst[n] = max(worst.get(n, 0.), abs(math.degrees(d.joint(n).qpos[0])-v))
        return worst


class Command(unittest.TestCase):
    """What the legs may be asked, and what is refused in words instead of being cut to fit."""

    @classmethod
    def setUpClass(cls):
        cls.r, cls.t = ready()
        cls.legs = Legs(cls.r)

    def test_there_and_back(self):
        rng = np.random.default_rng(3)
        for _ in range(20):
            pose = self.legs.stance(sway=float(rng.uniform(-12, 12)), depth=float(rng.uniform(0, 20)))
            back = self.legs.joints(self.legs.servos(pose), pose)
            for n, v in pose.items():
                self.assertAlmostEqual(back[n], v, places=4, msg=n)

    def test_counts_go_to_the_bus_and_come_back(self):
        pose = self.legs.stance(depth=10)
        heard = self.legs.heard(self.legs.tell(pose), pose)
        for n, v in pose.items():
            self.assertLess(abs(heard[n]-v), .1, n)

    def test_every_servo_turns_the_way_its_drawn_horn_does(self):
        """There and back proves nothing about the direction. So the horn is watched from outside while its joint turns a little, with no word from rods.py about signs."""
        parts = {p.name: p for p in cad.everything(self.r)}

        def middle(shape):
            b = shape.BoundingBox()
            return np.array([b.xmin+b.xmax, b.ymin+b.ymax, b.zmin+b.zmax])/2
        rest = rb.rest(self.r)
        for n in self.legs.names:
            case, horn = (parts[f"{n.replace('_', ' ')} {k}"] for k in ("servo", "horn"))
            seen = []                                           # the horn from the case, before and after
            for more in (0., 2.):
                f = rb.frames(self.r, rb.complete(self.r, {**rest, n: rest[n]+more}))
                (R, p), (Q, o) = f[case.link], f[horn.link]
                seen.append((R.T@Q, R.T@(o-p)))
            D = seen[1][0]@seen[0][0].T
            about = np.array([D[2, 1]-D[1, 2], D[0, 2]-D[2, 0], D[1, 0]-D[0, 1]])
            outward = seen[0][0]@middle(horn.shape)+seen[0][1]-middle(case.shape)       # the horn sits on the side it is looked at from
            self.assertEqual(self.legs.way(n), np.sign(about@outward), n)

    def test_a_torque_limit_also_slows_the_servo(self):
        for n in self.legs.names:                               # the simulator's own motor at full capped duty and no load
            m = pl.servo_model(self.r, self.r.joint(n), pl.CASE)
            free = math.degrees((m["electric"]*self.r.dims["torque_limits"][n]-m["friction"])/m["slope"])
            self.assertAlmostEqual(self.legs.fastest(n), free, delta=.01*free, msg=n)
        published = rb.actuator(self.r.upper_spec, self.r.joint("right_hip_roll").servo)["no_load_rpm"]*6
        turn = lambda sway: self.legs.servos(self.legs.stance(sway=sway))["right_hip_roll"]
        for share, fine in ((.2, True), (.53, False)):          # of the published speed. The hips have 46% of it
            t = np.arange(0, abs(turn(12.)-turn(0.))/(share*published), .001)
            plan = host.Motion("quick", t, sway=12*t/t[-1], rest=rb.rest_upper(self.r))
            if fine:
                self.assertLess(self.legs.admit(plan)["speed_share"][0], leg_command.SPARE["speed_share"])
            else:
                with self.assertRaisesRegex(Refused, "hip_roll would have to turn"):
                    self.legs.admit(plan)

    def test_a_zero_error_moves_the_joint_by_what_the_rod_makes_of_it(self):
        off = Legs(self.r, Calibration(zero={"right_knee": 2048+57}))
        pose = self.legs.stance()
        a, b = self.legs.tell(pose), off.tell(pose)
        self.assertEqual({n for n in a if a[n] != b[n]}, {"right_knee"})
        self.assertEqual(b["right_knee"]-a["right_knee"], 57)
        heard = self.legs.heard(b, pose)                        # legs that do not know their zero believe the knee 5 deg further, by what the rod makes of 5 deg of its servo
        self.assertAlmostEqual(abs(heard["right_knee"]-pose["right_knee"]), 5/abs(float(rods.Rod(self.r.dims["rods"]["right_knee"])([math.radians(pose["right_knee"])])[1][0])), delta=.4)
        with self.assertRaises(ValueError):
            Legs(self.r, Calibration(zero={"right_wrist": 2048}))

    def test_what_a_leg_cannot_do_is_refused_and_not_cut(self):
        rest = self.legs.stance()
        for change, word in (({"right_knee": -90.}, "right_knee"), ({"right_hip_pitch": 70.}, "right_hip_pitch"), ({"right_hip_pitch": -20., "right_knee": -80.}, "shin"),
                             ({"right_ankle_pitch": 42., "right_ankle_roll": 14.}, "toe cap"), ({"right_ankle_pitch": 42., "right_ankle_roll": -14.}, "toe cap"), ({"right_hip_roll": 6., "left_hip_roll": 0.}, "shins")):
            with self.subTest(change), self.assertRaisesRegex(Refused, word):
                self.legs.check({**rest, **change})
        with self.assertRaises((Refused, ValueError)):
            self.legs.stance(depth=60)

    def test_the_left_leg_is_refused_the_same(self):
        rest = self.legs.stance()
        self.legs.check({**rest, "left_ankle_pitch": 38., "left_ankle_roll": 5.})
        for sign in (1, -1):
            with self.assertRaisesRegex(Refused, "left leg"):
                self.legs.check({**rest, "left_ankle_pitch": 42., "left_ankle_roll": sign*14.})

    def test_poses_that_are_refused_are_those_in_which_parts_meet(self):
        parts = {p.name: p for p in fitting.parts(self.r)}
        rest = self.legs.stance()
        T = lambda f, p: np.column_stack([f[p.link][0], f[p.link][1]])

        def gap(a, b, q):
            f = rb.frames(self.r, rb.complete(self.r, {**rb.rest(self.r), **q}))
            return parts[a].solid.transform(T(f, parts[a])).min_gap(parts[b].solid.transform(T(f, parts[b])), 5.)
        for change, a, b in (({"right_hip_pitch": -16., "right_knee": -84.}, "right hip pitch crank", "right shin"), ({"right_ankle_pitch": 43., "right_ankle_roll": -10.}, "right shin", "right foot")):
            q = {**rest, **change}
            with self.assertRaises(Refused):
                self.legs.check(q)
            whole = min(gap(a, b, q) for a, b in ((a, b), (a, "toe cap" if "toe cap" in parts else b)))
            self.assertLess(whole, 2.5, change)

    def test_a_plan_is_refused_when_it_is_too_fast_or_too_heavy(self):
        calm = leg_moves.motion(self.r, self.t, "step")
        self.legs.admit(calm, self.t)
        quick = leg_moves.motion(self.r, self.t, "squat")
        quick.depth = 25.*np.interp(quick.time, [0, 1., 1.05, 9.], [0, 0, 1, 1])
        with self.assertRaises(Refused):
            self.legs.admit(quick, self.t)
        old, table = ready(OLD)
        with self.assertRaisesRegex(Refused, "hip_roll"):       # the old hips would need more than twice their rated torque on one foot
            Legs(old).admit(leg_moves.motion(old, table, "balance"), table)
        with self.assertRaisesRegex(Refused, "ankle_pitch"):
            Legs(old).admit(leg_moves.motion(old, table, "squat"), table)


class Balance(unittest.TestCase):
    """The body on its feet in the simulator."""

    @classmethod
    def setUpClass(cls):
        cls.r, cls.t = ready()
        cls.control = leg_tune.chosen(NEW)

    def job(self, task="balance", **more):
        return leg_moves.play(dict(build=dict(config=[NEW]), body=NEW, task=task, control=self.control, **more))

    def test_kibi_lifts_a_foot_puts_it_down_further_ahead_and_stands_again(self):
        row = self.job("step")
        self.assertEqual(row["status"], "pass", {k: v for k, v in row["states"].items() if v != "pass"})
        self.assertGreater(row["metrics"]["forward_mm"], 10)
        self.assertGreater(row["metrics"]["alone_s"], .8)
        self.assertLess(row["metrics"]["slip_mm"], 1.)

    def test_nothing_holds_kibi_but_the_floor(self):
        m = mujoco.MjModel.from_xml_string(pl.xml(self.r, self.t))
        ties = [i for i in range(m.neq) if m.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT]
        self.assertEqual(ties, [])
        self.assertEqual(int((m.jnt_type == mujoco.mjtJoint.mjJNT_FREE).sum()), 1)
        self.assertEqual((m.nmocap, float(m.body_gravcomp.max())), (0, 0.))
        for i in range(m.neq):                                  # what is tied together are gears inside an arm, no leg
            self.assertNotRegex(m.joint(m.eq_obj1id[i]).name, "hip|knee|ankle")

    def test_a_foot_that_stays_down_or_falls_ahead_does_not_count_as_a_step(self):
        """A plan whose foot never leaves the floor has to fail on what the floor felt, not on what was planned."""
        real = leg_moves.motion

        def flat(robot, table, name, side="right", talk=None):
            m = real(robot, table, name, side, talk)
            other = m.marks["lifts"]
            m.feet = {**m.feet, other: (m.feet[other][0], 0*m.feet[other][1])}
            return m
        with mock.patch.object(leg_moves, "motion", flat):
            row = self.job("step")
        self.assertEqual(row["status"], "fail")
        self.assertIn("fail", {row["states"]["clear_mm"], row["states"]["slip_mm"]})

    def test_a_weak_servo_is_noticed(self):
        real = trials.run

        def weak(*a, **k):
            def sabotage(p, i):
                p.cap = np.where(np.isin(p.names, ["right_hip_roll"]), .12, p.cap)
            return real(*a, **k, sabotage=sabotage)
        with mock.patch.object(trials, "run", weak):
            self.assertEqual(self.job("balance")["status"], "fail")

    def test_two_feet_carry_the_whole_weight_and_the_shares_add_up(self):
        row = self.job("far_shift", keep=True)
        load = row["record"]["load"].astype(float).sum(1)
        t = row["record"]["time"]
        self.assertLess(abs(load[t > t[-1]-.5].mean()/row["record"]["weight"]-1), .01)


def as_before(lean, was, name=""):
    """Whether a trial came out as it did at ce9d448, and what to say if not. lean plays it with its weight changed by a share.

    By the rule of engine/benchmark.py. Shapes are weighed a few parts in a billion differently on another processor, and in some trials contact makes 0.01 deg of that.
    So a small difference passes, and a larger one only if changing the weight by that little moves the trial as far.
    """
    now, close = lean(0.), max(benchmark.LEAST, benchmark.SHARE*abs(was))
    tries = [now] if abs(now-was) <= close else [now, *map(lean, benchmark.NUDGES)]
    low, high = min(tries), max(tries)
    room = high-low+close
    return low-room <= was <= high+room, f"{name}: leans {now:.4f} deg and was {was:.4f}. Tiny changes of the weight give {low:.4f} to {high:.4f}"


class Sums(unittest.TestCase):
    """Loads, weights and results."""

    @classmethod
    def setUpClass(cls):
        cls.r, cls.t = ready()

    def test_loads_from_above_a_joint_and_from_below_are_the_same(self):
        r, t = ready("character")                               # no moving fingers, which host.holding counts to the leg below them
        for sway, depth, share in ((0, 0, None), (0, 14, None), (20, 0, None), (leg_moves.over_foot(r, t, "right", 8.5, None, 7), 7, 1.)):
            for j, (a, b) in leg_study.from_above(r, t, sway, depth, share).items():
                self.assertAlmostEqual(a, b, delta=.05, msg=f"{j} {sway} {depth}")

    def test_torque_at_the_servo_is_what_virtual_work_says(self):
        q = {**rb.rest(self.r), **{k: float(v) for k, v in rb.leg_pose(self.r, 10., 8.).items()}}
        train = rods.Train(self.r)
        x = np.radians([q[n] for n in train.names])
        held = np.random.default_rng(1).uniform(-.1, .1, len(x))
        s = train.torque(x, held)
        for i, n in enumerate(train.names):
            step = np.zeros(len(x))
            step[i] = 1e-5
            self.assertAlmostEqual(float(s@(train.turn(x+step)-train.turn(x-step))/2e-5), float(held[i]), places=5, msg=n)

    def test_every_sum_counts_the_friction_of_the_rods_as_the_simulator_does(self):
        """The simulator takes the loss off the rating of a servo and the sums add it to the load, so the share of the rating has to come out the same."""
        load = leg_study.loads(self.r, self.t)["single"]
        pose = host.static_state(self.r, self.t, leg_moves.over_foot(self.r, self.t, "right", leg_study.PACE["inside_mm"], None, 7), 7)["angles"]
        held = {n: v["joint"]*1e-3 for n, v in load.items()}
        crank, lossy = leg_study.at_servo(self.r, pose, held), 0
        for n, v in load.items():
            j = self.r.joint(n)
            rated = pl.servo_model(self.r, j, pl.settings())["rated"]
            self.assertAlmostEqual(v["share"], abs(crank[n])/rated, places=9, msg=n)
            lossy += abs(v["servo"]) > 1e3*abs(crank[n])*1.01
            own = size.SERVOS[j.servo]["rated"]*1e-3
            q = np.radians(np.linspace(*j.limits, 401))[:, None]
            row = self.r.dims["rods"].get(n)
            if row:                                             # engine/sizing takes the worst place of the travel
                least = float(np.abs(rods.Rod(row)(q)[1]).min())
                self.assertAlmostEqual(size.arrives(self.r.dims["config"], leg_study.KIND(n)), least*rated/own, delta=.012, msg=n)
        self.assertEqual(lossy, 8)                              # all but the ankle roll, which has no rod
        still = host.Motion("still", np.arange(0, .2, .001), depth=np.full(200, 14.), rest=rb.rest_upper(self.r))         # and the command layer
        share, worst, _ = Legs(self.r).admit(still, self.t)["torque_share"]
        st = host.static_state(self.r, self.t, 0., 14.)
        need = leg_study.at_servo(self.r, st["angles"], host.holding(self.r, self.t, 0., 14.))[worst]
        model = pl.servo_model(self.r, self.r.joint(worst), pl.settings())
        self.assertAlmostEqual(share, abs(need)/(model["stall"]*self.r.dims["torque_limits"][worst]), places=9)

    def test_a_body_that_leans_more_does_not_beat_another(self):
        """Every row of the comparison has a name of its own. Two were called lean once, and the second one silently took the place of the first."""
        whole = json.loads((leg_command.DESIGN/"study.json").read_text(encoding="utf-8"))["candidates"]
        self.assertEqual(sum(k in leg_study.COMPARE for k in ("leaned", "lean")), 2)
        one = copy.deepcopy(next(r for r in whole if r["name"] == "rods"))
        other = copy.deepcopy(one)
        other["mass_g"] -= 50
        rows = leg_study.beaten([one, other])
        self.assertEqual((len(rows[0]["beaten_by"]), rows[1]["beaten_by"]), (1, []))
        other["trials"]["hard"]["lean_deg"] += 1
        self.assertEqual([r["beaten_by"] for r in leg_study.beaten([one, other])], [[], []])

    def test_cranks_and_rods_weigh_once(self):
        apart = mass.apart(self.r, self.t)
        self.assertAlmostEqual(sum(v["mass_g"] for v in apart["links"].values()), self.t["total_g"], places=6)
        listed = sum(p.mass for p in cad.everything(self.r))
        self.assertAlmostEqual(listed, self.t["total_g"], places=3)

    def test_the_controls_are_what_they_were(self):
        """The three bodies before the legs: weight, holding torque and servos to many digits, and three trials as close as another processor plays them."""
        for name, was in FROZEN.items():
            r, t = ready(name)
            self.assertAlmostEqual(t["total_g"], was["grams"], places=2)
            held = host.holding(r, t, 0., 7.)
            for j, v in was["hold_nm"].items():
                self.assertAlmostEqual(held[j], v, delta=1e-6, msg=f"{name}, {j}")
            for j, row in was["servos"].items():
                now = pl.servo_model(r, r.joint(j), pl.CASE)
                for k, v in row.items():
                    self.assertAlmostEqual(now[k], v, delta=1e-8*max(1., abs(v)), msg=f"{name}, {j}, {k}")
            jobs = {j["label"]: j for j in bench.required(dict(config=[name]), exp=r.exp)}
            for trial, value in was["lean_deg"].items():
                job = jobs[trial]
                lean = lambda e: bench.one(dict(job, gaps=False, case=dict(job.get("case") or {}, mass_factor=(job.get("case") or {}).get("mass_factor", 1.)*(1+e))))["metrics"]["tilt_error_deg"]
                self.assertTrue(*as_before(lean, value, f"{name}, {trial}"))

    def test_a_real_change_is_not_taken_for_rounding(self):
        rough = lambda middle: lambda e: middle+.007*math.sin(e*2e9)                    # a trial that moves by 0.014 when the weight changes by a few parts in a billion
        self.assertTrue(as_before(rough(.867), .88)[0])
        self.assertTrue(as_before(rough(.85), .88)[0])
        self.assertFalse(as_before(rough(.80), .88)[0])
        self.assertFalse(as_before(lambda e: .85, .88)[0])      # as far off as the second one, but nothing here hangs on rounding
        r, t = ready("expressive")
        was = FROZEN["expressive"]
        heavy = copy.deepcopy(t)
        heavy["links"]["head"]["mass_g"] += .1
        self.assertGreater(max(abs(host.holding(r, heavy, 0., 7.)[j]-v) for j, v in was["hold_nm"].items()), 2e-6)         # a tenth of a gram in the head shows, at twice what the test allows

    def test_the_knee_of_the_eight_servo_legs_has_no_motor_and_follows_the_hip(self):
        r, t = leg_eight.ready()
        self.assertEqual(sum("hip" in j.name or "knee" in j.name or "ankle" in j.name for j in r.driven), 8)
        self.assertLess(t["total_g"], self.t["total_g"]-40)
        k = rb.complete(r, {**rb.rest(r), "right_hip_pitch": 20.})
        self.assertAlmostEqual(k["right_knee"], -40.)
        row = leg_eight.coupling()
        turn, _ = row(np.radians([[0.], [20.], [40.]]))
        self.assertLess(np.abs(np.abs(np.degrees(turn))-[0, 40, 80]).max(), 2.)

    def test_the_landing_is_counted_twice_and_the_weak_spot_is_named(self):
        rows, _, load = leg_loads.main_table()
        half, _, _ = leg_loads.main_table(times=1.)
        a, b = ({r["part"]: r for r in v if "blocked" not in r["kind"]} for v in (rows, half))
        for k in a:
            if a[k]["load"] > 1.:
                self.assertAlmostEqual(a[k]["load"], 2*b[k]["load"], delta=.02*a[k]["load"]+.02, msg=k)
        self.assertIn("hip roll", min(a.values(), key=lambda r: r["nominal"])["part"])


class Results(unittest.TestCase):
    """What is written down is what the files give."""

    def test_the_study_in_the_repository_is_what_the_files_give(self):
        with contextlib.redirect_stdout(io.StringIO()) as said:
            leg_study.main([])
        self.assertIn("still fits", said.getvalue())

    def test_the_readme_says_what_the_results_say(self):
        with contextlib.redirect_stdout(io.StringIO()):
            leg_report.main([])
        shown = leg_report.tables(json.loads(leg_tune.KEPT.read_text(encoding="utf-8")))
        self.assertGreaterEqual(set(shown), {"tuning", "second", "tasks", "heldout", "faults", "numbers", "supply", "trials"})

    def test_the_unseen_conditions_are_those_that_were_written_down_first(self):
        again = leg_moves.drawn()
        self.assertEqual(len(again), 12)
        kept = json.loads(leg_tune.KEPT.read_text(encoding="utf-8"))["held_out"]["conditions"]
        for i, c in enumerate(again):
            for k, v in c.items():
                np.testing.assert_allclose(kept[f"drawn {i+1}"][k], v, atol=1e-9)
        for k, (lo, hi) in leg_moves.HELD["draw"]["over"].items():
            got = [c["com_shift_mm"][0 if k == "com_x_mm" else 1] if k.startswith("com_") else c[k] for c in again]
            self.assertTrue(lo <= min(got) < lo+(hi-lo)/12 and hi-(hi-lo)/12 < max(got) <= hi, k)

    def test_both_bodies_had_the_same_settings_to_try(self):
        book = json.loads(leg_tune.KEPT.read_text(encoding="utf-8"))
        kept, second = book["tuning"], book["second"]
        self.assertEqual([f["control"] for f in kept[OLD]["tried"][:9]], [f["control"] for f in kept[NEW]["tried"][:9]])
        self.assertEqual(len(kept[OLD]["tried"]), len(kept[NEW]["tried"]))
        self.assertEqual([f["control"] for f in second[OLD]["tried"][-8:]], [f["control"] for f in second[NEW]["tried"][-8:]])
        got = {n: bench.ready(dict(config=[n]))[0].dims["config"]["control"] for n in (OLD, NEW)}
        self.assertEqual({k: got[NEW][k] for k in leg_tune.chosen(NEW)}, leg_tune.chosen(NEW))                      # what the search picked is what the body gets
        self.assertEqual(got[OLD], dict(ankle_p=.8, ankle_d=.07, ankle_i=3., hip_p=.1, roll_p=.4))                  # and the old body keeps what it had


class Together(unittest.TestCase):
    """Can the leg be put together? Each fault below was in the drawings once, or is one that a check could miss."""

    @classmethod
    def setUpClass(cls):
        cls.robot = body.build([NEW])
        cls.rows = fitting.parts(cls.robot, leg_access.leg)

    def changed(self, name, solid):
        """The same parts with one of them drawn another way."""
        rows = [copy.copy(r) for r in self.rows]
        part = next(r for r in rows if r.name == name)
        part.solid = solid(part.solid)
        return rows

    def test_every_part_slides_into_its_place_and_a_post_in_the_way_is_named(self):
        self.assertEqual([w for w in leg_access.ways(self.robot, self.rows) if w[1]], [])
        near = self.changed("right foot", lambda s: s+fitting.m3.Manifold.cube((5., 1., 5.)).translate((-2.5, -11.9, -2.5)))     # the post stood here first
        found = {n: h for n, h in leg_access.ways(self.robot, near) if h}
        self.assertEqual(set(found), {"ankle roll servo out of the shoe"})
        self.assertIn("foot", found["ankle roll servo out of the shoe"])

    def test_every_screw_holds_and_one_that_is_too_short_is_named(self):
        self.assertEqual([r for r in arm_access.holds(self.robot, self.rows, leg_access.LEG) if r[3]], [])
        out = self.changed("right shin shell back screw", lambda s: s.translate((0, -3.2, 0)))
        self.assertEqual([r[0] for r in arm_access.holds(self.robot, out, leg_access.LEG) if r[3]], ["right shin shell back screw"])
        gone = self.changed("right toe cap", lambda s: s-fitting.m3.Manifold.cylinder(30, 2.6, 2.6, 24).translate((26., 37., -9.)))
        self.assertIn("right shoe screws", [r[0] for r in arm_access.holds(self.robot, gone, leg_access.LEG) if r[3]])

    def test_a_straight_screwdriver_reaches_every_screw_when_its_turn_comes(self):
        found = arm_access.everything(self.robot, leg_access.LEG)
        self.assertEqual(len(found), 25)                       # 24, and the centre screw of the shoe servo by itself
        self.assertEqual([(n, first) for n, first, _ in found if first], [])


class Crossed(unittest.TestCase):
    """Every joint may be within its own limits and two parts still meet. A program must not get such a pose past the command layer."""

    def test_poses_in_which_parts_of_the_legs_meet_are_refused(self):
        robot = body.build([NEW])
        ours = lambda p: any(w in p.link for w in ("hip", "thigh", "shin", "knee", "ankle", "foot")) or p.name == "pelvis frame"
        rows, legs, blind = fitting.parts(robot, ours), Legs(robot), Legs(robot)
        blind.meets = []

        def allowed(who, pose):
            try:
                who.check(pose)
            except Refused:
                return False
            return True
        some = list(fitting.poses(robot, 40))
        meet = [bool(fitting.combined(rows, robot, [p])["meet"]) for p in some]
        self.assertGreaterEqual(sum(meet), 10)
        self.assertGreaterEqual(sum(allowed(legs, p) for p in some), 10)       # refusing everything would be no art
        self.assertEqual([p for p, hit in zip(some, meet) if hit and allowed(legs, p)], [])
        self.assertTrue([p for p, hit in zip(some, meet) if hit and allowed(blind, p)], "without its rules it lets such a pose through, and this test sees it")


class Exports(unittest.TestCase):
    """Files of the whole body. Each planted fault has to be named."""

    @classmethod
    def setUpClass(cls):
        cls.home = tempfile.TemporaryDirectory()
        cls.folder = Path(cls.home.name)
        import show
        with contextlib.redirect_stdout(io.StringIO()):
            cls.made = files.everything([NEW], cls.folder, cad_file=False)
            show.everything([NEW], cls.folder)

    @classmethod
    def tearDownClass(cls):
        cls.home.cleanup()

    def test_files_and_page_agree_and_every_planted_fault_is_named(self):
        self.assertTrue(self.made["ok"])
        self.assertEqual(agree.compare(self.folder, cad_file=False), [])
        page, table = self.folder/"Character.html", self.folder/"parts.csv"
        for path, old, new, said in ((page, '"name":"right_knee","joint"', '"name":"right_kneeling","joint"', "rods"),
                                     (table, "right knee rod,leg frame,right_knee_rod", "right knee rod,leg frame,right_thigh", "right")):
            text = path.read_text(encoding="utf-8")
            if old not in text:
                old, new = old.replace('":"', '": "').replace('","', '", "'), new.replace('":"', '": "').replace('","', '", "')
            self.assertIn(old, text, path.name)
            path.write_text(text.replace(old, new, 1), encoding="utf-8")
            try:
                found = agree.compare(self.folder, cad_file=False)
            finally:
                path.write_text(text, encoding="utf-8")
            self.assertTrue(any(said in w for w in found), found)


# Taken from the bodies at ce9d448, before the legs were touched.
FROZEN = json.loads((leg_command.DESIGN/"frozen.json").read_text(encoding="utf-8"))["bodies"]


if __name__ == "__main__":
    unittest.main()
