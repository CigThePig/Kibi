"""Kibi's geared arms: do the drawing, the command layer, the simulator, the sums and every file mean the same arm, and are planted faults noticed?"""
import contextlib
import dataclasses
import io
import itertools
import json
import math
from pathlib import Path
import random
import re
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import agree
import arm_access
import arm_bench
import arm_command as ac
import arm_first
import arm_leads
import arm_report
import arm_scenes
import arm_study
import body
import digits
import files
import fitting
import geared
import kit
import layout
import show
import bench as whole
import blocks
import mass
import moving
import plant as pl
import power
import replay
import robot as rb

size = blocks.size
OURS = ["articulate"]
ONE = ["expressive", "arms.right=geared", "wrists.right=turn", "shoulder_span_mm=89.6", "moves.palms_mm=160"]
STAND = ["articulate", "legs=stand"]


def turned(robot, **q):
    """Frames of all links with some joints of the arms moved, and everything else at rest."""
    return rb.frames(robot, rb.complete(robot, {**rb.rest(robot), **q}))


def few(robot, *links):
    return fitting.parts(robot, lambda p: p.link in links)


class Axes(unittest.TestCase):
    """The command layer works out on its own where the palm is and where it faces, without the drawing. Both have to say the same."""

    @classmethod
    def setUpClass(cls):
        cls.robot = body.build(OURS)
        cls.poses = [dict(front=a, side=b, elbow=c, turn=d) for a, b, c, d in ((0, 16, 10, 0), (90, 20, 0, 90), (-40, 60, 90, -90), (30, 100, 45, 35), (70, 9, 118, -20))]

    def apart(self, robot):
        """How far the two are apart at the worst: palm in mm, its direction and that of the fingers as the length between two unit vectors."""
        worst = [0., 0., 0.]
        arms = ac.Arms.of(robot)
        for side, s in (("right", 1), ("left", -1)):
            shoulder = np.array(robot.joint(f"{side}_front").at, float)
            for q in self.poses:
                r, p = turned(robot, **{f"{side}_{j}": float(v) for j, v in q.items()})[f"{side}_hand"]
                drawn = r@np.array(robot.palm(side)[1], float)+p-shoulder, r@np.array([-s, 0., 0.]), r@np.array([0., 0., -1.])
                for i, (a, b) in enumerate(zip(drawn, arms[side].where(q))):
                    worst[i] = max(worst[i], float(np.linalg.norm(a*(s, 1, 1)-np.array(b))))
        return worst

    def with_joint(self, name, **change):
        return dataclasses.replace(self.robot, joints=[dataclasses.replace(j, **change) if j.name == name else j for j in self.robot.joints])

    def test_drawing_and_command_layer_put_both_palms_in_the_same_place(self):
        palm, faces, points = self.apart(self.robot)
        self.assertLess(palm, .02)
        self.assertLess(max(faces, points), 1e-3)

    def test_a_longer_or_shorter_old_arm_has_its_palm_where_it_is_drawn(self):
        for long in (100, 140, 240):                            # the forearm of the shortest is longer than half of it
            robot = body.build(["character", "legs=stand", f"arm_mm={long}"])
            for side, s in (("right", 1), ("left", -1)):
                for q in (dict(front=0., side=24., elbow=10.), dict(front=60., side=30., elbow=40.)):
                    r, p = turned(robot, **{f"{side}_{j}": v for j, v in q.items()})[robot.palm(side)[0]]
                    palm = (r@np.array(robot.palm(side)[1], float)+p-robot.joint(f"{side}_front").at)*(s, 1, 1)
                    self.assertLess(np.linalg.norm(palm-ac.Arms.of(robot)[side].where(q)[0]), .02, (long, side))
                    self.assertGreater(np.linalg.norm(palm-ac.Arm("fork", side=side).where(q)[0]), 4, long)       # an arm that does not know its length

    def test_the_replay_holds_a_clicked_wrist_and_closed_fingers_where_they_are(self):
        held = {j["name"]: j.get("hold") for j in replay.layout(body.build(["articulate", "legs=stand", "wrists=30", "moves.wave_turn_deg=0"]))}
        self.assertEqual((held["right_turn"], held["left_turn"], held["right_elbow"]), (30., 30., None))
        self.assertGreater(min(held[f"{s}_{f}_knuckle"] for s in ("right", "left") for f in ("index", "fingers")), 60)

    def test_a_reversed_sign_a_wrong_axis_and_a_shifted_palm_are_noticed(self):
        axis = lambda n: self.robot.joint(n).axis
        for name, robot in (("left shoulder not mirrored", self.with_joint("left_side", axis=axis("right_side"))), ("elbow reversed", self.with_joint("right_elbow", axis=(-1, 0, 0))),
                            ("wrist reversed", self.with_joint("left_turn", axis=axis("right_turn"))), ("wrist bends across the forearm", self.with_joint("right_turn", axis=(0, 1, 0)))):
            with self.subTest(name):
                self.assertGreater(max(self.apart(robot)[1:]), .3)
        moved = dataclasses.replace(self.robot, dims={**self.robot.dims, "palms": {**self.robot.dims["palms"], "right": ("right_hand", tuple(np.add(self.robot.palm("right")[1], (3, 0, 0))))}})
        if moved.palm("right") != self.robot.palm("right"):
            self.assertGreater(self.apart(moved)[0], 2.9)
        else:
            self.fail("the palm of a body no longer comes from dims, so this test looks at nothing")

    def test_the_wrist_turns_the_hand_about_the_forearm_and_moves_nothing_else(self):
        for side, s in (("right", 1), ("left", -1)):
            a, b = (turned(self.robot, **{f"{side}_elbow": 90., f"{side}_turn": t}) for t in (0., 90.))
            for link in self.robot.links:
                still = np.allclose(a[link][0], b[link][0], atol=1e-9) and np.allclose(a[link][1], b[link][1], atol=1e-9)
                self.assertEqual(still, digits.carrier(link) != f"{side}_forearm" or link == f"{side}_forearm", link)
            palm = np.array(self.robot.palm(side)[1], float)
            self.assertLess(np.linalg.norm(a[f"{side}_hand"][0]@palm+a[f"{side}_hand"][1]-b[f"{side}_hand"][0]@palm-b[f"{side}_hand"][1]), .01)        # it turns on the spot
            self.assertAlmostEqual((b[f"{side}_hand"][0]@np.array([-s, 0, 0]))[2], 1., delta=.05)       # with the forearm level, plus 90 looks up. At rest the arm stands out a little
            for finger in ("index1", "fingers1", "thumb", "spool"):                                     # and the fingers go with it
                self.assertGreater(np.linalg.norm(a[f"{side}_{finger}"][1]-b[f"{side}_{finger}"][1]), 2, finger)

    def test_the_drawn_palm_is_where_the_simulator_has_it(self):
        table = mass.table(self.robot)
        p = pl.Plant(self.robot, table)
        q = rb.complete(self.robot, {**rb.rest(self.robot), "right_front": 60., "right_side": 40., "right_elbow": 50., "right_turn": 70.})
        p.place(q)
        pl.mujoco.mj_forward(p.m, p.d)
        r, at = rb.frames(self.robot, q)["right_hand"]
        root, turn = p.d.body("torso"), p.d.body("torso").xmat.reshape(3, 3)
        self.assertLess(np.linalg.norm(turn.T@(p.d.body("right_hand").xpos-root.xpos)*1e3-at), .02)
        self.assertLess(np.abs(turn.T@p.d.body("right_hand").xmat.reshape(3, 3)-r).max(), 1e-4)
        drawn = next(s for s in body.solids(self.robot) if s.name == "right palm skin")
        self.assertEqual(drawn.link, "right_hand")
        points = np.asarray(drawn.mesh[0])-self.robot.palm("right")[1]
        self.assertTrue((points.min(0)[1:] < 0).all() and (points.max(0)[1:] > 0).all())        # the skin of the palm spreads around that point
        self.assertLess(points.max(0)[0], 0)                    # on the side that looks at the body


class Gears(unittest.TestCase):
    """What a pair of gears and a spring do to a servo."""

    def test_the_drawn_teeth_have_the_ratio_that_the_simulator_uses(self):
        robot = body.build(OURS)
        for side in ("right", "left"):
            for joint, gear in (("side", "rollgear"), ("elbow", "elbowgear"), ("turn", "wristgear")):
                j = robot.joint(f"{side}_{gear}")
                self.assertEqual(j.follows[0], f"{side}_{joint}")
                self.assertAlmostEqual(j.follows[1]*robot.dims["gears"][f"{side}_{joint}"]["ratio"], 1.)
        self.assertAlmostEqual(robot.dims["gears"]["right_turn"]["ratio"], geared.MOTOR.z/geared.ROTOR.z)
        self.assertAlmostEqual(geared.ROTOR.r/geared.MOTOR.r, geared.W["teeth"][1]/geared.W["teeth"][0])

    def test_gears_stay_in_mesh_and_a_gear_that_turns_the_wrong_way_or_too_fast_runs_into_its_partner(self):
        robot = body.build(OURS)
        rows = {p.name: p for p in few(robot, "right_carrier", "right_rollgear", "right_forearm", "right_elbowgear", "right_hand", "right_wristgear")}
        for joint, gear, a, b, angles in (("side", "rollgear", "right shoulder roll pinion", "right shoulder ring gear", (20, 47, 88)), ("elbow", "elbowgear", "right elbow pinion", "right elbow ring gear", (13, 58, 101)),
                                          ("turn", "wristgear", "right wrist servo gear", "right wrist gear", (-71, 7, 52))):
            deep = lambda k: max(fitting.moving.shared(*(rows[n].placed(turned_by(k, v)[rows[n].link])[0] for n in (a, b)))[0] for v in angles)

            def turned_by(k, v):
                q = rb.complete(robot, {**rb.rest(robot), f"right_{joint}": float(v)})
                return rb.frames(robot, {**q, f"right_{gear}": k*q[f"right_{gear}"]})
            with self.subTest(joint):
                self.assertLessEqual(deep(1.), .03)
                self.assertGreater(deep(-1.), .1)
                self.assertGreater(deep(1.5), .1)

    def test_a_missing_reduction_and_a_lost_share_of_torque_change_the_servo(self):
        robot = body.build(OURS)
        joint, case = robot.joint("right_turn"), pl.settings({})
        real = pl.servo_model(robot, joint, case)
        bare = pl.servo_model(dataclasses.replace(robot, dims={**robot.dims, "gears": {}}), joint, case)
        k, share = geared.RATIO, geared.SPEC["stage"]["efficiency"]
        self.assertAlmostEqual(real["stall"], bare["stall"]*share/k)
        self.assertAlmostEqual(real["rated"], bare["rated"]*share/k)
        self.assertAlmostEqual(real["speed"], bare["speed"]*k)
        self.assertAlmostEqual(real["rotor"], bare["rotor"]/k**2)
        self.assertGreater(real["play"], bare["play"]*k)

    def test_a_joint_holds_what_paper_says_and_a_spring_with_the_wrong_sign_is_noticed(self):
        """Weights, levers and springs added up by hand, against the torque that the simulated motor really gives."""
        for config, pose, grams in ((OURS, "level to the side", 20), (OURS, "forearm up", 20), (["expressive"], "level to the front", 20)):
            with self.subTest(config[0], pose=pose):
                r = arm_bench.hold(tuple(config), pose, grams)
                self.assertLess(r["most_apart_mNm"], 2., r)
                self.assertGreater(max(abs(v["simulated"]) for v in r["joints"].values()), 30)
        with mock.patch.object(pl, "sprung", lambda robot, j, real=pl.sprung: real(robot, j).replace('springref="-', 'springref="')):
            self.assertGreater(arm_bench.hold(tuple(OURS), "forearm up", 20)["most_apart_mNm"], 5)

    def test_springs_close_the_play_and_broken_ones_show(self):
        for joint, pose, least in (("side", "level to the front", 1.), ("elbow", "level to the side", .5)):
            whole_, broken = (arm_bench.play(tuple(OURS), change, pose)["gives"][joint]["deg"] for change in (None, arm_bench.BROKEN))
            self.assertLess(whole_, .02, joint)
            self.assertGreater(broken, least, joint)


class Fit(unittest.TestCase):
    """Real parts over the whole travel. The full check is character.py fit, which looks at everything against everything."""

    @classmethod
    def setUpClass(cls):
        cls.robot = body.build(OURS)

    def test_the_elbow_turns_freely_and_a_block_in_its_way_between_two_looks_is_found(self):
        rows = few(self.robot, "right_upper", "right_elbowgear", "right_forearm")
        r = fitting.sweep(rows, self.robot, "right_elbow")
        self.assertEqual((r["free"], r["close"], r["unproved"]), ((0., 118.), [], []))
        f = turned(self.robot, right_elbow=61.7)
        shell = next(p for p in rows if p.name == "right forearm shell").mesh.vertices
        low = shell[shell[:, 2] < shell[:, 2].min()+.2]
        at = f["right_upper"][0].T@(f["right_forearm"][0]@low[low[:, 1].argmax()]+f["right_forearm"][1]-f["right_upper"][1])         # the front of the lower end of the forearm passes here
        block = SimpleNamespace(name="block", link="right_upper", kind="designed", module="added", colour=(1, 1, 1), mesh=kit.mesh(kit.box(at-.4, at+.4), kit.FIT))
        r = fitting.sweep([*rows, fitting.Part(block)], self.robot, "right_elbow")
        self.assertLess(r["free"][1], 75)
        self.assertIn("block", r["stopped_by"][1][0])

    def test_the_wrist_ends_at_its_own_stops_before_the_lead_of_the_hand_gets_too_short(self):
        wide = dataclasses.replace(self.robot, joints=[dataclasses.replace(j, limits=(-100., 100.)) if j.name == "right_turn" else j for j in self.robot.joints])
        r = fitting.sweep(few(self.robot, "right_forearm", "right_hand", "right_wristgear"), wide, "right_turn")
        for free, by in zip(r["free"], r["stopped_by"]):
            self.assertTrue(90 < abs(free) < 95, r["free"])
            self.assertIn("right wrist rotor", by[0])
        r = fitting.sweep(few(self.robot, "right_forearm", "right_hand", "right_wristgear"), self.robot, "right_turn")
        self.assertEqual((r["free"], r["close"], r["unproved"]), ((-90., 90.), [], []))       # up to there it never rubs
        good = arm_leads.at_wrist(self.robot)
        self.assertEqual(good["touches"], {})
        self.assertGreaterEqual(good["bend_mm"], 3)
        self.assertLess(good["most_mm"]-good["least_mm"], .1)
        rows = few(self.robot, "right_hand")
        cup = next(p for p in rows if p.name == "right wrist rotor")
        cup.solid += fitting.m3.Manifold.cube((3, 3, 2.4)).translate((-1.5, 6, 13.3))         # a lug that stands out as far as the first one did
        self.assertIn("right wrist rotor", arm_leads.at_wrist(self.robot, rows)["touches"])

    def test_only_gears_of_one_pair_and_a_bearing_on_its_own_axle_may_touch(self):
        self.assertTrue(geared.meant("right elbow pinion", "right elbow ring gear"))
        for a, b in (("right elbow pinion", "left elbow ring gear"), ("right elbow pinion", "right shoulder ring gear"), ("right elbow servo", "right elbow ring gear"), ("right forearm frame", "right upper arm inner half")):
            self.assertFalse(geared.meant(a, b), (a, b))

    def test_a_servo_that_sits_a_little_beside_its_place_is_noticed(self):
        rows = few(self.robot, "right_upper", "right_elbowgear")
        self.assertEqual(fitting.at_rest(rows, self.robot), [])
        servo = next(p for p in rows if p.name == "right elbow servo")
        servo.mesh.apply_translation((0, 0, .6))
        servo.solid = fitting.solid(servo.mesh)
        servo.corners = fitting.trimesh.bounds.corners(servo.mesh.bounds)
        self.assertTrue(any("right elbow servo" in hit for hit in fitting.at_rest(rows, self.robot)))

    def test_every_screw_can_be_reached_when_its_turn_comes(self):
        found = arm_access.everything(self.robot)
        self.assertGreaterEqual(len(found), 12)
        self.assertEqual({n: first for n, first, _ in found if first}, {})
        self.assertTrue(any(later for _, _, later in found))    # some are covered later on. If none were, the driver would look at nothing

    def test_every_screw_holds_and_one_without_its_post_is_noticed(self):
        found = {n: wrong for n, _, _, wrong in arm_access.holds(self.robot)}
        self.assertGreaterEqual(len(found), 10)
        self.assertEqual({n: w for n, w in found.items() if w}, {})
        rows = few(self.robot, "right_upper")
        half = next(p for p in rows if p.name == "right upper arm inner half")
        half.solid -= fitting.m3.Manifold.cube((30, 12, 5.5)).translate((-15, -20, -13.6))    # the first drawing had lost this post without a word
        self.assertIn("1 of 4 have nothing to hold on to", {n: w for n, _, _, w in arm_access.holds(self.robot, rows)}["right upper arm screws"])

    def test_a_part_that_falls_apart_is_refused(self):
        two = kit.join(kit.box((0, 0, 0), (5, 5, 5)), kit.box((8, 0, 0), (10, 2, 2)))
        with self.assertRaisesRegex(ValueError, "falls into pieces"):
            geared.largest(two)
        self.assertAlmostEqual(geared.largest(kit.join(two, kit.box((4, 0, 0), (9, 2, 2)))).Volume(), 125+8+12, places=3)

    def test_every_wire_reaches_and_a_short_or_misplaced_one_is_noticed(self):
        rows = fitting.parts(self.robot, lambda p: not p.link.startswith("left") and p.link.split("_")[-1] in ("upper", "forearm", "elbowgear", "hand"))
        good = arm_leads.check(self.robot, "elbow", rows)
        self.assertEqual(good["touches"], {})
        self.assertGreater(good["spare_mm"], 5)
        self.assertGreaterEqual(good["bend_mm"], 3)
        spec = arm_leads.SPEC["elbow"]
        with mock.patch.dict(arm_leads.SPEC, elbow={**spec, "long": good["most_mm"]-1}):
            self.assertIn("too short", arm_leads.check(self.robot, "elbow", rows)["touches"])
        with mock.patch.dict(arm_leads.SPEC, elbow={**spec, "from": ["upper", [6.05, -6, -49.15], [0, 0, -1]]}):
            self.assertTrue(arm_leads.check(self.robot, "elbow", rows)["touches"])


class Choice(unittest.TestCase):
    """Which arm on which side, and what a body then is made of."""

    def test_what_no_arm_can_be_is_refused_in_words(self):
        for words, said in ((["character", "wrists=turn"], "wrist"), (["articulate", "wrists=45"], "30"), (["articulate", "arms=springy"], "geared"), (["twelve", "arms=geared"], "drawn"), (["articulate", "wrists.right=loose"], "wrist")):
            with self.subTest(" ".join(words)):
                try:
                    config = size.load(words[0], words[1:])
                    robot = body.build(words)
                except (ValueError, KeyError, SystemExit) as e:
                    self.assertIn(said, str(e))
                else:
                    self.fail(f"{config['name']} went through with {robot.id}")

    def test_an_arm_is_drawn_once_and_no_part_of_the_old_one_is_left_under_it(self):
        robot = body.build(ONE)
        names = [s.name for s in body.solids(robot)]
        self.assertEqual(len(names), len(set(names)))
        old = {s.name for s in body.solids(body.build(["expressive"])) if digits.carrier(s.link).split("_")[-1] in ("carrier", "upper", "forearm") and s.module != "hands"}
        right = {n for n in names if n.startswith("right ")}
        shared = {n for n in old if n.startswith("right ")} & right
        for n in shared:                                        # what has the same name on both arms belongs to the new one, on its links and only once
            self.assertEqual(names.count(n), 1)
        self.assertFalse(any("fork" in n and "shoulder" in n for n in right), right)
        self.assertTrue({n for n in old if n.startswith("left ")} <= set(names))
        self.assertEqual(sum(n.endswith("forearm shell") for n in names), 2)

    def test_a_swapped_arm_or_wrist_is_drawn_anew_on_its_own_side_only(self):
        def keys(words):
            r = body.build(words)
            return {g: body.key(r, g) for g in body.groups(r)}
        both, click = keys(OURS), keys([*OURS, "wrists.right=30", "moves.wave_turn_deg=0"])
        changed = {g for g in both if both[g] != click.get(g)}
        self.assertTrue(changed and all(g.startswith("right") for g in changed), changed)
        spec = json.loads(json.dumps(geared.SPEC))
        self.assertIn("design/arms/arms.json", body.sources("right arm"))
        self.assertIn("engine/character/geared.py", body.sources("right arm"))
        self.assertNotIn("design/arms/arms.json", body.sources("torso") if "torso" in body.GROUPS else [])
        self.assertEqual(spec, geared.SPEC)

    def test_a_wrist_without_its_servo_weighs_less_and_draws_no_current(self):
        full, click = (size.load("articulate", words) for words in ([], ["wrists=30", "moves.wave_turn_deg=0"]))
        self.assertEqual((power.wrists(full), power.wrists(click)), (2, 0))
        runs = [dict(status="pass", label="x", trial="hello", case="nominal", amps=dict(mean=.2, busy=1., peak=2., surge=2.), states=dict(complete="pass"))]
        a, b = (power.needs(c, runs)["stalled_a"] for c in (full, click))
        self.assertAlmostEqual(a-b, 2*power.small_stall())
        self.assertGreater(power.small_stall(), .3)
        a, b = (body.build(w) for w in (OURS, [*OURS, "wrists=30", "moves.wave_turn_deg=0"]))
        self.assertIn("right_turn", [j.name for j in a.driven])
        self.assertNotIn("right_turn", [j.name for j in b.driven])
        self.assertFalse(any(s.name.endswith("wrist servo") for s in body.solids(b)))
        grams = lambda r: mass.table(r)["total_g"]
        self.assertGreater(grams(a)-grams(b), 5)

    def test_left_and_right_are_mirror_images(self):
        robot = body.build(OURS)
        rows = {s.name: s for s in body.solids(robot) if digits.carrier(s.link).split("_")[-1] in ("carrier", "upper", "forearm")}
        middle = lambda s: np.asarray(s.mesh[0]).min(0)+np.asarray(s.mesh[0]).max(0)
        for name, s in rows.items():
            if name.startswith("right "):
                t = rows[name.replace("right", "left", 1)]
                self.assertAlmostEqual(s.mass, t.mass, places=2, msg=name)
                if "spring" not in name:                        # the ends of a coil lie a little differently
                    self.assertLess(np.abs(middle(s)*(-1, 1, 1)-middle(t)).max(), .1, name)

    def test_the_controls_are_what_they_were(self):
        """Weights before the first geared arm was drawn. A change of the old bodies has to be meant."""
        for name, parts, grams in (("character", 55, 1101.), ("expressive", 77, 1131.)):
            robot = body.build([name])
            self.assertEqual(robot.dims["config"]["arms"], dict(right="fork", left="fork"))
            self.assertEqual(sum(s.kind == "designed" for s in body.solids(robot)), parts)
            self.assertAlmostEqual(mass.table(robot)["total_g"], grams, delta=.6)
            self.assertFalse(robot.dims["gears"] or robot.dims["springs"] or robot.dims["torque_limits"])


class Commands(unittest.TestCase):
    """The layer that a program talks to."""

    def arm(self, **k):
        a = ac.Arm("geared", "turn", hang=16, **k)
        a.wake(dict(front=0, side=16, elbow=10))
        return a

    def test_an_arm_says_what_it_can_do_and_refuses_the_rest(self):
        arms = ac.Arms(dict(right="geared", left="fork"), dict(right="turn", left="fixed"), hang=24)
        self.assertIn("present", arms.can("right"))
        self.assertNotIn("present", arms.can("left"))
        with self.assertRaisesRegex(ac.Fault, "wake"):
            arms.ask("right", "present")
        arms.wake("left", dict(front=0, side=23, elbow=10))
        with self.assertRaisesRegex(ac.Unsupported, "17"):      # the old arm meets the hips closer in
            ac.Arms(dict(right="geared", left="fork"), dict(right="turn", left="fixed"), hang=16)
        with self.assertRaisesRegex(ac.Unsupported, "wrist"):
            arms.ask("left", dict(turn=40))
        with self.assertRaisesRegex(ac.Unsupported, "elbow"):
            self.arm().ask(dict(elbow=140))
        with self.assertRaises(ac.Unsupported):
            ac.Arm("fork", "turn")
        for bad in (dict(knee=3), dict(elbow="up"), dict(elbow=math.nan)):
            with self.assertRaises(ValueError):
                self.arm().ask(bad)

    def test_nothing_jumps_whatever_is_asked_when(self):
        a, rng = self.arm(), np.random.default_rng(3)
        t, was = 0., {j: a.deg(j, 0.) for j in a.joints}
        for _ in range(40):
            a.ask({j: float(rng.uniform(*a.limits[j])) for j in a.joints if rng.random() < .7}, now=t, seconds=float(rng.uniform(.05, 1)))
            for _ in range(int(rng.integers(1, 40))):
                t += .01
                now = {j: a.deg(j, t) for j in a.joints}
                for j in a.joints:
                    self.assertLessEqual(abs(now[j]-was[j]), ac.DRIVE["fastest"][j]*.01*1.02+1e-6, j)
                    self.assertTrue(a.limits[j][0] <= now[j] <= a.limits[j][1])
                was = now

    def test_faults_stop_the_arm_until_somebody_has_looked(self):
        a = self.arm()
        a.ask(dict(elbow=100), now=0., seconds=1.)
        for i in range(200):
            t = i*.02
            why = a.feel(dict(front=0, side=16, elbow=max(10., 10-0*t) if t < .2 else 14.), t)
            if why:
                break
        self.assertIn("elbow", why)
        with self.assertRaisesRegex(ac.Fault, "clear"):
            a.ask("rest", now=t)
        self.assertLess(a.deg("elbow", t+1), 30)                # it backs off instead of pushing on
        a.clear()
        with self.assertRaisesRegex(ac.Fault, "wake"):
            a.ask("rest", now=t)
        with self.assertRaises(ac.BadZero):
            self.arm().wake(dict(front=0, side=140, elbow=10))

    def test_a_servo_that_runs_backward_on_any_stretch_of_a_scene_is_switched_off(self):
        scene, still = dict(elbow=[[0, 10], [1, 80], [1.5, 80], [2.5, 30], [3.5, 100]]), dict(front=0., side=16.)
        for begins, wrong_from in ((0., 10.), (1.5, 80.), (2.5, 30.), (9., None)):
            a, told = self.arm(), []
            a.follow(scene)
            for t in np.arange(0, 4, .02):
                want = a.deg("elbow", max(t-.04, 0))            # a sound servo comes 40 ms late
                told.append(want if t < begins else 2*wrong_from-want)
                if a.feel(dict(still, elbow=told[-1]), t):
                    break
            if wrong_from is None:
                self.assertIsNone(a.fault)
                continue
            self.assertRegex(a.fault, "wrong way")
            self.assertEqual(a.off, {"elbow"})
            self.assertIsNone(a.at(t)["elbow"].tell)
            self.assertLess(t-begins, .4)
            self.assertLess(abs(told[-1]-wrong_from), 12)

    def test_a_servo_that_runs_backward_in_small_steps_is_switched_off(self):
        for points in ([[.12*i, 10+3*i] for i in range(17)], [[.15*i, 10+3*((i+1)//2)] for i in range(33)]):     # one after the other, and with pauses
            a = self.arm()
            a.follow(dict(elbow=points))
            for t in np.arange(0, 7, .02):
                if a.feel(dict(front=0., side=16., elbow=20-a.deg("elbow", max(t-.04, 0))), t):
                    break
            self.assertRegex(a.fault, "wrong way")
            self.assertEqual(a.off, {"elbow"})

    def test_a_sound_servo_may_be_turned_round_in_full_swing(self):
        for late in (1, 2, 3):                                  # reports behind, of 20 ms each. In the simulation it is 35 ms at most
            for there, back in ((100, 10), (100, 40), (100, 101)):
                for cut in np.arange(.06, .6, .02):
                    a = self.arm()
                    a.ask(dict(elbow=there), 0.)
                    told, turned = [10.]*late, False
                    for t in np.arange(0, 2, .02):
                        if t >= cut and not turned:
                            a.ask(dict(elbow=back), t)
                            turned = True
                        told.append(a.deg("elbow", t))
                        self.assertIsNone(a.feel(dict(front=0., side=16., elbow=told[-1-late]), t), (late, there, back, cut))

    def test_the_wrist_gets_no_pulse_before_it_is_asked_and_turns_its_servo_by_less(self):
        for side, s in (("right", 1), ("left", -1)):
            a = self.arm(side=side)
            self.assertIsNone(a.at(1.)["turn"].tell)
            end = a.ask(dict(turn=90), now=1.)
            told = a.at(end)["turn"]
            self.assertAlmostEqual(told.servo_deg, s*90/geared.RATIO)
            self.assertAlmostEqual(told.tell, 1500+s*90/geared.RATIO*ac.STEP_US)
            self.assertTrue(ac.SERVO["pulse_us"][0] <= told.tell <= ac.SERVO["pulse_us"][1])
            self.assertAlmostEqual(a.report("elbow", a.at(end)["elbow"].tell), 10, delta=.1)

    def test_an_arm_points_at_its_target_or_says_that_it_cannot(self):
        draw = random.Random(3)
        for kind, wrist in (("geared", "turn"), ("fork", "fixed")):
            a = ac.Arm(kind, wrist, hang=16 if kind == "geared" else None)

            def beside(pose, target):
                palm, _, way = a.where(pose)
                to = np.subtract(target, palm)
                return math.degrees(math.acos(min(1., float(np.dot(way, to/np.linalg.norm(to))))))
            for _ in range(80):                                 # something that an allowed pose points at has to be found
                q = dict(front=draw.uniform(*a.limits["front"]), side=draw.uniform(*a.limits["side"]), elbow=15.)
                palm, _, way = a.where(q)
                target = np.add(palm, np.multiply(way, draw.uniform(150, 800)))
                self.assertLess(beside(a.point_at(target), target), .5, (kind, q))
            refused = 0
            for _ in range(80):                                 # and anything else is refused, never answered with another direction
                target = [draw.uniform(-600, 600) for _ in range(3)]
                try:
                    self.assertLess(beside(a.point_at(target), target), .5, (kind, target))
                except ac.Unsupported:
                    refused += 1
            self.assertTrue(10 < refused < 80, refused)
            for target in ((0, -300, 0), (0, 0, 0)):
                with self.assertRaises(ac.Unsupported):
                    a.point_at(target)

    def test_a_calibrated_arm_uses_its_own_zero(self):
        a = self.arm(calibration=ac.Calibration(zero=dict(front=2048, side=2100, elbow=2048), turned=("elbow",), wrist_us=1520))
        b = self.arm()
        self.assertEqual(a.at(0)["side"].tell-b.at(0)["side"].tell, 52)
        self.assertEqual(a.at(0)["elbow"].tell-2048, 2048-b.at(0)["elbow"].tell)
        self.assertLess(a.limits["turn"][1], 90)
        with self.assertRaises(ValueError):
            ac.Calibration(wrist_us=1600)

    def test_no_zero_that_is_accepted_sends_a_servo_beyond_its_counts(self):
        refused = 0
        for kind, side, turned_too, j in itertools.product(("fork", "geared"), ("right", "left"), (False, True), ("front", "side", "elbow")):
            for zero in range(1024, 3073, 64):
                c = ac.Calibration(zero={**ac.Calibration().zero, j: zero}, turned=(j,)*turned_too)
                try:
                    a = ac.Arm(kind, side=side, calibration=c)
                except ValueError as e:
                    refused += 1
                    low, high = map(int, re.search(r"between (\d+) and (\d+)", str(e)).groups())
                    self.assertFalse(low <= zero <= high, e)
                    ac.Arm(kind, side=side, calibration=dataclasses.replace(c, zero={**c.zero, j: min(max(zero, low), high)}))      # the way out that it names works
                    continue
                for end in a.limits[j]:
                    a.awake, a.plan[j] = True, [(-math.inf, -math.inf, end, end)]
                    self.assertTrue(0 <= a.at(0.)[j].tell < ac.COUNTS, (kind, side, j, zero, end))
        self.assertGreater(refused, 0)
        for j, zero in (("side", 3072), ("elbow", 1024), ("front", 3072)):
            with self.assertRaisesRegex(ValueError, "another tooth"):
                self.arm(calibration=ac.Calibration(zero={**ac.Calibration().zero, j: zero}))


class Rod(unittest.TestCase):
    """A loose rod in a hand whose wrist turns. It must be able to fall, or holding it proves nothing."""

    def test_a_rod_stays_while_the_wrist_turns_and_a_ball_does_not(self):
        rod, ball = (arm_bench.carry(n)[1] for n in ("rod", "ball"))
        self.assertTrue(rod["kept"], rod)
        self.assertAlmostEqual(rod["lift"], 1., delta=.1)
        self.assertFalse(ball["kept"], ball)

    def test_without_weight_or_without_friction_nothing_counts_as_held(self):
        real = arm_bench.model
        with mock.patch.object(arm_bench, "model", lambda *a, **k: re.sub(r'gravity="[^"]*"', 'gravity="0 0 0"', real(*a, **k))):
            self.assertFalse(arm_bench.carry("rod")[1]["kept"])
        self.assertFalse(arm_bench.carry("rod", friction=.02)[1]["kept"])

    def test_a_rod_that_is_glued_to_the_hand_does_not_count(self):
        real = arm_bench.model

        def glued(*a, **k):
            return real(*a, **k).replace("<equality>", '<equality><weld body1="right_hand" body2="prop"/>', 1)
        with mock.patch.object(arm_bench, "model", glued):
            r = arm_bench.carry("rod", friction=.02)[1]
        self.assertFalse(r["kept"], r)                          # no finger has to carry it any more

    def test_the_hand_opens_and_points_while_the_wrist_turns(self):
        r = arm_bench.gesture()[1]
        self.assertTrue(r["ok"], r)

    def test_a_blocked_a_reversed_and_a_silent_servo_are_noticed(self):
        for kind in ("blocked elbow", "servo runs backward", "elbow falls silent", "blocked wrist"):
            with self.subTest(kind):
                b, r = arm_bench.bad(kind, keep=True)
                self.assertTrue(r["noticed"] and r["refuses_until_cleared"], r)
                self.assertLess(r["after_s"], 1.)
                off = {b.at[j] for j in b.arm.off}              # what is switched off turns freely, the others still brake
                self.assertEqual(len(off), kind in ("servo runs backward", "blocked wrist"))
                self.assertEqual({i for i, v in enumerate(b.p.m.dof_damping[b.p.rv]) if v == 0}, off)
                self.assertEqual((r["knock_deg_s"] > 100, r["knock_when_off"]), (kind != "elbow falls silent", False), r)
                limit = ac.DRIVE["torque_mNm"]["turn" if "wrist" in kind else "elbow"]
                self.assertLess(r["push_mNm"], limit*1.25, r)   # its friction comes on top of the limit
                if kind.startswith("blocked"):
                    self.assertGreater(r["push_mNm"], limit*.8, r)

    def test_a_simulated_arm_may_make_its_longest_move_at_full_speed(self):
        for j in ("front", "side", "elbow"):
            with self.subTest(j):
                b = arm_bench.Joints(arm_bench.OURS)
                low, high = b.arm.limits[j]
                b.begin({**b.arm.pose("rest"), j: low})
                b.arm.ask({j: high}, b.p.d.time)
                behind = []
                b.run(1.5, listen=True, each=lambda b, t: behind.append(abs(b.arm.deg(j, t)-math.degrees(b.p.d.qpos[b.p.lq[b.at[j]]]))))
                self.assertIsNone(b.fault)
                self.assertLess(max(behind), 8.)                # any faster, and the motor cannot follow with its torque limit

    def test_the_torque_limit_that_is_sent_holds_in_every_simulation(self):
        b, g = arm_bench.Joints(arm_bench.OURS), arm_bench.Grip({j: ac.POSES["present"][j] for j in ac.JOINTS}, arm_bench.PROPS["rod"])
        whole = pl.Plant(*arm_bench.ready(arm_bench.OURS))
        for j in ("front", "side", "elbow"):
            for side in ("left", "right"):
                sent = b.arm.at(0.)[j].limit/1000
                k = whole.names.index(f"{side}_{j}")
                self.assertAlmostEqual(whole.cap[k], sent)
                d = whole.d.qpos[whole.rq].copy()
                d[k] += 1.
                self.assertAlmostEqual(whole.advance(d)[1][k], sent, places=3)
            k = g.names.index(f"right_{j}")
            g.arm.plan[j] = [(-math.inf, -math.inf, 0., g.arm.limits[j][1 if g.start[f"right_{j}"] < 50 else 0])]
        g.go(.02)
        for j in ("front", "side", "elbow"):
            k = g.names.index(f"right_{j}")
            self.assertAlmostEqual(abs(g.d.ctrl[k])/g.electric[k]/g.volts, b.arm.at(0.)[j].limit/1000, places=3, msg=j)
        self.assertEqual({float(whole.cap[k]) for k, n in enumerate(whole.names) if n.split("_")[-1] not in ("front", "side", "elbow")}, {1.})

    def test_a_simulated_arm_may_be_turned_round_in_full_swing(self):
        for j, there, back, cut in (("elbow", 100, 10, .3), ("front", 100, -20, .4), ("side", 90, 20, .3)):
            with self.subTest(j):
                b = arm_bench.Joints(arm_bench.OURS)
                b.begin({**b.arm.pose("rest"), j: 20})
                b.arm.ask({j: there}, b.p.d.time)
                b.run(cut, listen=True)
                b.arm.ask({j: back}, b.p.d.time)
                b.run(1., listen=True)
                self.assertIsNone(b.fault)
                self.assertAlmostEqual(math.degrees(b.p.d.qpos[b.p.lq[b.at[j]]]), back, delta=4)

    def test_a_grip_that_blows_up_says_nothing(self):
        g = arm_bench.Grip({j: ac.POSES["present"][j] for j in ac.JOINTS}, arm_bench.PROPS["rod"])
        g.go(.02)
        g.d.qvel[:] = 1e9                                       # left to itself, MuJoCo starts again from the beginning and all numbers look fine
        pl.mujoco.set_mju_user_warning(lambda text: None)
        try:
            with self.assertRaisesRegex(ValueError, "broke off"):
                g.go(.02)
        finally:
            pl.mujoco.set_mju_user_warning(None)


class Results(unittest.TestCase):
    """What is written down has to be what comes out, with the failures in it."""

    def test_the_study_in_the_repository_is_what_the_files_give(self):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            arm_study.main([])
        self.assertIn("still fits", out.getvalue())

    def test_the_readme_says_what_the_results_say_and_keeps_the_held_out_gesture(self):
        with contextlib.redirect_stdout(io.StringIO()):
            arm_report.main([])
        kept = json.loads(arm_report.KEPT.read_text(encoding="utf-8"))
        self.assertEqual({(*r["config"], r["scene"]) for r in kept["held_out"]}, {("character", "beckon"), ("expressive", "beckon"), ("articulate", "beckon"), ("articulate", "legs=stand", "beckon")})
        for r in kept["scenes"]+kept["held_out"]:
            self.assertEqual(r["ok"], all(v is True for v in r["gates"].values()), r["scene"])
        self.assertTrue(any(not r["ok"] for r in kept["joints"] if "ok" in r))        # the things that fall are still in it
        text = arm_report.READ.read_text(encoding="utf-8")
        self.assertNotEqual(arm_report.filled(text, dict(arm_report.tables(kept), held="| nothing |")), text)

    def test_a_scene_that_breaks_off_is_no_result(self):
        real = arm_scenes.trials.run

        def short(*a, **k):
            rec = real(*a, **k)
            return dict(rec, **{k: v[:-40] for k, v in rec.items() if isinstance(v, np.ndarray) and len(v) == len(rec["time"])})
        with mock.patch.object(arm_scenes.trials, "run", short), self.assertRaisesRegex(ValueError, "says nothing"):
            arm_scenes.play(STAND, "rest")

    def test_the_new_arm_presents_its_palm_and_the_old_one_cannot(self):
        ours, old = arm_scenes.play(STAND, "present"), arm_scenes.play(["expressive", "legs=stand"], "present")
        self.assertTrue(ours["ok"], ours["gates"])
        self.assertFalse(old["ok"])
        self.assertGreater(old["numbers"]["palm_turn_deg"], 60)


class Exports(unittest.TestCase):
    """Files of a bust with one new and one old arm. Each planted fault has to be named."""

    @classmethod
    def setUpClass(cls):
        cls.folder = Path(cls.enterClassContext(tempfile.TemporaryDirectory()))
        cls.robot = robot = body.build([*ONE, "legs=stand", "without=bow,ears,hair"])
        rows, table = body.solids(robot), mass.table(robot)
        with mock.patch.object(files, "thickness", lambda m: (np.full(9, 2.), None)):           # slow, and Prints looks at it
            made = files.prints(rows, cls.folder/"print", SimpleNamespace(map=lambda f, todo, chunksize: map(f, todo)))
        cls.sim = files.simulators(robot, table, rows, cls.folder/"sim")
        record = dict(config=robot.dims["config"], mass_g=round(table["total_g"], 1), prints=made, shopping=files.lists(rows, cls.folder), sim=cls.sim)
        (cls.folder/"files.json").write_text(json.dumps(record, default=float), encoding="utf-8")
        parts, _ = show.geometry(robot, rows)
        joints = [dict(name=j.name, limits=list(map(float, j.limits))) for j in robot.joints if not j.fixed and not j.follows]
        gears = [dict(name=j.name, limits=list(map(float, j.limits)), follows=j.follows[0], ratio=j.follows[1]) for j in robot.joints if j.follows]
        cls.page = dict(name="character", parts=parts, joints=joints, gears=gears, hands=show.hands(robot))
        (cls.folder/"Character.html").write_text("const D="+json.dumps(cls.page, separators=(",", ":"), default=float)+";", encoding="utf-8")

    def test_files_and_page_agree_and_every_planted_fault_is_named(self):
        faults = lambda: agree.compare(self.folder, cad_file=False)
        self.assertEqual(faults(), [])
        line = lambda name, start: next(v+"\n" for v in (self.folder/name).read_text(encoding="utf-8").splitlines() if v.startswith(start))
        old = json.loads(json.dumps(self.page, default=float))
        gear, lost, side = (json.loads(json.dumps(old)) for _ in range(3))
        gear["gears"][-1]["ratio"] = 1.
        del lost["gears"][0]
        next(p for p in side["parts"] if p["name"] == "right index inner half")["link"] = "right_forearm"
        buy = next(v for v in (self.folder/"shopping.csv").read_text(encoding="utf-8").splitlines() if "small servo for a wrist" in v)
        page = lambda d: "const D="+json.dumps(d, separators=(",", ":"))+";"
        for name, was, new, said in (("shopping.csv", buy, buy.replace("1,", "2,", 1), "wrists with a servo"), ("parts.csv", line("parts.csv", "right wrist servo,"), "", "wrists with a servo"),
                                     ("sim/Kibi.urdf", '<joint name="right_turn" type="revolute">', '<joint name="right_turn" type="fixed">', "right_turn"),
                                     ("Character.html", None, page(gear), "right_wristgear follows"), ("Character.html", None, page(lost), f"{old['gears'][0]['name']} is in the drawing"), ("Character.html", None, page(side), "right index inner half")):
            path = self.folder/name
            text = path.read_text(encoding="utf-8")
            with self.subTest(name, said=said):
                if was is not None:
                    self.assertIn(was, text)
                try:
                    path.write_text(new if was is None else text.replace(was, new, 1), encoding="utf-8")
                    try:
                        found = faults()
                    except Exception as e:                      # a model that cannot even be loaded is noticed too
                        found = [str(e)]
                    self.assertTrue(any(said in w for w in found), found[:5])
                finally:
                    path.write_text(text, encoding="utf-8")

    def test_the_exported_wrist_turns_the_fingers_and_their_weight(self):
        self.assertTrue(self.sim["ok"], self.sim)
        m = files.mujoco.MjModel.from_xml_path(str(self.folder/"sim"/"Kibi.xml"))
        d = files.mujoco.MjData(m)
        above = lambda name: [m.body(int(m.body(name).parentid[0])).name]+(above(m.body(int(m.body(name).parentid[0])).name) if m.body(name).parentid[0] else [])
        for k in ("index1", "fingers1", "thumb", "spool"):
            self.assertIn("right_hand", above(f"right_{k}"))
        self.assertAlmostEqual(float(m.body("right_hand").mass[0])*1e3, mass.table(self.robot)["links"]["right_hand"]["mass_g"], delta=.05)
        files.mujoco.mj_resetDataKeyframe(m, d, 0)
        files.mujoco.mj_forward(m, d)
        a = d.body("right_index1").xpos.copy(), d.body("right_forearm").xpos.copy()
        d.joint("right_turn").qpos[0] = math.radians(90)
        files.mujoco.mj_forward(m, d)
        self.assertGreater(np.linalg.norm(d.body("right_index1").xpos-a[0]), .003)
        self.assertLess(np.linalg.norm(d.body("right_forearm").xpos-a[1]), 1e-9)
        self.assertEqual({m.actuator(i).name for i in range(m.nu)} >= {"right_turn"} or any("right_turn" in m.actuator(i).name for i in range(m.nu)), True)


class Prints(unittest.TestCase):
    """Every printed part of the arm, and the small ones that come first."""

    def test_every_part_of_an_arm_prints(self):
        jobs = {}
        for wrist in ("turn", "30"):
            robot = body.build([*OURS, *([f"wrists={wrist}", "moves.wave_turn_deg=0"] if wrist != "turn" else [])])
            for r in body.solids(robot):
                if r.kind == "designed" and r.module in ("arm frame", "arm shells") and digits.carrier(r.link).startswith("right_"):
                    jobs[wrist, r.name] = (r.name, r.module, r.material or "shell", r.colour, r.note, *r.mesh)
        self.assertGreaterEqual(sum(k == "turn" for k, _ in jobs), 12)
        with tempfile.TemporaryDirectory() as d:
            for m in {j[1] for j in jobs.values()}:
                (Path(d)/m.replace(" ", "-")).mkdir()
            for (kind, name), job in jobs.items():
                with self.subTest(kind, part=name):
                    r = files.print_one((*job, d))
                    self.assertTrue(r["ok"], (r["checks"], r["thin_share"]))

    def test_the_first_parts_fit_together_and_have_the_teeth_of_the_real_ones(self):
        with contextlib.redirect_stdout(io.StringIO()), tempfile.TemporaryDirectory() as d:
            try:
                arm_first.main(["--out", d])
            except SystemExit as e:
                self.assertIn(e.code, (0, None))
            self.assertGreaterEqual(len(list(Path(d).rglob("*.stl"))), 6)
        self.assertEqual(arm_first.clashes(arm_first.built()), [])


if __name__ == "__main__":
    unittest.main()
