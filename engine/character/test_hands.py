"""Kibi's hands: does the drawing, the sums, the bench, the command layer and every file mean the same hand, and are planted faults noticed?"""
import contextlib
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import re
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import cadquery as cq
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import agree
import body
import digits
import files
import fitting
import hand_bench as bench
import hand_command as hc
import hand_first
import hands
import kit
import layout
import mechanism
import recipe
import show
import tendons
import audit
import bench as whole
import blocks
import mass
import power
import robot as rb

size = blocks.size
FACE = hands.I
MIXED = ["character", "hands.right=one", "hands.left=relaxed"]


def right(rows, module="hands"):
    return [r for r in rows if r.module == module and digits.carrier(r.link) == "right_forearm"]


class Interface(unittest.TestCase):
    """Every hand plugs into the socket that the first drawing already has."""

    def test_the_written_socket_is_the_drawn_one_and_a_shifted_one_is_noticed(self):
        robot = body.build(["character"])
        frame = next(r.shape for r in body.solids(robot) if r.name == "right forearm")
        top = robot.dims["tip"][1][2]-FACE["palm_z"]

        def wrong(i):
            """What of the numbers in hands.json does not fit the drawn forearm."""
            s, h = i["socket"]/2, top
            peg = kit.at(kit.box((-s+.02, -s+.02, .02), (s-.02, s-.02, i["socket_deep"]-.02)), 0, 0, h)
            block = kit.at(kit.box((-i["socket_block"]+.01, -s+.01, .01), (-s-.01, s-.01, 2.)), 0, 0, h)
            screw = kit.at(kit.cyl("x", .9, -i["socket_block"]-1, -s, (0, i["screw_z"])), 0, 0, h)
            return [n for n, v in (("room for the peg", frame.intersect(peg).Volume()), ("wall beside it", block.Volume()-frame.intersect(block).Volume()), ("hole for the screw", frame.intersect(screw).Volume())) if v > .05]
        self.assertEqual(wrong(FACE), [])
        self.assertAlmostEqual(-top, 36.04, places=2)
        for change, said in ((dict(socket=8.8), "room for the peg"), (dict(screw_z=6.5), "hole for the screw"), (dict(socket_deep=14.), "room for the peg"), (dict(socket_block=7.6), "wall beside it")):
            with self.subTest(change):
                self.assertIn(said, wrong({**FACE, **change}))

    def test_every_hand_holds_its_palm_where_the_moves_think_it_is(self):
        """Palms 150 mm apart are for nothing if a new hand has its palm somewhere else."""
        def palm(kind):
            """The palm at the height where the moves put it, without the thumb: its middle from front to back, and where its front and its back are."""
            robot = body.build(["character", f"hands={kind}"])
            tip = robot.dims["tip"][1]
            rows = [r for r in body.solids(robot) if r.link == "right_forearm" and r.module == "hands" and r.kind == "designed"]
            slab = kit.box((-30, -13.5, tip[2]-1), (30, 7, tip[2]+1))
            cut = [r.shape.intersect(slab).BoundingBox() for r in rows if r.name in ("right hand", "right hand palm", "right hand back", "right palm skin") and r.shape.intersect(slab).Volume() > .1]
            return tip, min(b.xmin for b in cut), max(b.xmax for b in cut), min(b.ymin for b in cut)
        for kind in hands.KINDS:
            tip, front, back, edge = palm(kind)
            with self.subTest(kind):
                self.assertAlmostEqual(tip[2], -55, places=6)
                self.assertLess(front, tip[0]-6)                # the palm looks towards the body, and the point that the moves lead lies between palm and back
                self.assertGreater(back, tip[0]+2)
                self.assertLess(edge, tip[1]-9)

    def test_what_plugs_in_has_play_a_screw_that_bites_and_room_for_the_screwdriver(self):
        robot = body.build(["character", "hands=one"])
        rows = {r.name: r for r in body.solids(robot) if r.link == "right_forearm"}
        peg, socket = FACE["peg"], FACE["socket"]
        for off in (-.15, 0., .15):                             # both sides of a print that is this much too thick or too thin
            self.assertGreaterEqual(round(socket-peg-off, 6), .15)
        screw, palm, shell = rows["right hand screw"].shape, rows["right hand palm"].shape, rows["right forearm shell"].shape
        x, z = -FACE["socket_block"], robot.dims["tip"][1][2]-FACE["palm_z"]+FACE["screw_z"]
        thread = kit.cyl("x", 1., x, x+8, (0, z))               # the screw is drawn with the size of its core. An M2 thread is this wide
        self.assertGreater(thread.intersect(palm).Volume(), .8*math.pi*(1-FACE["screw_pilot"]**2)*5)          # it bites along 5 mm
        self.assertLess(screw.intersect(palm).Volume(), .01)
        driver = kit.cyl("x", 1.9, x-30, x-1.5, (0, z))
        for name, r in rows.items():
            self.assertLess(r.shape.intersect(driver).Volume(), .01, f"{name} is in the way of the screwdriver")
        mitten = next(r.shape for r in body.solids(body.build(["character"])) if r.name == "right forearm shell")
        self.assertGreater(mitten.intersect(driver).Volume(), 1)          # the shell of the first drawing has no hole there


class Sides(unittest.TestCase):
    """The left hand is the mirror image of the right one, also when it moves."""

    def turned(self, robot, turn):
        """Middle of every finger link of both hands in the frame of its forearm."""
        robot = body.hands_at(robot, turn)
        frames, out = rb.frames(robot, rb.complete(robot, rb.rest(robot))), {}
        for r in body.solids(robot):
            side, _, piece = r.link.rpartition("_")
            if piece in digits.LINKS and r.kind == "designed":
                (R, p), (F, o) = frames[r.link], frames[f"{side}_forearm"]
                m = np.asarray(r.mesh[0])@np.asarray(R).T+p
                q = (m-o)@np.asarray(F)
                out[r.name] = q.mean(0)
        return out

    def test_a_left_hand_opens_to_the_same_side_as_a_right_one_and_a_wrong_sign_is_noticed(self):
        def apart(robot, turn):
            q = self.turned(robot, turn)
            return max(float(np.linalg.norm(q[n.replace("right ", "left ")]-v*(-1, 1, 1))) for n, v in q.items() if n.startswith("right "))
        robot = body.build(["character", "hands=one"])
        for turn in (digits.CLOSED, digits.OPEN, digits.POINT):
            self.assertLess(apart(robot, turn), .02)
        with mock.patch.object(digits, "mirrored", lambda at, axis: ((-at[0], at[1], at[2]), axis)):
            self.assertGreater(apart(body.build(["character", "hands=one"]), digits.CLOSED), 5)

    def test_both_thumbs_are_in_front_and_both_palms_look_at_the_body(self):
        robot = body.build(["character", "hands=one"])
        q = self.turned(robot, digits.OPEN)
        for side, s in (("right", 1), ("left", -1)):
            self.assertGreater(q[f"{side} thumb"][1], 12)
            pads = q[f"{side} index pad"]
            self.assertLess(s*pads[0], s*q[f"{side} index outer half"][0]-1)               # the soft side towards the body
            closed = self.turned(robot, digits.CLOSED)
            self.assertLess(s*closed[f"{side} index outer half"][0], s*q[f"{side} index outer half"][0]-5)                     # and there they close

    def test_the_servo_of_a_left_hand_is_told_the_mirrored_angle(self):
        a, b = hc.Hand("one", "right"), hc.Hand("one", "left")
        for h in (a, b):
            h.ask("open")
        self.assertAlmostEqual(a.at(9).pulse_us-1500, 1500-b.at(9).pulse_us)
        self.assertGreater(a.at(9).pulse_us, 1500)


class Choice(unittest.TestCase):
    """What a configuration may ask for, and what goes along with it."""

    def test_what_no_hand_can_be_is_refused_in_words(self):
        for changes, said in ((["hands=claw"], "the right hand can be mitten, one"), (["hands.left=claw"], "the left hand can be"), (["hands.middle=one"], "hands.right and hands.left"), (["hands=[1]"], "hands")):
            with self.subTest(changes), self.assertRaisesRegex(ValueError, re.escape(said)):
                size.load("character", changes)
        for name in ("six", "bust"):
            with self.subTest(name), self.assertRaisesRegex(ValueError, "only a drawn body has hands to choose from"):
                size.load(name, ["hands=one"])
        self.assertEqual(size.load("character", ["legs=stand", "hands=one"])["hands"], dict(right="one", left="one"))         # the drawn bust takes every hand

    def test_a_hand_that_is_left_out_weighs_nothing_turns_nothing_and_draws_no_current(self):
        whole, bare = body.build(["character", "hands=one"]), body.build(["character", "hands=one", "without=hands"])
        plain = body.build(["character", "without=hands"])
        self.assertFalse([r.name for r in body.solids(bare) if r.module == "hands"])
        self.assertEqual({j.name for j in bare.joints}, {j.name for j in plain.joints})
        self.assertEqual(mass.table(bare)["links"], mass.table(plain)["links"])
        c = lambda robot: robot.dims["config"]
        self.assertEqual([power.hands(c(r))[0] for r in (whole, bare, plain)], [2, 0, 0])
        lines = lambda robot: [n for n, *_ in power.loads(c(robot)) if "in the hands" in n]
        self.assertEqual([len(lines(r)) for r in (whole, bare)], [1, 0])
        gone = lambda robot: [side for side in ("right", "left") if any(j.name == f"{side}_spool" for j in robot.joints)]
        self.assertEqual([gone(whole), gone(bare)], [["right", "left"], []])

    def test_a_lost_hand_servo_or_its_current_is_noticed(self):
        robot = body.build(["character", "hands=one"])
        rows = rb.solids(robot) if hasattr(rb, "solids") else body.solids(robot)
        self.assertTrue(audit.pieces(robot, rows)["ok"])
        lost = [r for r in rows if r.name != "right hand servo"]
        self.assertFalse(audit.pieces(robot, lost)["ok"])
        with mock.patch.object(power, "hands", lambda c: (0, {})):                             # as if nobody had counted what they draw
            self.assertFalse(audit.pieces(robot, rows)["ok"])

    def test_each_hand_carries_its_own_weight_on_its_own_forearm(self):
        a, b, plain = (mass.table(body.build(c))["links"] for c in (["character", "hands=one"], MIXED, ["character"]))
        own = lambda t, side: sum(v["mass_g"] for n, v in t.items() if digits.carrier(n) == f"{side}_forearm")
        self.assertAlmostEqual(own(a, "right"), own(b, "right"), places=6)
        self.assertGreater(own(a, "right")-own(plain, "right"), 10)
        self.assertLessEqual(own(a, "right")-own(plain, "right"), mechanism.RULES["gates"]["added_mass_g"]["max"])
        self.assertGreater(own(a, "left")-own(b, "left"), 10)
        for n in plain:
            if "forearm" not in n:
                self.assertEqual(a[n], plain[n], n)
        for n in ("one", "relaxed"):                            # mirrored: the same weight, and its middle on the other side
            t = mass.table(body.build(["character", f"hands={n}"]))["links"]
            for link in t:
                if link.startswith("right_") and digits.carrier(link) == "right_forearm":
                    l = t[link.replace("right_", "left_")]
                    self.assertAlmostEqual(t[link]["mass_g"], l["mass_g"], places=3)
                    self.assertLess(np.abs(np.array(t[link]["centre_mm"])*(-1, 1, 1)-l["centre_mm"]).max(), .02, link)


class History(unittest.TestCase):
    """No hand from an earlier drawing."""

    def test_a_swapped_hand_is_drawn_anew_on_its_own_side_only(self):
        a, b, c = (body.build(["character", *w]) for w in (["hands.right=one"], ["hands.right=open"], ["hands.right=one", "hands.left=open"]))
        self.assertEqual({g for g in body.groups(a) if body.key(a, g) != body.key(b, g)}, {"right hand"})
        self.assertEqual({g for g in body.groups(a) if body.key(a, g) != body.key(c, g)}, set())
        self.assertEqual(set(body.groups(c))-set(body.groups(a)), {"left hand"})
        self.assertNotEqual(body.key(c, "left hand"), body.key(body.build(["character", "hands=open"]), "right hand"))
        names = lambda robot: {r.name for r in body.solids(robot) if r.module == "hands"}
        for first in (a, b, a, c, a):                           # back and forth
            self.assertEqual("right hand servo" in names(first), first is not b)
        self.assertIn("left hand screw", names(a))              # the other one is still a mitten
        self.assertNotIn("left hand servo", names(c))

    def test_the_name_of_a_drawn_hand_holds_its_numbers_and_its_code(self):
        robot = body.build(MIXED)
        for g in ("right hand", "left hand"):
            before, about = body.key(robot, g), json.loads(body.made_from(robot, g))
            self.assertIn("design/hands/hands.json", about["files"])
            self.assertIn("engine/character/hands.py", about["files"])
            for f in about["files"]:
                with self.subTest(g, file=f), mock.patch.object(recipe, "digests", lambda files: {**about["files"], f: "edited"}):
                    self.assertNotEqual(body.key(robot, g), before)
        self.assertNotIn("design/hands/hands.json", json.loads(body.made_from(robot, "arm"))["files"])

    def test_the_same_hand_comes_out_the_same_from_an_empty_cache(self):
        robot = body.build(MIXED)
        rows = lambda cache: [(row["name"], row["mass"], *(m.tobytes() for m in mesh)) for _, _, row, mesh in body.saved(robot, cache)]
        with mock.patch.object(body, "groups", lambda r: ["left hand"]), tempfile.TemporaryDirectory() as d, ThreadPoolExecutor(2) as crew:
            one, two = crew.map(rows, (Path(d)/"a", Path(d)/"b"))
        self.assertEqual(one, two)
        self.assertGreater(len(one), 1)


class Sums(unittest.TestCase):
    """The force calculation against arithmetic that knows nothing of it."""

    def test_the_wire_keeps_its_length_and_the_strings_only_pull(self):
        h, f = mechanism.Hand(), digits.F
        for q in np.linspace(0, h.close, 40):
            p = float(h.outer(q))
            turn = lambda v, a: np.array([v[0]*math.cos(a)+v[1]*math.sin(a), -v[0]*math.sin(a)+v[1]*math.cos(a)])
            end = turn((0, -f["inner"]), q)+turn(h.wire_tip, q+p)
            self.assertLess(abs(float(np.linalg.norm(end-h.wire_palm))-h.wire_long), 1e-4)
        t = np.radians(np.linspace(digits.CLOSED, digits.OPEN, 111))
        self.assertTrue((np.diff(h.string_index(t)) > 0).all())
        self.assertTrue((np.diff(h.string_drum(t)) >= 0).all())
        self.assertTrue((h.string_drum(np.radians([digits.POINT, 0])) == 0).all())
        for m in (-1, 0, 1):
            self.assertTrue((h.servo_torque(t, m) >= 0).all())

    def test_the_servo_does_the_work_that_the_springs_store(self):
        """Without friction, torque times angle over the whole way is the energy that went into the springs. A wrong lever arm anywhere breaks this."""
        h = mechanism.Hand()
        for end in (digits.OPEN, digits.POINT):
            t = np.radians(np.linspace(0, end, 4001))
            work = abs(float(np.trapezoid(h.servo_torque(t, 0)*np.sign(end), t)))
            q = h.pose(t[-1])
            fall = lambda digit: abs(float(np.trapezoid(h.closing(np.linspace(float(q[digit]), h.close, 4001), digit), np.linspace(float(q[digit]), h.close, 4001))))
            swing = np.linspace(0, float(q["thumb"]), 4001)
            stored = fall("index")+fall("group")+float(np.trapezoid(h.thumb_torque(swing), swing))
            self.assertLess(abs(work/stored-1), .03, end)

    def test_the_grip_never_gets_stronger_than_the_springs(self):
        for c in mechanism.corners():
            h = mechanism.Hand(**c)
            self.assertLess(max(h.touch(q) for q in np.linspace(.01, h.close, 8)), mechanism.RULES["gates"]["touch_force_n"]["max"]/2)

    def test_the_study_in_the_repository_is_what_the_files_give(self):
        """Its sums only. The sizes and weights come from the drawing, and hand_study.py compares all of it."""
        import hand_study
        book, found = hand_study.BOOK["candidates"], json.loads(hand_study.OUT.read_text(encoding="utf-8"))["candidates"]
        self.assertEqual(set(found), set(book))
        self.assertIn(hand_study.table(json.loads(hand_study.OUT.read_text(encoding="utf-8"))).strip(), hand_study.READ.read_text(encoding="utf-8"))
        h = mechanism.Hand()
        self.assertAlmostEqual(found["one"]["numbers"]["hold_share"], h.share(), places=3)


class Bench(unittest.TestCase):
    """The simulated hand, and what must not count as a grip."""

    @classmethod
    def setUpClass(cls):
        cls.links = bench.table()

    def test_simulator_and_sums_agree_on_angles_and_torque(self):
        _, r = bench.second_look(self.links)
        self.assertTrue(r["ok"], r)
        longer = {**mechanism.DATA, "spool": {**mechanism.DATA["spool"], "crank": 4.8}}           # as if the drawing had one crank and the sums another
        with mock.patch.object(tendons, "Hand", lambda **k: mechanism.Hand(longer, **k)):
            _, r = bench.second_look(self.links)
        self.assertFalse(r["ok"], r)

    def test_every_gesture_is_reached_and_a_lost_string_wire_or_stop_is_noticed(self):
        _, r = bench.gestures(self.links)
        self.assertTrue(r["ok"], r)
        for lost in ("index string", "group string", "thumb string", "index wire", "index spring"):
            with self.subTest(lost):
                _, r = bench.gestures(self.links, rig=tendons.Rig(broken=(lost,)))
                self.assertFalse(r["ok"], r)
        for weak in (0., .1):                                   # a servo that stalls has fingers just where its hub is, but the hub is not where it was asked to be
            with self.subTest(weak):
                _, r = bench.gestures(self.links, rig=tendons.Rig(servo_torque=weak))
                self.assertFalse(r["ok"], r)
        real = tendons.Rig.joint                                # without its stop the drum does not follow the hub, so the three fingers stay shut
        with mock.patch.object(tendons.Rig, "joint", lambda rig, name, *a: re.sub(' range="[^"]*"', "", real(rig, name, *a)) if name == "drum" else real(rig, name, *a)):
            self.assertFalse(bench.gestures(self.links)[1]["ok"])

    def test_a_rod_is_lifted_carried_and_put_back(self):
        b, r = bench.grasp(self.links, bench.PROPS["rod"])
        self.assertTrue(r["ok"], r)
        self.assertGreaterEqual(r["lift"]["seconds"], 3)
        self.assertEqual(b.m.body("prop").jntnum[0], 1)         # a free body from start to end, tied to nothing
        self.assertEqual(int(b.m.jnt_type[b.m.body("prop").jntadr[0]]), int(bench.mujoco.mjtJoint.mjJNT_FREE))
        self.assertFalse([b.m.eq_obj1id[i] for i in range(b.m.neq) if b.prop in (b.m.eq_obj1id[i], b.m.eq_obj2id[i])])
        high = max(p["prop"][2]+p["carriage"][2] for p in b.rows)-min(p["prop"][2]+p["carriage"][2] for p in b.rows)
        self.assertGreater(high, 35)

    def test_a_prop_that_is_glued_in_place_does_not_count_as_held(self):
        glued = lambda real: lambda *a, **k: real(*a, **k).replace("<equality>", '<equality><weld body1="carriage" body2="prop"/>')
        with mock.patch.object(bench, "model", glued(bench.model)):
            b = bench.Bench(self.links, prop=bench.PROPS["rod"], spot=(-15, 0, -40), servo_on=True)
            b.pose(digits.OPEN)
            b.run(3.2, lambda t: digits.OPEN)
        r = bench.held(b.rows, b.rows[0])
        self.assertLess(r["slip_mm"], .5)                       # it stays where it is, so distance alone would have called this a grip
        self.assertEqual(r["contacts"], 0)
        self.assertFalse(r["ok"])

    def test_a_prop_that_a_support_carries_or_a_trace_that_ends_early_does_not_count(self):
        b, r = bench.retain(self.links, bench.PROPS["rod"], "hanging")
        self.assertTrue(r["ok"], r)
        rows = b.rows[-420:]
        self.assertTrue(bench.held(rows, rows[0])["ok"])
        self.assertFalse(bench.held(rows[:200], rows[0])["ok"])
        carried = [{**v, "push": {**v["push"], "support 0": .1}} for v in rows]
        self.assertFalse(bench.held(carried, rows[0])["ok"])
        lone = [{**v, "push": {n: f for n, f in v["push"].items() if bench.contact_of(n) == "palm"}} for v in rows]
        self.assertFalse(bench.held(lone, rows[0])["ok"])

    def test_without_friction_or_with_open_fingers_the_rod_falls(self):
        self.assertFalse(bench.retain(self.links, bench.PROPS["rod"], "palm down", friction=.02)[1]["ok"])
        self.assertFalse(bench.retain(self.links, bench.PROPS["rod"], "hanging", rig=tendons.Rig(broken=("index spring", "group spring")))[1]["ok"])

    def test_a_run_that_breaks_off_is_no_result(self):
        b = bench.Bench(self.links)
        with tempfile.TemporaryDirectory() as folder, contextlib.chdir(folder), self.assertRaisesRegex(ValueError, "broke off"):       # MuJoCo writes its complaint into the folder it runs in
            b.run(.1, each=lambda t: b.d.qvel.__setitem__(slice(None), np.nan))

    def test_a_result_that_changes_is_named_and_a_known_failure_is_no_news(self):
        kept = [dict(name="rod", ok=True), dict(name="ball", ok=False)]
        self.assertEqual(bench.surprises(kept, kept), [])
        self.assertEqual(bench.surprises([dict(name="rod", ok=False), dict(name="cup", ok=True)], kept), ["   rod: fails, used to pass", "   cup: passes, was not there"])

    def test_a_push_counts_as_small_only_when_there_is_one(self):
        self.assertTrue(bench.curls(self.links)[1]["ok"])
        for lost in ("index spring", "group spring"):           # that finger never gets to the wall
            with self.subTest(lost):
                _, r = bench.curls(self.links, rig=tendons.Rig(broken=(lost,)))
                self.assertFalse(r["ok"], r)

    def test_nothing_that_breaks_or_jams_makes_it_dangerous(self):
        r = bench.failures(self.links)
        self.assertTrue(r["ok"], {k: v for k, v in r["cases"].items() if not v["harmless"]})
        stuck = r["cases"]["fingers held back while opening"]
        self.assertLess(max(stuck["push_n"].values()), mechanism.RULES["gates"]["touch_force_n"]["max"])
        self.assertLess(stuck["after letting go"]["push_n"], max(stuck["push_n"].values()))


class Commands(unittest.TestCase):
    """The layer that programs talk to."""

    def test_a_hand_says_what_it_can_do_and_refuses_the_rest(self):
        h = hc.Hands(dict(right="one", left="relaxed"))
        self.assertIn("point", h.can("right"))
        self.assertEqual(h.can("left"), ("relax",))
        with self.assertRaisesRegex(hc.Unsupported, "The left hand .relaxed. cannot open. It has no motor"):
            h.ask("left", "open")
        with self.assertRaisesRegex(hc.Unsupported, "It can do open, relax"):
            h.ask("right", "pinch")
        with self.assertRaises(hc.Unsupported):
            h.both("open")
        self.assertEqual(h.at("right", 9).spool_deg, 0)         # and then neither of them started
        for call in (lambda: h.ask("right", "to", 1.2), lambda: h.ask("right", "to"), lambda: h.ask("right", "open", .5), lambda: h.ask("right", "to", True), lambda: h.ask("right", "open", seconds=0), lambda: h.ask("middle", "open"), lambda: hc.Hands("claw"), lambda: hc.Hands(dict(right="one")), lambda: hc.Calibration(zero_us=1900), lambda: hc.Calibration(open_deg=20)):
            with self.assertRaises(ValueError):
                call()
        self.assertEqual({k for k in hands.KINDS if not hc.moves(k)}, set(hc.FIXED))
        self.assertEqual({k for k in hands.KINDS if digits.moves(k)}, {k for k in hands.KINDS if hc.moves(k)})

    def test_nothing_jumps_whatever_is_asked_when(self):
        rng = np.random.default_rng(7)
        for _ in range(60):
            h, t, was = hc.Hand("one", rng.choice(["right", "left"])), 0., 0.
            asks = sorted((round(float(v), 3), str(rng.choice([*hc.ASK, "to"]))) for v in rng.uniform(0, 4, 6))
            while t < 5:
                while asks and asks[0][0] <= t:
                    what = asks.pop(0)[1]
                    h.ask(what, float(rng.uniform(0, 1)) if what == "to" else None, now=t, seconds=float(rng.choice([.05, .4, 2.])))
                t += .001
                now = h.at(t)
                self.assertLessEqual(abs(now.spool_deg-was), hc.FASTEST*.001+1e-6)
                self.assertTrue(digits.POINT <= now.spool_deg <= digits.OPEN and 0 <= now.opening <= 1)
                self.assertTrue(now.pulse_us is None or 900 <= now.pulse_us <= 2100)
                was = now.spool_deg

    def test_a_closed_hand_goes_limp_and_a_blocked_one_gives_up_until_asked_again(self):
        h = hc.Hand("one")
        done = h.ask("open")
        self.assertIsNotNone(h.at(done+10).pulse_us)
        done = h.ask("grasp", now=5.)
        self.assertIsNotNone(h.at(done+.1).pulse_us)
        self.assertIsNone(h.at(done+hc.LET_GO_S+.01).pulse_us)
        h.ask("open", now=20.)
        self.assertFalse(h.feel(.5, 20.1))
        self.assertFalse(h.feel(.1, 20.3))                      # it was only starting up
        self.assertFalse(h.feel(.5, 20.4))
        self.assertTrue(h.feel(.5, 20.4+hc.BLOCKED_S))
        self.assertIsNone(h.at(21.5).pulse_us)
        h.ask("open", now=22.)
        self.assertGreater(h.at(24.).spool_deg, 50)

    def test_a_calibrated_hand_uses_its_own_zero_and_its_own_ends(self):
        h = hc.Hand("one", "right", hc.Calibration(zero_us=1520, open_deg=50))
        h.ask("open")
        self.assertAlmostEqual(h.at(9).pulse_us, 1520+50*10)
        self.assertEqual(h.at(9).opening, 1)


class Greeting(unittest.TestCase):
    """The trials of the whole body hold the fingers closed. Open hands reach further, so the greeting with a load and the offer have to pass with those too."""

    def test_kibi_greets_and_offers_a_cup_with_open_hands(self):
        build = dict(config=["expressive"])
        now = body.hands_at(whole.ready(build)[0], digits.OPEN)
        with mock.patch.dict(whole._seen, {json.dumps(build, sort_keys=True): (now, mass.table(now))}):
            for trial, case in (("hello", dict(hand_load_g=0)), ("hello", dict(hand_load_g=20)), ("offer", dict(cup_g=20))):
                with self.subTest(trial, case=case):
                    row = whole.one(dict(build=build, trial=trial, label=trial, case=case))
                    self.assertEqual(row["status"], "pass", row["metrics"])
                    self.assertGreaterEqual(row["metrics"]["head_gap_mm"], 1)


class Fit(unittest.TestCase):
    """Something in the way of a finger is found. That nothing is in the way of any of them, character.py fit proves for the whole body."""

    def test_a_thin_sheet_that_a_finger_passes_between_two_looks_is_found(self):
        """Only the closed and the open hand are looked at, and the sheet touches neither of them."""
        self.robot = body.build(["character", "hands=one"])
        top = self.robot.dims["tip"][1][2]-FACE["palm_z"]
        out = kit.at(kit.box((-.1, -9, -10), (.1, 0, -7.5)).rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), digits.F["close_deg"]/2), digits.F["knuckle"][0], 0, digits.F["knuckle"][1]+top)
        for side, shape in (("right", out), ("left", kit.mirrored(out))):
            with self.subTest(side):
                rows = fitting.parts(self.robot, lambda p: p.name in (f"{side} fingers inner half", f"{side} fingers outer half", f"{side} hand screw"))
                v, f = kit.mesh(shape)
                sheet = fitting.Part(SimpleNamespace(name="sheet", link=f"{side}_forearm", mesh=(np.asarray(v), np.asarray(f)), kind="designed", module="added", colour="shell"))
                with mock.patch.object(fitting, "HAND_STEP", digits.OPEN):
                    free, hit = (fitting.gestured(some, self.robot, side, "opens") for some in (rows, [*rows, sheet]))
                self.assertFalse(free["overlaps"] or free["close"], free)
                self.assertTrue([v for v in hit["overlaps"] if "sheet" in v[1:3]], hit)
                for turn in (digits.CLOSED, digits.OPEN):
                    other = body.hands_at(self.robot, turn)
                    self.assertFalse([v for v in fitting.at_rest([*rows, sheet], other) if "sheet" in v[1:3]])

    def test_every_hand_that_moves_is_followed_through_all_it_can_do(self):
        """The left hand was skipped as the mirror image of the right one. A part that somebody adds to the left forearm alone has no such twin."""
        for words, sides in (("hands=one", {"right", "left"}), ("hands.left=one", {"left"}), ("hands.right=one", {"right"}), ("hands=open", set())):
            with self.subTest(words):
                self.assertEqual({args for what, args in fitting.of_hands(body.build(["character", words])) if what == "hand"}, {(s, n) for s in sides for n in fitting.GESTURED})

    def test_the_outline_of_a_hand_holds_every_pose_of_its_fingers(self):
        """The trials keep the fingers closed. Their outline has to be as large as all they can do, or an open thumb goes through an ear unseen."""
        robot = body.build(["character", "hands=one"])
        outline = {}
        for link, name, kind, data, _ in robot.shapes:
            if name.startswith("right ") and name.split()[1] in digits.DIGITS:
                outline[name.split()[1]] = np.asarray(data[0])
        self.assertEqual(set(outline), set(digits.DIGITS))
        for turn in (digits.POINT, -20., digits.CLOSED, 13., 31., digits.OPEN):
            now = body.hands_at(robot, turn)
            frames = rb.frames(now, rb.complete(now, rb.rest(now)))
            F, o = frames["right_forearm"]
            for r in body.solids(robot):
                piece = r.link.removeprefix("right_")
                word = next((w for w, links in digits.DIGITS.items() if piece in links), None)
                if r.link.startswith("right_") and word and r.kind == "designed":
                    R, p = frames[r.link]
                    seen = ((np.asarray(r.mesh[0])@np.asarray(R).T+p)-o)@np.asarray(F)
                    far = self.beyond(outline[word], seen)
                    self.assertLess(far, .05, f"{r.name} sticks out of its outline by {far:.2f} mm at {turn} deg")
            self.assertGreater(self.beyond(outline["thumb"]*.8, outline["thumb"]), .05)

    @staticmethod
    def beyond(corners, points):
        """How far the furthest point lies outside of a convex body, in mm."""
        from scipy.spatial import ConvexHull
        planes = ConvexHull(corners[:, :3]).equations
        return float((points@planes[:, :3].T+planes[:, 3]).max())


class Exports(unittest.TestCase):
    """Files of a body with two different hands. Each planted fault has to be named."""

    @classmethod
    def setUpClass(cls):
        cls.folder = Path(cls.enterClassContext(tempfile.TemporaryDirectory()))
        cls.robot = robot = body.build([*MIXED, "without=bow,ears,hair,leg shells"])
        rows, table = body.solids(robot), mass.table(robot)
        with mock.patch.object(files, "thickness", lambda m: (np.full(9, 2.), None)):           # slow, and test_every_part_of_a_hand_prints looks at it
            made = files.prints(rows, cls.folder/"print", SimpleNamespace(map=lambda f, todo, chunksize: map(f, todo)))
        cls.sim = files.simulators(robot, table, rows, cls.folder/"sim")
        record = dict(config=robot.dims["config"], mass_g=round(table["total_g"], 1), prints=made, shopping=files.lists(rows, cls.folder), sim=cls.sim)
        (cls.folder/"files.json").write_text(json.dumps(record, default=float), encoding="utf-8")
        parts, _ = show.geometry(robot, rows)
        joints = [dict(name=j.name, limits=list(map(float, j.limits))) for j in robot.joints if not j.fixed]
        cls.page = dict(name="character", parts=parts, joints=joints, hands=show.hands(robot))
        (cls.folder/"Character.html").write_text("const D="+json.dumps(cls.page, separators=(",", ":"), default=float)+";", encoding="utf-8")

    def test_the_exported_hand_opens_when_its_servo_is_asked_to(self):
        self.assertTrue(self.sim["ok"], self.sim)
        self.assertEqual(set(self.sim["hands"]), {"right"})     # the other one has nothing that moves
        text = (self.folder/"sim"/"Kibi.xml").read_text(encoding="utf-8")
        self.assertEqual(text.count("<position "), len(self.robot.driven)+1)
        cut = re.sub(r'<spatial name="right_index string".*?</spatial>', "", text)
        self.assertNotEqual(cut, text)
        m = files.mujoco.MjModel.from_xml_string(cut.replace('meshdir="meshes"', f'meshdir="{self.folder/"sim"/"meshes"}"'))
        d = files.mujoco.MjData(m)
        files.mujoco.mj_resetDataKeyframe(m, d, 0)
        self.assertFalse(files.opened(m, d, body.free_hands(self.robot))["right"]["ok"])         # a hand without its string does not open, and that is seen

    def test_fingers_that_turn_still_meet_the_floor_the_head_and_the_other_arm(self):
        """The outline of a whole digit gives way to one for each piece of it. The pairs of the old outline went with it, so in the simulator file the fingers passed through everything."""
        free, piece = body.free_hands(self.robot), {f"right {word}": {f"right {k}" for k in links} for word, links in digits.DIGITS.items()}
        shaped = {name for _, name, *_ in free.shapes}
        for word, links in piece.items():
            before = [p for p in self.robot.clear_of if word in p]
            self.assertTrue({"floor", "head", "torso"} <= {n for p in before for n in p}, word)
            self.assertEqual({tuple(link if n == word else n for n in p) for p in before for link in links & shaped}-set(free.clear_of), set())
        self.assertEqual({n for p in free.clear_of for n in p}-{"floor"}-shaped, set())
        m = files.mujoco.MjModel.from_xml_path(str(self.folder/"sim"/"Kibi.xml"))
        d = files.mujoco.MjData(m)
        files.mujoco.mj_resetDataKeyframe(m, d, 0)
        files.mujoco.mj_forward(m, d)
        on = lambda: {m.body(int(m.geom_bodyid[g])).name for c in d.contact if m.geom("floor").id in c.geom for g in c.geom}
        fingers = {f"right_{k}" for k in ("index1", "index2", "fingers1", "fingers2")}
        self.assertEqual(on()&fingers, set())
        d.qpos[2] -= max(d.body(k).xpos[2] for k in fingers)    # sunk into the floor up to its knuckles
        files.mujoco.mj_forward(m, d)
        self.assertEqual(fingers-on(), set())

    def test_files_and_page_agree_and_every_planted_fault_is_named(self):
        faults = lambda: agree.compare(self.folder, cad_file=False)
        self.assertEqual(faults(), [])
        line = lambda name, start: next(v+"\n" for v in (self.folder/name).read_text(encoding="utf-8").splitlines() if v.startswith(start))
        buy = next(v for v in (self.folder/"shopping.csv").read_text(encoding="utf-8").splitlines() if "small servo for a hand" in v)
        page = json.loads(json.dumps(self.page, default=float))
        page["hands"]["right"]["joints"][0]["limits"][1] += 9
        for name, old, new, said in (("shopping.csv", buy, buy.replace("1,", "2,", 1), "hands with a servo"),
                                     ("parts.csv", line("parts.csv", "right hand servo,"), "", "hands with a servo"),
                                     ("sim/Kibi.urdf", '<joint name="right_index_knuckle" type="revolute">', '<joint name="right_index_knuckle" type="fixed">', "right_index_knuckle"),
                                     ("Character.html", None, "const D="+json.dumps(page, separators=(",", ":"))+";", "right_index_knuckle")):
            path = self.folder/name
            was = path.read_text(encoding="utf-8")
            with self.subTest(name, said=said):
                if old is not None:
                    self.assertIn(old, was)
                try:
                    path.write_text(new if old is None else was.replace(old, new, 1), encoding="utf-8")
                    try:
                        found = faults()
                    except Exception as e:                      # a model that cannot even be loaded is noticed too
                        found = [str(e)]
                    self.assertTrue(any(said in w for w in found), found)
                finally:
                    path.write_text(was, encoding="utf-8")


class Prints(unittest.TestCase):
    """Every printed part of every hand, and the small ones that come first."""

    def test_every_part_of_a_hand_prints(self):
        jobs = {}
        for kind in hands.KINDS[1:]:
            for r in right(body.solids(body.build(["character", f"hands={kind}"]))):
                if r.kind == "designed":
                    jobs[kind, r.name] = (r.name, "hands", r.material or "shell", r.colour, r.note, *r.mesh)
        self.assertEqual(sum(k == "one" for k, _ in jobs), 12)
        with tempfile.TemporaryDirectory() as d:
            (Path(d)/"hands").mkdir()
            for (kind, name), job in jobs.items():
                with self.subTest(kind, part=name):
                    r = files.print_one((*job, d))
                    self.assertTrue(r["ok"], (r["checks"], r["thin_share"]))

    def test_the_test_prints_are_cut_from_the_real_parts_and_print(self):
        rows = hand_first.everything()
        with tempfile.TemporaryDirectory() as d:
            (Path(d)/"first").mkdir()
            for name, material, shape, note in rows:
                with self.subTest(name):
                    r = hand_first.one((name, material, note, kit.mesh(shape), d))
                    self.assertTrue(r["ok"], (r["checks"], r["thin_share"]))
        by = {n: s for n, _, s, _ in rows}
        gap = by["socket with flange"].intersect(by["peg"]).Volume()
        self.assertLess(gap, .01)                               # both in the frame of the hand, so the peg already stands in the socket
        moved = by["peg"].moved(cq.Location(kit.V(.3, 0, 0)))
        self.assertGreater(by["socket with flange"].intersect(moved).Volume(), .5)


if __name__ == "__main__":
    unittest.main()
