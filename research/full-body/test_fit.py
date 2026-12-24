"""Do the drawn parts fit, move, go together and survive export? Planted faults must be caught."""
import contextlib
import io
import math
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock

import numpy as np

import bench
import build_order
import cad
import clearances
import exports
import first_test
import fixtures
import mass
import replay
import robot as rb
import sweeps
from upper import sd


class Fit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot, cls.table = bench.ready(dict(lower="L2", servos=None))
        cls.rows = cad.everything(cls.robot)
        cls.lower = [r for r in cls.rows if r.group == "lower"]
        cls.rest = rb.rest(cls.robot)

    def changed(self, name, change):
        """The lower body with one solid replaced."""
        out = []
        for r in self.lower:
            if r.name == name:
                r = cad.Solid(r.name, r.link, change(r.shape), r.kind, r.colour, r.mass, r.note)
            out.append(r)
        self.assertIn(name, [r.name for r in self.lower])
        return out

    def test_nothing_overlaps_when_standing(self):
        self.assertEqual(clearances.overlaps(self.robot, [r for r in self.rows if r.group != "upper"], self.rest), [])

    def test_misplaced_part_and_doubled_part_are_noticed(self):
        slid = self.changed("squat servo", lambda s: cad.shift(s, 1.))
        self.assertTrue(clearances.overlaps(self.robot, slid, self.rest))
        twice = self.lower+[r for r in self.lower if r.name == "right shin"]
        self.assertIn(("right shin", "right shin"), [o[:2] for o in clearances.overlaps(self.robot, twice, self.rest)])

    def test_wire_through_a_part_is_noticed(self):
        blocked = self.changed("pelvis leads", lambda s: cad.shift(s, 0, 4.))
        found = {n for o in clearances.overlaps(self.robot, blocked, self.rest) for n in o[:2]}
        self.assertIn("pelvis leads", found)

    def test_knee_gears_mesh_through_the_whole_bend(self):
        pair = [r for r in self.lower if r.name in ("thighs", "right shin")]
        for flex in (0, 5, 12, 19, 26, 33, 40, 52):
            shapes = clearances.posed(self.robot, pair, {**self.rest, "squat": float(flex)})
            self.assertLess(shapes[0].intersect(shapes[1]).Volume(), .01, flex)
            self.assertLess(shapes[0].distance(shapes[1]), .12, flex)
        # One tooth out of step must jam.
        jam = [r if r.name == "thighs" else cad.Solid(r.name, r.link, sd.turn(r.shape, "x", 20), r.kind, r.colour, r.mass, r.note) for r in pair]
        shapes = clearances.posed(self.robot, jam, self.rest)
        self.assertGreater(shapes[0].intersect(shapes[1]).Volume(), .5)

    def test_collision_between_two_clear_poses_is_found(self):
        """A post on the right foot stands where the knee plate passes only halfway through the bend."""
        a, b = ({**self.rest, "squat": float(q)} for q in (2, 50))
        plate = [r for r in self.lower if r.name == "right outer knee plate"]
        at = lambda q: clearances.posed(self.robot, plate, q)[0]
        mid = at({**self.rest, "squat": 26.}).BoundingBox()
        f = rb.frames(self.robot, rb.complete(self.robot, {**self.rest, "squat": 26.}))["right_foot"]
        world = np.array([(mid.xmin+mid.xmax)/2, mid.ymax-.3, (mid.zmin+mid.zmax)/2])
        p = f[0].T@(world-f[1])
        post = cad.Solid("post", "right_foot", cad.box(tuple(p-.25), tuple(p+.25)), "designed", "ink", 1., "")
        rows = plate+[post]
        ends = [clearances.gap(self.robot, rows, q, pairs=[(0, 1)])["gap_mm"] for q in (a, b)]
        self.assertGreater(min(ends), .2, "the post must be clear at both ends")
        self.assertFalse(clearances.between(self.robot, rows, a, b, pairs=[(0, 1)])["ok"])
        self.assertTrue(clearances.between(self.robot, plate+[cad.Solid("post", "right_foot", cad.shift(post.shape, 30.), "designed", "ink", 1., "")], a, b, pairs=[(0, 1)])["ok"])

    def test_a_gap_that_only_closes_between_two_poses_is_found(self):
        """A gap of 0.2 mm halfway and wide open at both ends. Nothing touches, but it is too close when 0.3 mm is required."""
        a, b = ({**self.rest, "squat": float(q)} for q in (2, 50))
        rows = [r for r in self.lower if r.name in ("right outer knee plate", "right foot")]
        curve = lambda robot, rows, q, limit=1.5, pairs=None: dict(gap_mm=round(min(limit, .2+.1*abs(q["squat"]-26.3)), 3), a="plate", b="post")
        each = lambda robot, rows, q, pairs, limit: {p: curve(robot, rows, q, limit)["gap_mm"] for p in pairs}
        with mock.patch.object(clearances, "gap", curve), mock.patch.object(sweeps, "gaps", each), mock.patch.object(sweeps, "candidates", lambda *_: [(0, 1)]):
            self.assertTrue(clearances.between(self.robot, rows, a, b)["ok"], "the older sweep only looks for contact")
            found = sweeps.between(self.robot, rows, a, b, .3)
            self.assertEqual((found["ok"], found["why"]), (False, "too close"))
            loose = sweeps.between(self.robot, rows, a, b, .15)
            self.assertTrue(loose["ok"])
            self.assertTrue(.15 <= loose["proven_mm"] <= .2, loose)
            self.assertEqual(sweeps.between(self.robot, rows, a, b, .19, budget=9)["why"], "not proven")

    def test_every_part_has_a_place_in_the_exploded_view(self):
        for lower in rb.LOWER:
            r = bench.ready(dict(lower=lower, servos=None))[0]
            for row in cad.everything(r):
                self.assertEqual(len(build_order.apart(r, row)), 3)


class Assembly(unittest.TestCase):
    def setUp(self):
        self.robot = bench.ready(dict(lower="L2", servos=None))[0]

    def test_wrong_order_is_blocked(self):
        placed = build_order.solids(self.robot)
        servo = [("squat servo", placed["squat servo"])]
        free = [(n, placed[n]) for n in ("pelvis", "waist servo")]
        self.assertIsNone(build_order.blocked(servo, free, (42, 0, 0)))
        self.assertIsNotNone(build_order.blocked(servo, free+[("squat servo keeper", placed["squat servo keeper"])], (42, 0, 0)))

    def test_every_driver_reaches_its_screw(self):
        self.assertEqual([s for s in build_order.tools(self.robot) if s["blocked_by"]], [])


class Stand(unittest.TestCase):
    def test_the_predicted_jump_grows_with_the_free_play(self):
        robot = rb.build("L2")
        table = mass.table(robot)
        small, large = first_test.tilt(robot, table, .4), first_test.tilt(robot, table, 1.2)
        for row in (small, large):
            self.assertAlmostEqual(row["jump_mm"]/row["play_deg"], 3.4, delta=.2)
            self.assertIsNone(row["falls_at_deg"])
        self.assertLess(large["level_mm"], 3)


class Files(unittest.TestCase):
    def test_failed_workshop_checks_end_with_an_error(self):
        report = dict(steps=[], prints=[dict(file="a.stl", ok=False)], fixtures=[], ok=False)
        with contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(SystemExit) as stop:
                exports.tell(report)
            self.assertTrue(stop.exception.code)
            exports.tell(dict(report, prints=[], ok=True))

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.folder = Path(cls.tmp.name)
        cls.robot, cls.table = bench.ready(dict(lower="L2", servos=None))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_mesh_faults(self):
        part = cad.box((0, 0, 0), (10, 6, 4)).cut(cad.cyl("z", 1., -1, 9, (5, 3)))
        good = exports.stl(self.folder, "part", part)
        self.assertTrue(good["ok"], good)
        path = self.folder/"part.stl"
        tri = exports.read_stl(path)
        self.assertGreater(exports.mesh_facts(tri[:-1])["open_edges"], 0)
        turned = tri.copy()
        turned[3] = turned[3][::-1]
        self.assertGreater(exports.mesh_facts(turned)["open_edges"], 0)
        self.assertAlmostEqual(exports.mesh_facts(tri/25.4)["volume_mm3"]*25.4**3, part.Volume(), delta=2)
        self.assertGreater(abs(exports.mesh_facts(tri/25.4)["volume_mm3"]/part.Volume()-1), .5)
        path.write_bytes(path.read_bytes()[:-20])
        with self.assertRaises(ValueError):
            exports.read_stl(path)
        self.assertEqual(struct.unpack("<I", (self.folder/"part.stl").read_bytes()[80:84])[0], len(tri))

    def test_step_reads_back_with_pins_in_their_holes(self):
        r = exports.step(self.robot, self.folder/"kibi.step")
        self.assertTrue(r["ok"], [m for m in r["mates"] if not m["ok"]])
        self.assertEqual(r["height_mm"], 250)

    def test_hole_off_its_pin_is_noticed(self):
        named = {r.name: r.shape for r in cad.everything(self.robot) if r.group == "lower"}
        # Drawn in link frames, so compare two parts of one link: the pelvis with its own pins.
        pair = [("pelvis rod pins", "pelvis")]
        old, exports.MATES = exports.MATES, {"L2": pair}
        try:
            self.assertTrue(all(m["ok"] for m in exports.mating(named, "L2")))
            named["pelvis"] = cad.shift(named["pelvis"], 0, .1)
            self.assertFalse(all(m["ok"] for m in exports.mating(named, "L2")))
        finally:
            exports.MATES = old

    def test_fixture_parts_match_what_they_stand_in_for(self):
        shapes, facts = fixtures.everything(self.robot, self.table)
        for name, short in (("SCS0009", "SC09"), ("STS3032", "STS3032")):
            a = rb.actuator(self.robot.upper_spec, name)
            case = shapes[f"dummy {short} case"][0]
            b = case.BoundingBox()
            self.assertAlmostEqual(b.xlen, a["case"][0], delta=.02)
            self.assertAlmostEqual(b.zlen, a["tab_length"], delta=.02)
            real = sd.servo(a, a["case"][2])
            self.assertLess(case.cut(real).Volume(), .5, "the stand-in may not stick out of the servo's outline")
            for piece in ("output", "clamp disc"):
                self.assertLess(shapes[f"dummy {short} {piece}"][0].intersect(case).Volume(), .01)
        s = facts["stand"]
        self.assertLess(abs(s["coins"]*s["coin"]["mass_g"]+s["cup_g"]-s["upper_g"]), s["coin"]["mass_g"])
        foot = next(r for r in cad.everything(self.robot) if r.name == "right foot")
        placed = clearances.posed(self.robot, [foot], rb.rest(self.robot))[0]
        placed = placed.moved(cad.cq.Location(cad.V(0, 0, 145)))
        self.assertAlmostEqual(placed.BoundingBox().zmin, 0, delta=.01)
        self.assertLess(placed.intersect(shapes["stand base"][0]).Volume(), .01)

    def test_both_pointers_end_above_their_scales(self):
        shapes, facts = fixtures.everything(self.robot, self.table)
        cup = shapes["coin cup"][0]
        for where, angle in (("behind", 0), ("beside", 90)):
            post = cad.turn(shapes["scale post"][0], "z", angle).moved(cad.cq.Location(cad.V(*facts["stand"]["slots"][where], 0)))
            self.assertAlmostEqual(cup.distance(post), fixtures.SCALE_GAP, delta=.05)
            self.assertGreater(cup.moved(cad.cq.Location(cad.V(0, 0, -fixtures.SCALE_GAP-1))).intersect(post).Volume(), .5)


if __name__ == "__main__":
    unittest.main()
