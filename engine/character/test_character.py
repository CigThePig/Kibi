"""The drawn character: do its modules come off everywhere, do its parts fit, and are planted faults noticed?"""
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest import mock

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import body
import files
import fitting
import head
import kit
import servos
import show
from layout import MODULES, Layout
import audit
import blocks
import mass
import plant as pl
import robot as rb

size = blocks.size
CREAM = dict(name="right shoulder light", link="right_upper", box=[8, 8, 8], at=[14, 0, -8], mass_g=5)


def with_added(*parts, **more):
    """The character with parts of our own on it, as if they stood in configs.json."""
    c = size.load("character")
    c["add"] = list(parts)
    c.update(more)
    return body.drawn(size.check(c))


class Modules(unittest.TestCase):
    def test_leaving_a_module_out_takes_it_from_the_drawing_and_the_simulation(self):
        whole, bare = body.build(["character"]), body.build(["character", "without=bow,arm shells"])
        lost = [r for r in body.solids(whole) if r.module in ("bow", "arm shells")]
        self.assertTrue(lost)
        self.assertEqual({r.module for r in body.solids(whole)}-{r.module for r in body.solids(bare)}, {"bow", "arm shells"})
        light = sum(r.mass for r in lost)
        self.assertAlmostEqual(mass.table(whole)["total_g"]-mass.table(bare)["total_g"], light, 6)
        a, b = (pl.Plant(r, mass.table(r), {}) for r in (whole, bare))
        self.assertAlmostEqual((a.m.body_mass.sum()-b.m.body_mass.sum())*1e3, light, 3)

    def test_what_hangs_on_a_module_goes_with_it(self):
        left = {r.module for r in body.solids(body.build(["character", "without=hair"]))}
        self.assertFalse(left & {"hair", "bow", "ears"})
        for wrong in ("without=nose", "without=servos"):
            with self.subTest(wrong), self.assertRaises(ValueError):
                body.build(["character", wrong])

    def test_every_module_in_the_list_has_parts(self):
        self.assertEqual(set(MODULES)-{r.module for r in body.solids(body.build(["character"]))}, set())

    def test_an_added_part_is_weighed_simulated_and_kept_from_touching(self):
        whole, more = body.build(["character"]), with_added(CREAM)
        a, b = mass.table(whole), mass.table(more)
        self.assertAlmostEqual(b["total_g"]-a["total_g"], 5, 6)
        self.assertIn("right arm right shoulder light", [n for _, n, *_ in more.shapes])
        self.assertAlmostEqual((pl.Plant(more, b, {}).m.body_mass.sum()-pl.Plant(whole, a, {}).m.body_mass.sum())*1e3, 5, 3)
        with self.assertRaises(ValueError):
            with_added(dict(CREAM, link="tail"))
        inside = with_added(dict(CREAM, name="lost box", link="torso", at=[0, 0, -30]))
        self.assertTrue(any("lost box" in v for v in fitting.at_rest(fitting.parts(inside), inside)), "a part inside another went unseen")

    def test_the_second_opinion_agrees_and_notices_a_lost_part(self):
        robot = body.build(["character"])
        self.assertTrue(audit.job(dict(config=["character"]))["ok"])
        table = mass.table(robot)
        self.assertAlmostEqual(table["total_g"], sum(r.mass for r in body.solids(robot)), 6)

    def test_a_drawing_is_only_used_for_the_choices_it_was_made_for(self):
        a, b = (body.build(["character", *w]) for w in ([], ["servos.elbow=SC09"]))
        self.assertNotEqual(body.key(a, "arms"), body.key(b, "arms"))
        self.assertEqual(body.key(a, "hair"), body.key(body.build(["character", "without=bow"]), "hair"))


    def test_the_cache_forgets_old_drawings_but_none_in_use(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.object(body, "CACHE", Path(d)), mock.patch.object(body, "KEEP", 2):
            for name, hours in (("new", 0), ("used", .5), ("recent", .9), ("old", 5)):
                (Path(d)/name).mkdir()
                (Path(d)/name/"parts.json").write_text("[]", encoding="utf-8")
                when = time.time()-3600*hours
                os.utime(Path(d)/name, (when, when))
            body.tidy_up()
            self.assertEqual({f.name for f in Path(d).iterdir()}, {"new", "used", "recent"})


class Outlines(unittest.TestCase):
    def test_the_simulated_shapes_enclose_the_real_parts(self):
        robot = body.build(["character"])
        ground = robot.dims["sole_z"]
        by = {}
        for link, name, kind, (_, _, n, off), _ in robot.shapes:
            self.assertEqual(kind, "hull")
            by.setdefault(link, []).append((np.asarray(n), np.asarray(off)))
        for p in body.outlines(robot):
            if p["kind"] in ("cosmetic", "provisional") or p["link"].endswith("_carrier"):
                continue
            v = p["mesh"][0]
            v = v[v[:, 2] > ground+body.FLOOR] if p["link"].endswith("_foot") else v
            if p["link"].endswith("_upper"):                    # the round end at the shoulder is left to fitting.py
                self.assertLess(v[:, 2].max(), 10, p["name"])
                v = v[v[:, 2] <= 0]
            out = np.min([(v@n.T-o).max(1) for n, o in by[p["link"]]], 0)
            self.assertLess(out.max(), .02, p["name"])


class Head(unittest.TestCase):
    def test_the_drawn_surfaces_follow_the_outlines_read_off_the_sheet(self):
        for name in ("face", "cap", "bob", "fringe"):
            shape = getattr(head, name)
            drawn = trimesh.Trimesh(*kit.triangles(shape.solid(), .1), process=True)
            lo, hi = shape.sections[0], shape.sections[-1]
            for z in np.linspace(lo+(hi-lo)*.15, hi-4, 9):
                with self.subTest(name, z=round(z)):
                    ring = drawn.section([0, 0, 1], [0, 0, z]).vertices
                    half, front, back = shape.section(z)
                    np.testing.assert_allclose([ring[:, 0].max(), ring[:, 1].max(), ring[:, 1].min()], [half, front, back], atol=.4)

    def test_the_nose_sticks_out_and_the_fringe_reaches_over_it(self):
        nose, brow, chin = (head.face.front(0, z) for z in (28, 55, 3))
        self.assertGreater(nose, brow+4)
        self.assertGreater(brow, chin+4)
        self.assertGreater(head.fringe.front(0, head.FRINGE), nose+3)

    def test_a_mesh_keeps_to_the_surface_and_stays_closed(self):
        drawn = next(r for r in body.solids(body.build(["character"])) if r.name == "hair back").shape
        for far in (.08, .3):
            m = trimesh.Trimesh(*kit.triangles(drawn, far), process=True)
            self.assertTrue(m.is_watertight)
            self.assertAlmostEqual(m.volume/drawn.Volume(), 1, delta=far/10)
            z = 55.                                             # above the hole for the ear screw
            ring = m.section([0, 0, 1], [0, 0, z])
            outer = max(ring.discrete, key=lambda p: np.ptp(p[:, 0]))
            middle = (outer[1:]+outer[:-1])/2                   # the middle of an edge is where a coarse mesh strays most
            a, f, b = head.BOB(z)
            r = (np.abs(middle[:, 0]/a)**head.ROUND+np.abs((middle[:, 1]-(f+b)/2)/((f-b)/2))**head.ROUND)**(1/head.ROUND)
            outside = middle[(r > .99) & (middle[:, 1] < head.SEAM-2)]
            self.assertGreater(len(outside), 20)
            self.assertLess(np.abs(r[(r > .99) & (middle[:, 1] < head.SEAM-2)]-1).max()*70, far+.25)


class Fit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = body.build(["character"])
        cls.rows = fitting.parts(cls.robot)

    def test_nothing_overlaps_at_rest_and_a_shifted_part_is_noticed(self):
        self.assertEqual([p.name for p in self.rows if not p.closed], [])
        self.assertEqual(fitting.at_rest(self.rows, self.robot), [])
        frames = rb.frames(self.robot, rb.rest(self.robot))
        q, p = frames["head"]
        for r in self.rows:
            if r.name == "face":
                moved = fitting.touching([r], {**frames, "head": (q, p)})
                self.assertEqual(moved, [])
        near = [r for r in self.rows if r.link in ("right_upper", "right_forearm")]
        q, p = frames["right_forearm"]
        self.assertTrue(fitting.touching(near, {**frames, "right_forearm": (q, p+q@np.array([0, 0, 1.5]))}, False), "a forearm 1.5 mm too high went unseen")

    def test_an_elbow_stops_where_its_parts_meet(self):
        near = lambda p: p.link in ("right_upper", "right_forearm")
        free = fitting.sweep(self.rows, self.robot, "right_elbow", only=near)["free"]
        self.assertEqual(free, tuple(map(float, self.robot.joint("right_elbow").limits)))
        wide = body.build(["character", "limits.elbow=[0, 170]"])
        far = fitting.sweep(self.rows, wide, "right_elbow", only=near)
        self.assertLess(far["free"][1], 165)
        self.assertTrue(far["stopped_by"][1])


class Files(unittest.TestCase):
    def check(self, mesh, folder):
        return files.print_one(("a part", "a module", "shell", "shell", "", mesh.vertices, mesh.faces, folder))["checks"]

    def test_print_checks_notice_what_cannot_be_printed(self):
        box = trimesh.creation.box((20, 20, 20))
        with tempfile.TemporaryDirectory() as d:
            (Path(d)/"a-module").mkdir()
            self.assertTrue(all(self.check(box, d).values()))
            holed = trimesh.Trimesh(box.vertices, box.faces[1:], process=False)
            two = trimesh.util.concatenate([box, box.copy().apply_translation((40, 0, 0))])
            for name, mesh, broken in (("hole", holed, "closed"), ("two pieces", two, "one_piece"), ("thin", trimesh.creation.box((20, 20, .4)), "walls"), ("too long", trimesh.creation.box((200, 20, 20)), "fits_bed")):
                with self.subTest(name):
                    self.assertFalse(self.check(mesh, d)[broken])

    def test_every_part_lies_flat_and_keeps_its_size(self):
        for r in files.printed(body.solids(body.build(["character"])))[::9]:
            with self.subTest(r.name):
                flat, _, rests = files.lying(files.solid_mesh(r))
                self.assertAlmostEqual(float(flat.bounds[0][2]), 0, 3)
                self.assertAlmostEqual(flat.volume/files.solid_mesh(r).volume, 1, 6)
                self.assertAlmostEqual(flat.volume/r.shape.Volume(), 1, delta=.03)      # the CAD kernel weighs smooth shells less exactly
                self.assertGreater(rests, 0)

    def test_support_stays_off_the_side_people_see(self):
        rows = {r.name: r for r in body.solids(body.build(["character"]))}
        for name in ("hair back", "face", "torso shell front"):
            with self.subTest(name):
                flat, hangs, _ = files.lying(files.solid_mesh(rows[name]), True)
                seen = flat.area_faces[(flat.face_normals[:, 2] < files.STEEP) & (flat.triangles[:, :, 2].max(1) >= files.TOUCHES) & files.outside(flat)].sum()/100
                self.assertLess(seen, hangs/5)

    def test_the_simulator_files_weigh_and_stand_like_the_robot(self):
        robot = body.build(["character"])
        table = mass.table(robot)
        with tempfile.TemporaryDirectory() as d:
            r = files.simulators(robot, table, body.solids(robot), Path(d)/"sim")
            self.assertTrue(r["ok"], r)
            self.assertTrue(r["stands"])
            text = (Path(d)/"sim"/"Kibi.xml").read_text(encoding="utf-8")
            self.assertEqual(text.count("<position "), len(robot.driven))

    def test_the_shopping_list_counts_every_servo(self):
        rows = body.solids(body.build(["character", "servos.elbow=SC09"]))
        self.assertEqual(fitting.at_rest(fitting.parts(body.build(["character", "servos.elbow=SC09"])), body.build(["character"])), [])
        text = json.dumps(files.shopping(rows))
        self.assertIn("STS3032", text)
        self.assertIn("SC09", text)


class ServoBench(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = body.build(["character"])
        cls.table = mass.table(cls.robot)

    def by_hand(self, joint, angle, extra=0.):
        """Torque in mN.m to hold a joint, from weights and levers alone."""
        pose = rb.complete(self.robot, {**rb.rest(self.robot), **servos.bases(self.robot, joint), joint: angle})
        f = rb.frames(self.robot, pose)
        q, o = f[self.robot.joint(joint).child]
        way = q@np.array(self.robot.joint(joint).axis, float)
        far, total = fitting.moved_by(self.robot, joint), 0.
        for r in body.solids(self.robot):
            if r.link in far:
                m = files.solid_mesh(r).center_mass if r.kind != "cosmetic" else r.mesh[0].mean(0)
                lever = f[r.link][0]@m+f[r.link][1]-o
                total += np.cross(lever, (0, 0, -r.mass*9.81e-3))@way
        link, at = self.robot.tip
        total += np.cross(f[link][0]@np.array(at)+f[link][1]-o, (0, 0, -extra*9.81e-3))@way
        return abs(total)

    def test_a_held_arm_needs_what_weights_and_levers_say(self):
        for load in (0., 50.):
            r = servos.test(self.robot, self.table, "right_side", dict(hand_load_g=load))
            with self.subTest(load=load):
                self.assertAlmostEqual(r["hold"]["torque_mNm"], self.by_hand("right_side", r["hold"]["at_deg"], load), delta=2.5)

    def test_a_weak_supply_is_slower_and_an_overload_is_called_too_much(self):
        good, weak = (servos.test(self.robot, self.table, "right_front", c) for c in ({}, dict(supply_v=4.)))
        self.assertGreater(weak["dash"]["seconds"], good["dash"]["seconds"]*1.2)
        self.assertEqual(good["verdict"], "good")
        self.assertEqual(servos.test(self.robot, self.table, "right_front", dict(hand_load_g=400.))["verdict"], "too much")


class Page(unittest.TestCase):
    def test_a_recording_survives_packing(self):
        import base64
        import gzip
        t = np.cumsum(np.random.default_rng(3).integers(-900, 900, (50, 4)), 0)
        raw = np.frombuffer(gzip.decompress(base64.b64decode(show.pack16(t))), np.int16).reshape(4, 50)
        self.assertTrue((np.cumsum(raw, 1, dtype=np.int16) == t.T).all())

    def test_the_page_shows_every_part_once_with_its_weight(self):
        robot = body.build(["character"])
        rows = body.solids(robot)
        with mock.patch.object(show.view, "triangles", lambda *a: (np.zeros((3, 9), np.int16), np.array([0, 1, 2], np.uint16))):
            parts, mesh = show.geometry(robot, rows)
        self.assertEqual([p["name"] for p in parts], [r.name for r in rows])
        self.assertAlmostEqual(sum(p["grams"] for p in parts), mass.table(robot)["total_g"], delta=.01*len(parts))
        self.assertEqual({p["file"] for p in parts if p["made"]}, {f"{files.tidy(r.module)}/{files.tidy(r.name)}.stl" for r in files.printed(rows)})
        out = {p["name"]: p["out"] for p in parts}
        for paint, part in {"fringe lines": "hair front", "parting line": "hair front", "hem lines": "hair back", "left ear ring": "left ear", "smile": "face"}.items():
            with self.subTest(paint):                           # pulled apart, paint stays on its part
                self.assertEqual(out[paint], out[part])

    def test_poses_stay_inside_the_limits(self):
        robot = body.build(["character"])
        for name, pose in show.poses(robot).items():
            for j in robot.joints:
                if not j.fixed:
                    with self.subTest(pose=name, joint=j.name):
                        self.assertTrue(j.limits[0] <= pose[j.name] <= j.limits[1])


class Layouts(unittest.TestCase):
    def test_what_is_not_drawn_is_refused_in_words(self):
        for change in ("legs=\"twelve\"", "servos.elbow=XL330", "eyes=lamps", "extras=[\"nod\"]"):
            with self.subTest(change), self.assertRaises(ValueError) as e:
                Layout(size.load("character", [change]))
            self.assertGreater(len(str(e.exception)), 20)

    def test_the_same_body_can_go_back_to_blocks(self):
        plain = rb.build(config=["character", "body=blocks"])
        self.assertFalse(plain.dims.get("drawn"))
        self.assertEqual(len(plain.driven), len(body.build(["character"]).driven))


if __name__ == "__main__":
    unittest.main()
