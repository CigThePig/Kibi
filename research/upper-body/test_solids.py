"""Checks on the solids: fit, assembly, wiring and the nested concept."""
import copy
import unittest

import cadquery as cq

import design as dm
import fit
import moves as mv
import nested
import parts
import solids as sd

EXP = mv.experiment()


class Fit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.made = {}
        for n in ("A2", "B2"):
            key, spec, _ = dm.candidate(n)
            cls.made[n] = key, spec, sd.assembly(key, spec)

    def test_redesigns_fit_at_rest_and_at_the_peak(self):
        for n, (key, spec, rows) in self.made.items():
            self.assertEqual(fit.overlaps(rows, spec, poses=fit.POSES[:1]+fit.POSES[2:3]), [], n)

    def test_overlap_is_named(self):
        key, spec, rows = self.made["A2"]
        rows = [copy.copy(r) for r in rows]
        gear = next(r for r in rows if r.name == "right drive miter gear")
        gear.shape = gear.shape.moved(cq.Location(cq.Vector(2.5, 0, 0)))
        found = {p for f in fit.overlaps(rows, spec, poses=fit.POSES[:1]) for p in f["parts"]}
        self.assertIn("right drive miter gear", found)

    def test_declared_contact_is_needed_and_limited(self):
        key, spec, _ = dm.candidate("B1")
        rows = sd.assembly(key, spec, sides=("right",))
        pick = [r for r in rows if r.name in ("right horn screw", "right shoulder servo")]
        self.assertEqual(fit.overlaps(pick, spec, poses=fit.POSES[:1]), [])
        self.assertEqual(len(fit.overlaps(pick, spec, poses=fit.POSES[:1], contacts={})), 1)
        self.assertEqual(len(fit.overlaps(pick, spec, poses=fit.POSES[:1], contacts={("horn screw", "shoulder servo"): (.1, "")})), 1)

    def test_every_solid_is_inside_its_collision_shape(self):
        for n, (key, spec, rows) in self.made.items():
            d = dm.build(key, spec)
            self.assertEqual(fit.envelope(rows, d), [], n)

    def test_missing_collision_shape_is_noticed(self):
        """Regression. The arm neck, the cradle shelf and the rising servo lead once had no collision shape."""
        for n, lost, part in (("A2", "arm neck", "arm root"), ("B2", "cradle shelf", "cradle"), ("B2", "servo lead rise", "servo lead")):
            key, spec, rows = self.made[n]
            d = dm.build(key, spec)
            d.parts = [p for p in d.parts if p.name != f"right {lost}"]
            self.assertIn(f"right {part}", [r["part"] for r in fit.envelope([r for r in rows if r.link.startswith("right")], d)], lost)

    def test_packaging(self):
        allow = {**EXP["packaging_allowance"], "pod": EXP["amendments"][0]["pod"]}
        a, b = (fit.packaging(self.made[n][2], self.made[n][1], allow) for n in ("A2", "B2"))
        self.assertLessEqual(max(a["strict"]["excess_mm"], a["amended"]["excess_mm"], b["amended"]["excess_mm"]), 0)
        self.assertGreater(b["strict"]["excess_mm"], 10)       # the price of B, reported and never hidden

    def test_sequence_works_and_an_obstructed_mount_stops_it(self):
        for n, step, part in (("A2", "Right front servo", "right front servo"), ("B2", "Lay the shoulder servo into its cradle", "right shoulder servo")):
            key, spec, rows = self.made[n]
            self.assertEqual([s["step"] for s in fit.assemble(rows, key, spec) if s["blocked"]], [], n)
            rows = [copy.copy(r) for r in rows]
            host = next(r for r in rows if r.name == ("cassette" if n == "A2" else "right cradle"))
            home = next(r for r in rows if r.name == part).shape.BoundingBox()
            x = home.xmax+4                         # a rib across the way in
            host.shape = host.shape.fuse(sd.box((x, home.ymin+4, home.zmin+4), (x+2, home.ymax-4, home.zmax-4)))
            hit = {s["step"]: s["blocked"] for s in fit.assemble(rows, key, spec, fit.SEQUENCE[key][:9]) if s["blocked"]}
            self.assertIn(step, hit)
            self.assertEqual((hit[step]["part"], hit[step]["against"]), (part, host.name))

    def test_closed_shell_traps_the_servos(self):
        for n, (key, spec, rows) in self.made.items():
            for name, v in fit.service(rows, key, spec).items():
                self.assertTrue(v["trapped_when_closed"], (n, name))
                self.assertIsNone(v["blocked"], (n, name))

    def test_obstructed_cable(self):
        """B's plug cannot pass the hollow shaft. A smaller bore must not turn that into a pass, and a smaller plug must."""
        spec = copy.deepcopy(self.made["B2"][1])
        self.assertFalse(fit.connector("B", spec)["passes"])
        spec["B"]["bore_radius"] = 4.5
        self.assertTrue(fit.connector("B", spec)["passes"])
        rows = [copy.copy(r) for r in self.made["B2"][2]]
        tube = next(r for r in rows if r.name == "right front tube")
        tube.shape = tube.shape.fuse(sd.cyl("x", 3.2, -18, -17))
        found = [set(f["parts"]) for f in fit.overlaps(rows, self.made["B2"][1], poses=fit.POSES[:1])]
        self.assertIn({"right front tube", "right servo lead in the shaft"}, found)

    def test_chamfer_keeps_wall_boss_and_display(self):
        c = fit.cut_effect(self.made["A2"][1])
        self.assertEqual((c["shell_wall_mm"], c["boss_foot_lost_mm"]), (1.2, 0))
        self.assertGreater(c["display_room_mm"], 10)
        deep = copy.deepcopy(self.made["A2"][1])
        deep["head"].update(chamfer_depth=7, chamfer_width=14)
        self.assertGreater(fit.cut_effect(deep)["boss_foot_lost_mm"], 0)

    def test_parts_list_counts_each_part_once(self):
        for n, (key, spec, rows) in self.made.items():
            table, cost, _ = parts.listing(key, spec)
            servos = sum(r["per_robot"] for r in table if "STS3032" in r["item"])
            self.assertEqual(servos, 5, n)
            weighed = sum(r["mass_g"]*r["per_robot"] for r in table)
            self.assertAlmostEqual(weighed, sum(r.mass for r in rows if not any(w in r.name for w in ("eye", "blush", "smile"))), delta=.3)
            self.assertGreater(cost["per_shoulder"], 100)


class Nested(unittest.TestCase):
    def test_link_cannot_cross_the_ring(self):
        v = nested.check(dm.load(), EXP)
        self.assertFalse(v["fits"])
        self.assertAlmostEqual(v["overlap_when_hanging_mm3"], 283.6, places=1)      # as in research/workflow
        self.assertEqual(v["overlap_just_inside_mm3"], 0)
        self.assertGreater(v["overlap_just_outside_mm3"], 0)


if __name__ == "__main__":
    unittest.main()
