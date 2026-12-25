import json
import math
from pathlib import Path
import random
import tempfile
import unittest
import xml.etree.ElementTree as ET

import first_wave as run
from geometry import Assembly, Pose, scan, segment_box
import sweep


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.body = run.assembly(run.settings(), 22)

    def test_faces_edges_endpoints_and_intersection(self):
        for a, b, expected in [
            ((-3, 2, 0), (3, 2, 0), 1),
            ((3, 3, 3), (2, 2, 2), math.sqrt(3)),
            ((1, 3, 0), (3, 1, 0), math.sqrt(2)),
            ((-3, 0, 0), (3, 0, 0), 0),
            ((0, 0, -3), (0, 0, -3), 2),
        ]:
            self.assertAlmostEqual(segment_box(a, b, (1, 1, 1))[0], expected)

    def test_previous_fixed_head_formula(self):
        for edge, overhang in sweep.GRID:
            h, d, r = sweep.stressed(edge, overhang)
            body = Assembly(self.body.size, h, d, sweep.LENGTH, r, self.body.cap)
            for e in sweep.ERRORS:
                gap, cap = body.gaps(Pose(0, sweep.TARGET+e, 0))
                self.assertAlmostEqual(gap, sweep.gap(edge, overhang, e))
                self.assertAlmostEqual(cap, h-body.cap)

    def test_cap_and_symmetry(self):
        for yaw in range(0, 61, 5):
            left = self.body.gaps(Pose(0, 117, -yaw))
            right = self.body.gaps(Pose(0, 117, yaw))
            self.assertAlmostEqual(left[0], right[0])
        enlarged = Assembly((96, 64, 80), 16, 19, 70, 7.5, 17)
        result = scan(enlarged, [Pose(0, 60, 0), Pose(1, 75, 3)], 1)
        self.assertEqual(result["pair"], "cap")
        self.assertLess(result["gap_mm"], 0)

    def test_clear_endpoints_hide_contact(self):
        result = scan(self.body, [Pose(0, 120, 0), Pose(1, 120, 90)], 1)
        self.assertGreater(min(result["samples"]), 1)
        self.assertLess(result["gap_mm"], 0)
        self.assertLess(result["first_possible_s"], result["first_below"].t)
        self.assertLess(result["first_below"].t, 0.5)

    def test_dense_reference_stays_inside_bounds(self):
        rng = random.Random(14)
        for _ in range(10):
            start, end = [(rng.uniform(90, 123), rng.uniform(-55, 55)) for _ in range(2)]
            result = scan(self.body, [Pose(0, *start), Pose(1, *end)], 1)
            gap = min(min(self.body.gaps(Pose(i/1000, *(a+(b-a)*i/1000
                      for a, b in zip(start, end))))) for i in range(1001))
            self.assertGreaterEqual(gap+1e-10, result["lower_mm"])

    def test_near_threshold_is_not_pass(self):
        a = sweep.angle_at(22, 18, 1.001)
        result = scan(self.body, [Pose(0, a, 0), Pose(1, a, 0)], 1)
        self.assertEqual(result["status"], "unresolved")


class PipelineTests(unittest.TestCase):
    def test_reject_invalid_studies(self):
        for turn in (-1, float("nan"), 65):
            with self.assertRaises(ValueError):
                run.settings(turn)
        with self.assertRaises(ValueError):
            run.settings(extra_edge=0)
        with self.assertRaises(ValueError):
            run.demands(run.settings(), run.calibrate.read_trace(run.WAVE), 0.399)

    def test_default_study(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            report = run.evaluate(run.settings(), out)
            self.assertEqual(report["shortlist"], [25])
            cases = report["cases"]
            self.assertEqual(len(cases), 16)
            self.assertAlmostEqual(cases["24-together"]["synthetic"]["gap_mm"], -1.5023, places=4)
            self.assertEqual(cases["24-early"]["prediction"]["status"], "clear")
            self.assertEqual(cases["24-early"]["synthetic"]["status"], "fail")
            self.assertEqual(cases["24-later"]["synthetic"]["status"], "clear")
            self.assertGreater(report["windows"]["25"]["lower_mm"], 1.31)
            self.assertEqual(report["physical_status"], "unknown")
            self.assertTrue(all(v is None for v in report["engines"].values()))
            run.write_review(report, out)
            page = (out / "Kibi-Wave.html").read_text(encoding="utf-8")
            self.assertNotIn("__WAVE_DATA__", page)
            self.assertIn(report["inputs_id"], page)
            self.assertEqual(json.loads((out/"wave.json").read_text())["shortlist"], [25])
            for row in (out/"SHA256SUMS").read_text().splitlines():
                digest, name = row.split()
                self.assertEqual(run.digest(out/name), digest)
            xml = ET.parse(out/"edge-25.xml")
            self.assertEqual(xml.find('.//geom[@name="head"]').get("size"), "0.048 0.032 0.04")

    def test_peak_times_between_grid_points(self):
        cfg = run.settings()
        body = run.assembly(cfg, 25)
        train, wave = map(run.calibrate.read_trace, (run.TRAIN, run.WAVE))
        tracks = run.trajectories(cfg, wave, run.calibrate.fit(train))
        lower = run.timing_window(body, cfg, tracks)["lower_mm"]
        for peak in (0.615, 0.626, 0.683, 0.709):
            for frames in tracks["later"].values():
                for p in frames:
                    yaw = 26*max(0., 1-abs(p.t-peak)/0.34)
                    self.assertGreaterEqual(min(body.gaps(Pose(p.t, p.arm, yaw))), lower)

    def test_unknown_mango_source_is_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            scripts = Path(root) / ".agents/skills/mango/scripts"
            scripts.mkdir(parents=True)
            (scripts/"plan.py").write_text("raise RuntimeError('unexpected import')")
            with self.assertRaisesRegex(ValueError, "pinned Mango"):
                run.pinned.engine(Path(root))

    def test_design_change_propagates(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            result = run.evaluate(run.settings(turn=0, extra_edge=17), out)
            self.assertEqual(len(result["cases"]), 20)
            self.assertTrue((out/"edge-17.xml").exists())
            self.assertLess(result["cases"]["17-fixed"]["synthetic"]["gap_mm"], 0)
            self.assertEqual(result["cases"]["23-together"], result["cases"]["23-fixed"])
            self.assertEqual(result["shortlist"], [24, 25])
