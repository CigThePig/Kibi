import csv
import io
import itertools
import math
import unittest

import chart
import sweep


class ShoulderStudy(unittest.TestCase):
    def test_original_search(self):
        with (sweep.DATA / "calibration/search.csv").open(newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 99)
        for pair, row in zip(sweep.GRID, rows, strict=True):
            self.assertEqual(pair, (int(row["height"]), int(row["overhang"])))
            self.assertAlmostEqual(sweep.gap(*pair), float(row["worst"]), places=9)
            self.assertAlmostEqual(max(0, sweep.gap(*pair)), float(row["cad_distance"]), places=6)

    def test_all_tolerance_corners(self):
        # Independent construction from the arm's elevation above horizontal.
        for (h, d), e in itertools.product(sweep.GRID, range(4)):
            a = math.radians(30 + e)
            candidates = [(h+dh)*math.cos(a) - (d+dd)*math.sin(a) - radius
                          for dh, dd, radius in itertools.product((-1, 1), (-1, 1), (6.5, 7.5))]
            self.assertAlmostEqual(sweep.gap(h, d, e), min(candidates), places=9)
        self.assertEqual(sweep.summary()["counts"], [44, 40, 34, 30])

    def test_first_crossings(self):
        for h, d, margin, contact in [(22, 18, 120.396067, 122.505304),
                                      (23, 18, 122.182688, 124.233029)]:
            for value, angle in [(1, margin), (0, contact)]:
                self.assertAlmostEqual(sweep.angle_at(h, d, value), angle, places=5)
                self.assertGreater(sweep.gap(h, d, angle-120.001), value)
                self.assertLess(sweep.gap(h, d, angle-119.999), value)

    def test_interference_and_small_gap_are_distinct(self):
        self.assertLess(sweep.gap(17, 18), 0)  # Deliberate 5 mm drop
        self.assertGreater(sweep.gap(22, 18, 2), 0)
        self.assertLess(sweep.gap(22, 18, 2), 1)
        self.assertLess(sweep.gap(22, 18, 3), 0)
        self.assertGreater(sweep.gap(23, 18, 2), 1)

    def test_out_of_scope(self):
        for args in [(22, 18, -40), (22, 18, float("nan")), (22, 100, 0)]:
            with self.assertRaises(ValueError):
                sweep.gap(*args)

    def test_published_outputs(self):
        stream = io.StringIO()
        sweep.write_grid(stream)
        self.assertEqual(stream.getvalue(), (sweep.DATA / "calibration/gaps.csv").read_text())
        self.assertEqual(chart.chart() + "\n", (sweep.DATA / "calibration/clearance.svg").read_text(encoding="utf-8"))
