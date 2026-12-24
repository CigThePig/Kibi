"""Checks for the unranked sizing and Cup Test extension to PR 3."""
import csv
import json
from math import atan, degrees
from pathlib import Path
import tempfile
import unittest

import numpy as np

import mass
import offer
from offering import reference as ref
import robot as rb


class Offer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.out = Path(folder.name)
        cls.study = offer.study(cls.out)

    def test_receipt_and_control(self):
        self.assertEqual(self.study, json.loads((ref.DATA/"screen.json").read_text()))
        self.assertEqual((self.out/"grips.svg").read_text(), (ref.DATA/"grips.svg").read_text())
        self.assertEqual(self.study["control"], dict(height_mm=250, straight_arm_mm=70,
                                                   span_mm=60., side_min_deg=-3))
        with (self.out/"sensitivity.csv").open() as stream:
            self.assertEqual(len(list(csv.DictReader(stream))), 216)

    def test_differentiates_height_from_reach(self):
        rows = self.study["reference"]
        photo = [r for r in rows if r["family"] == "photo"]
        self.assertEqual([r["both"] for r in photo], [0, 4, 16, 18])
        self.assertEqual([r["crank_samples"] for r in photo], [176, 303, 360, 360])
        self.assertEqual([r["both"] for r in rows if r["family"] == "fixed110"], [18]*4)
        self.assertLess(next(r for r in rows if r["family"] == "short" and r["height_mm"] == 350)["crank_outer"], 0)
        self.assertTrue(ref.circle(*ref.links(300*ref.ARM/ref.HEIGHT), 70)[-1].all())

    def test_every_crank_point_in_independent_photo_chain(self):
        with (self.out/"crank350.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 360)
        for phase, row in enumerate(rows):
            q = np.zeros(21)
            q[1], q[4] = float(row["shoulder_deg"]), float(row["elbow_deg"])
            p = ref.reconstruction(350, q)
            angle = np.deg2rad(phase)
            np.testing.assert_allclose(p["R_palm"]-p["R_shoulder"],
                                       [0, 75+20*np.cos(angle), -25-20*np.sin(angle)], atol=1e-8)

    def test_reject_unreachable_or_wrong_axis(self):
        self.assertIsNone(offer.solve(55, 55, 0, 115, 0))
        self.assertIsNone(offer.solve(55, 55, 60, 1, 1))
        base = rb.build("L2")
        r, span, links = offer.layout(base, 350, 110)
        self.assertEqual(base.joint("right_front").at[0], 30)
        r.joint("left_side").axis = (0, -1, 0)
        with self.assertRaisesRegex(ValueError, "Bilateral FK"):
            next(offer.gesture(r, span, links))

    def test_shoulder_limits_and_prop_clearance_are_distinct(self):
        for row in self.study["proposals"]:
            self.assertEqual(row["bare"]["torso_gap_mm"], -2)
            self.assertEqual(row["padded"]["torso_gap_mm"], 8)
            self.assertEqual(row["bare"]["valid"], 0)
            self.assertEqual(row["padded"]["valid"], 0)
            self.assertEqual(row["cradle"]["valid"], 36)
            self.assertEqual(row["crank_samples"], 360)
        r, span, links = offer.layout(rb.build("L2"), 350, 110)
        q = offer.solve(*links, (64-span)/2, 90, 35)
        self.assertAlmostEqual(q[1], -7.30, places=2)
        self.assertFalse(offer.allowed(r, q))
        for side, _ in rb.SIDES:
            r.joint(side+"_side").limits = (-25, 126)
        self.assertTrue(offer.allowed(r, q))

    def test_offer_lead_hold_return_and_bilateral_replay(self):
        for row in self.study["proposals"]:
            with (self.out/row["requested"]).open() as stream:
                trace = [{k: float(v) for k, v in p.items()} for p in csv.DictReader(stream)]
            self.assertEqual(len(trace), 601)
            self.assertEqual([p["time_s"] for p in trace], [i/100 for i in range(601)])
            self.assertGreater(trace[90]["yaw_deg"], 0)
            self.assertEqual(trace[100]["forward_mm"], 55)
            self.assertTrue(all(p["forward_mm"] == 90 for p in trace[250:451]))
            self.assertEqual(trace[-1]["forward_mm"], 55)
            self.assertEqual(trace[-1]["yaw_deg"], 0)
            self.assertLess(max(p["error_mm"] for p in trace), 1e-8)

    def test_mass_replacement_and_height_penalty(self):
        for lower in rb.LOWER:
            base = rb.build(lower)
            table = mass.table(base)
            expected = table["total_g"]-sum(table["links"][side+"_arm"]["mass_g"] for side, _ in rb.SIDES)+2*40+20
            short, tall = [p["at_full_extension"][base.id] for p in self.study["proposals"] if p["family"] == "fixed"]
            for row in [short, tall]:
                self.assertAlmostEqual(row["mass_g"], expected, places=4)
                self.assertAlmostEqual(row["tip_deg"], degrees(atan(row["toe_margin_mm"]/row["com_height_mm"])), places=3)
            self.assertGreater(tall["com_height_mm"], short["com_height_mm"])
            self.assertLess(tall["tip_deg"], short["tip_deg"])


if __name__ == "__main__":
    unittest.main()
