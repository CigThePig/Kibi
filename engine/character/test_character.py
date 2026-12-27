"""The drawn character: do its modules come off everywhere, do its parts fit, and are planted faults noticed?"""
from concurrent.futures import ThreadPoolExecutor
import contextlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest import mock

import cadquery as cq
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import agree
import body
import draw
import files
import fitting
import head
import kit
import layout
import servos
import show
from layout import MODULES, Layout
import audit
import blocks
import mass
import moving
import plant as pl
import recipe
import replay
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

    def test_the_drawn_hand_is_where_the_moves_think_the_palm_is(self):
        """The forearm was always drawn for an arm of 110 mm. With 160 the moves held the cup 10 mm beyond the fingertips."""
        ends = {}
        for arm in (98, 110, 160):
            c = size.load("character", ["legs=stand", f"arm_mm={arm}"])
            with mock.patch.object(body, "shapes", lambda robot: ([], [])):        # nothing has to be drawn for that
                robot = body.drawn(c)
            hand = next(p for p in layout.draw(draw.Inputs(body.wanted(c, "arm")), "arm") if p.name == "right hand").shape.BoundingBox()
            ends[arm] = round(robot.tip[1][2]-hand.zmin, 3), round(hand.zmax-robot.tip[1][2], 3)
            with self.subTest(arm):
                self.assertEqual(robot.dims["arm"], (arm/2, max(arm/2, 55.)))      # half of a short arm has no room for the servo and the hand
                self.assertEqual(robot.tip[1][2], -robot.dims["arm"][1])
        self.assertEqual(len(set(ends.values())), 1, ends)
        self.assertGreater(min(ends[110]), 10)

    def test_a_step_file_is_added_with_all_its_solids(self):
        """Of several shapes side by side only the first was taken. It was weighed, simulated and exported, so every check agreed."""
        design = size.DESIGN
        cube, far, sheet = kit.box((-5, -5, -5), (5, 5, 5)), kit.box((25, -5, -5), (35, 5, 5)), cq.Face.makePlane(5, 5, (0, 0, 40))

        def written(name, *shapes):
            w = STEPControl_Writer()
            for s in shapes:
                w.Transfer(s.wrapped, STEPControl_AsIs)
            w.Write(str(Path(d)/name))
            return dict(name="lamp", link="torso", file=name, at=[0, 80, -30], turn_deg=90)
        with tempfile.TemporaryDirectory() as d, mock.patch.object(size, "DESIGN", Path(d)):
            for f in Path(design).glob("*.json"):
                shutil.copy(f, d)
            for name, shapes, solids in (("one.step", [cube], 1), ("side by side.step", [cube, far], 2), ("group.step", [cq.Compound.makeCompound([cube, far])], 2)):
                with self.subTest(name):
                    robot = with_added(written(name, *shapes))
                    part = next(r for r in body.solids(robot) if r.name == "lamp")
                    self.assertEqual(len(part.shape.Solids()), solids)
                    self.assertAlmostEqual(part.shape.Volume(), 1000*solids, 3)
                    self.assertAlmostEqual(next(s[0] for _, n, _, s, _ in robot.shapes if n == "torso lamp")[:, 1].max(), 80+(35 if solids > 1 else 5), 3)
                    self.assertAlmostEqual(mass.table(robot)["total_g"]-mass.table(body.build(["character"]))["total_g"], part.mass, 6)
            for name, shapes in (("loose.step", [cube, sheet]), ("only a sheet.step", [sheet])):
                with self.subTest(name), self.assertRaisesRegex(ValueError, "do not close to a solid"):
                    with_added(written(name, *shapes))
            with self.assertRaisesRegex(ValueError, "there is no lost.step"):
                with_added(dict(name="lamp", link="torso", file="lost.step"))

    def test_no_part_of_an_arm_or_a_leg_sticks_out_of_its_outlines(self):
        """The outlines ended 99 mm below a joint. With arm_mm=240 the hands had none and passed through everything."""
        whole = body.build(["character"])
        for arm in (98, 110, 240):
            c = size.load("character", ["legs=stand", f"arm_mm={arm}"])
            drawn = [dict({k: getattr(p, k) for k in layout.FIELDS}, mesh=kit.mesh(p.shape)) for p in layout.draw(draw.Inputs(body.wanted(c, "arm")), "arm")]
            if arm == 110:                                      # and here the rest of the body
                c, drawn = whole.dims["config"], body.outlines(whole)
            with mock.patch.object(body, "outlines", lambda robot: drawn):
                robot = body.drawn(c)
            hulls = {}
            for link, name, _, (_, _, normals, offsets), _ in robot.shapes:
                hulls.setdefault(link, {})[name] = normals, offsets
            with self.subTest(arm):
                self.assertTrue({"right hand", "left hand", "right elbow drive"} <= {name for rows in hulls.values() for name in rows})
                for p in drawn:
                    if p["kind"] in ("cosmetic", "provisional") or p["link"].endswith("_carrier"):
                        continue
                    v = np.asarray(p["mesh"][0])
                    v = v[v[:, 2] <= 0] if p["link"].endswith("_upper") else v[v[:, 2] >= robot.dims["sole_z"]+body.FLOOR] if p["link"].endswith("_foot") else v
                    out = np.min([(v@n.T-o).max(1) for n, o in hulls[p["link"]].values()], axis=0) if len(v) else np.zeros(1)
                    self.assertLess(out.max(), 1e-6, p["name"])

    def test_a_stand_is_as_long_and_as_wide_as_asked(self):
        """The drawn stand was turned by a quarter: sizing said how far it can tip, and the trials stood it on the other side."""
        asked = ["character", "legs=stand", "stand_mm=[180,80]"]
        drawn, blocks = body.build(asked), rb.build(config=[*asked, "body=blocks"])
        for robot in (drawn, blocks):
            with self.subTest(robot.dims["config"]["body"]):
                f = robot.dims["foot"]
                self.assertEqual((float(np.ptp(f["y"])), 2*float(np.ptp(f["x"]))), (180., 80.))
        plate = [r.shape.BoundingBox() for r in body.solids(drawn) if r.module == "stand"]
        self.assertEqual([round(max(getattr(b, k+"max") for b in plate)-min(getattr(b, k+"min") for b in plate), 3) for k in "yx"], [180, 80])

    def test_an_added_part_is_weighed_simulated_and_kept_from_touching(self):
        whole, more = body.build(["character"]), with_added(CREAM)
        a, b = mass.table(whole), mass.table(more)
        self.assertAlmostEqual(b["total_g"]-a["total_g"], 5, 6)
        self.assertIn("right arm right shoulder light", [n for _, n, *_ in more.shapes])
        self.assertAlmostEqual((pl.Plant(more, b, {}).m.body_mass.sum()-pl.Plant(whole, a, {}).m.body_mass.sum())*1e3, 5, 3)
        with self.assertRaises(ValueError):
            with_added(dict(CREAM, link="tail"))
        for link in whole.links:                                # parts on a shoulder carrier had weight but no shape to collide with
            with self.subTest(link):
                robot = with_added(dict(name="stick", link=link, box=[4, 4, 4], at=[0, 0, 20], mass_g=1))
                own = [n for at, n, *_ in robot.shapes if at == link and n.endswith(" stick")]
                self.assertTrue(own)
                self.assertTrue(any(own[0] in pair for pair in robot.clear_of), "nothing is checked against it")
        long = with_added(dict(name="stick", link="right_carrier", box=[4, 4, 70], at=[2, 0, 45], mass_g=1))
        self.assertIn(("right arm stick", "head"), long.clear_of)
        self.assertNotIn("torso", {n for pair in long.clear_of if "right arm stick" in pair for n in pair})
        table, touched = mass.table(long), set()
        p = pl.Plant(long, table, {})
        for angle in range(-60, 111, 5):
            p.place({**rb.rest(long), **rb.rest_upper(long), "right_front": float(angle), "yaw": 45.})
            touched |= {frozenset(pair) for pair in p.feet()[2]}
        self.assertTrue([t for t in touched if "right arm stick" in t], "the simulator lets it pass through the head")
        self.assertTrue({("right arm stick", "right forearm"), ("right arm stick", "right shin")} <= set(long.clear_of), "nothing keeps it from its own forearm")
        with self.assertRaisesRegex(ValueError, "unknown mass"):                    # was drawn as solid plastic without a word
            body.solids(with_added(dict(CREAM, mass=5)))
        inside = with_added(dict(CREAM, name="lost box", link="torso", at=[0, 0, -30]))
        self.assertTrue(any("lost box" in v for v in fitting.at_rest(fitting.parts(inside), inside)), "a part inside another went unseen")

    def test_a_part_on_the_torso_or_a_foot_meets_the_legs_and_the_floor(self):
        """The simulator let a shin pass through a part on the torso, because no pair of torso and leg was on its list."""
        robot = with_added(dict(name="keel", link="torso", box=[8, 6, 90], at=[26, 58, -150], mass_g=5), dict(name="spur", link="right_foot", box=[4, 6, 4], at=[0, -24, self.sole(-1.)], mass_g=1),
                           dict(name="tab", link="left_foot", box=[4, 6, 4], at=[0, -24, self.sole(.8)], mass_g=1), dict(name="pad", link="left_foot", box=[4, 6, 4], at=[8, -24, self.sole(0.)], mass_g=1))
        p, seen = pl.Plant(robot, mass.table(robot), {}), {}
        for angle in (0., 60.):
            p.place({**rb.rest(robot), **rb.rest_upper(robot), "right_hip_pitch": angle, "right_knee": -20.})
            seen[angle] = {frozenset(pair) for pair in p.feet()[2] if "torso keel" in pair}
        p.place({**rb.rest(robot), **rb.rest_upper(robot)})     # what sticks out under a sole was cut off and passed through the floor
        self.assertEqual({frozenset(pair) for pair in p.feet()[2]}, {frozenset(("floor", "right shoe spur"))})
        self.assertFalse(seen[0.])
        self.assertTrue([t for t in seen[60.] if t & {"right thigh", "right shin"}], seen)
        self.assertIn(("floor", "left shoe tab"), robot.clear_of)                # it touches when the foot tips
        self.assertNotIn(("floor", "left shoe pad"), robot.clear_of)             # level with the sole
        plain = body.build(["character"]).clear_of
        self.assertEqual([p for p in robot.clear_of if not {"torso keel", "right shoe spur", "left shoe tab", "left shoe pad"} & set(p)], plain)

    def test_outlines_that_share_space_at_rest_are_left_to_fit(self):
        """An outline is rounder than its part. If two of them overlap all the time, only the real parts can tell whether something is wrong."""
        whole = body.build(["character"])
        hips = next(s[0] for _, n, _, s, _ in whole.shapes if n == "torso hips").mean(0)
        q, p = rb.frames(whole, rb.rest(whole))["right_thigh"]
        for spot, listed in ((hips, False), (hips-[0, 0, 60], True)):
            robot = with_added(dict(name="wedge", link="right_thigh", box=[3, 3, 3], at=list(q.T@(spot-p)), mass_g=1))
            with self.subTest(listed=listed):
                self.assertEqual(any({"right leg wedge", "torso hips"} == set(v) for v in robot.clear_of), listed)
                if not listed:
                    self.assertTrue(any("wedge" in v for v in fitting.at_rest(fitting.parts(robot), robot)))

    @staticmethod
    def sole(above):
        """Middle of a 4 mm high part on a foot whose lower end is this far above the sole."""
        return body.build(["character"]).dims["sole_z"]+2+above

    def test_the_second_opinion_agrees_and_notices_a_lost_part(self):
        robot = body.build(["character"])
        self.assertTrue(audit.job(dict(config=["character"]))["ok"])
        table = mass.table(robot)
        self.assertAlmostEqual(table["total_g"], sum(r.mass for r in body.solids(robot)), 6)


class Battery(unittest.TestCase):
    """Kibi can also run from a cable, or on a small pack."""

    def test_a_body_without_a_battery_or_with_a_small_one_can_be_drawn(self):
        """Below 11 g the opening in front of the battery had a negative height and nothing was drawn. A battery of 0 g was still on the list of parts."""
        for grams in (0, 5):
            robot = body.build(["character", f"battery_g={grams}"])
            rows = body.solids(robot)
            with self.subTest(grams=grams):
                self.assertEqual([r.mass for r in rows if r.name == "battery"], [grams]*bool(grams))
                self.assertTrue(audit.pieces(robot, rows)["ok"])
                self.assertFalse([r.name for r in rows if r.link == "torso" and r.kind != "cosmetic" and not files.solid_mesh(r).is_watertight])


class History(unittest.TestCase):
    """A body must come out the same whatever was drawn, weighed or changed before it."""

    MODIFIED = ("without=torso shell,arm shells", "servos.elbow=SC09")

    @staticmethod
    def everything(changes=()):
        """All that other tools take from a body, in a form that can be compared exactly."""
        robot = body.build(["character", *changes])
        table = mass.table(robot)
        table.pop("fingerprint")
        parts = [(json.dumps({k: p[k] for k in body.FIELDS}, sort_keys=True), *(m.tobytes() for m in p["mesh"])) for p in body.outlines(robot)]
        solids = [(r.name, r.module, r.mass, round(r.shape.Volume(), 6)) for r in body.solids(robot)]
        return dict(parts=parts, solids=solids, table=json.dumps(table, sort_keys=True), simulator=pl.xml(robot, mass.table(robot), {}), printed=[r[0] for r in solids if r[1]])

    def same(self, a, b, about):
        for k in a:
            self.assertEqual(a[k], b[k], f"{k}: {about}")

    def test_from_an_empty_cache_no_earlier_or_simultaneous_build_changes_a_body(self):
        """This was wrong once: a build without the torso shell left a torso without a shell behind, and the next standard body got it.
        Only the torso is drawn here, in three empty caches at once."""
        standard, bare, heavy = [], ["without=torso shell"], ["battery_g=90"]

        def torso(cache, changes):
            robot = SimpleNamespace(dims=dict(config=size.load("character", changes)))
            return [(row, *(m.tobytes() for m in mesh)) for _, _, row, mesh in body.saved(robot, cache)]
        with tempfile.TemporaryDirectory() as d, mock.patch.object(body, "GROUPS", {"torso": body.GROUPS["torso"]}), ThreadPoolExecutor(4) as crew:
            one, two, three = (Path(d)/n/"drawings" for n in ("one", "two", "three"))
            after = lambda cache, *orders: [torso(cache, changes) for changes in orders]
            bare_first, standard_first = crew.submit(after, one, bare, standard, bare), crew.submit(after, two, standard, bare, standard)
            together = [crew.submit(torso, three, changes) for changes in (bare, standard, heavy)]
            found = dict(bare_first=bare_first.result(), standard_first=standard_first.result(), together=[f.result() for f in together])
        whole, empty = found["standard_first"][:2]
        shell = [row["name"] for row, *_ in whole if row["module"] == "torso shell"]
        self.assertGreater(len(shell), 1)
        self.assertEqual([p for p in whole if p[0]["name"] not in shell], empty)
        self.assertEqual(found["bare_first"], [empty, whole, empty])
        self.assertEqual(found["standard_first"], [whole, empty, whole])
        self.assertEqual(found["together"][:2], [empty, whole])
        self.assertNotEqual(found["together"][2], whole)

    def test_changing_back_and_forth_gives_the_same_body_every_time(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.object(mass, "CACHE", Path(d)):
            whole, bare = self.everything(), self.everything(self.MODIFIED)
            self.same(self.everything(), whole, "standard again")
            self.same(self.everything(self.MODIFIED), bare, "modified again")
        self.assertNotEqual(whole["table"], bare["table"])

    def test_bodies_with_the_same_parts_share_weights_but_not_a_name(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.object(mass, "CACHE", Path(d)):
            a, b = (mass.table(body.build(["character", *w])) for w in ([], ["control.roll_p=0.3"]))
            self.assertEqual(len(list(Path(d).iterdir())), 1)
        self.assertEqual(a["links"], b["links"])
        self.assertNotEqual(a["id"], b["id"])

    def test_the_name_of_a_drawing_holds_every_choice_file_and_tool(self):
        a = body.build(["character"])
        self.assertEqual({g for g in body.GROUPS if body.key(a, g) != body.key(body.build(["character", "without=torso shell,bow"]), g)}, set())
        self.assertEqual({g for g in body.GROUPS if body.key(a, g) != body.key(body.build(["character", "eyes=printed"]), g)}, {"head"})
        for g in body.GROUPS:
            before, about = body.key(a, g), json.loads(body.made_from(a, g))
            for k in about["inputs"]:
                changed = json.loads(json.dumps(about["inputs"]))
                changed[k] = "something else"
                with self.subTest(g, choice=k), mock.patch.object(body, "inputs", lambda *_: changed):
                    self.assertNotEqual(body.key(a, g), before)
            for f in about["files"]:
                with self.subTest(g, file=f), mock.patch.object(recipe, "digests", lambda files: {**about["files"], f: "edited"}):
                    self.assertNotEqual(body.key(a, g), before)
            with self.subTest(g, tool="another CAD kernel"), mock.patch.object(recipe, "tools", lambda: {**about["tools"], "cadquery-ocp": "0"}):
                self.assertNotEqual(body.key(a, g), before)

    def test_every_weight_depends_on_the_whole_recipe(self):
        for build in (dict(config=["character"]), dict(config=["six"]), dict(lower="L10")):
            robot = rb.build(**build)
            before, real = mass.fingerprint(robot), recipe.digests
            for f in ("engine/whole-body/cad.py", "engine/shoulder/solids.py", "engine/shoulder/design.py", *["engine/character/extras.py"]*("config" in build)):
                with self.subTest(build, file=f), mock.patch.object(recipe, "digests", lambda files: {**real(files), **({f: "edited"} if f in files else {})}):
                    self.assertNotEqual(mass.fingerprint(robot), before)
            with self.subTest(build, tool="another CAD kernel"), mock.patch.object(recipe, "tools", lambda: {}):
                self.assertNotEqual(mass.fingerprint(robot), before)

    def test_a_drawing_that_uses_something_unnamed_stops(self):
        c = size.load("character", ["legs=stand"])
        known = body.wanted(c, "torso")
        with self.assertRaisesRegex(ValueError, "asks for eyes"):
            _ = Layout(draw.Inputs(known)).eyes
        with self.assertRaisesRegex(ValueError, "asks for battery_g"):
            layout.draw(draw.Inputs({k: v for k, v in known.items() if k != "battery_g"}), "torso")
        with tempfile.TemporaryDirectory() as d:                                                        # the leg of a bust has no parts, so this takes no time to draw
            files = [f for f in body.sources("leg") if not f.endswith("bay.py")]
            done = subprocess.run([sys.executable, str(body.HERE/"draw.py")], input=json.dumps(dict(group="leg", inputs=body.wanted(c, "leg"), files=files, made_from="", folder=d)), text=True, capture_output=True)
            self.assertNotEqual(done.returncode, 0)
            self.assertIn("uses engine/character/bay.py", done.stderr)
            self.assertFalse((Path(d)/"parts.json").exists())

    def test_a_damaged_drawing_is_drawn_again(self):
        robot = SimpleNamespace(dims=dict(config=size.load("character", ["legs=stand"])))
        with tempfile.TemporaryDirectory() as d, mock.patch.object(body, "GROUPS", {"leg": body.GROUPS["leg"]}):
            cache = Path(d)/"drawings"
            folder = body.drawn_groups(robot, cache)["leg"]
            good = (folder/"mesh.npz").read_bytes()
            for fault in (lambda: (folder/"mesh.npz").unlink(), lambda: (folder/"mesh.npz").write_bytes(good[:-5]), lambda: (folder/"parts.json").write_text("[]"),
                          lambda: (folder/"parts.json").write_text((folder/"parts.json").read_text().replace("hip_spacing_mm", "hip_spacing"))):
                fault()
                self.assertEqual(body.drawn_groups(robot, cache)["leg"], folder)
                self.assertEqual((folder/"mesh.npz").read_bytes(), good)
                self.assertTrue(body.sound(folder, body.made_from(robot, "leg")))

    def test_the_cache_forgets_old_drawings_but_none_in_use(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.object(body, "KEEP", 2):
            cache = Path(d)/"drawings"
            for name, hours in (("new", 0), ("used", .5), ("recent", .9), ("old", 5)):
                (cache/name).mkdir(parents=True)
                (cache/name/"parts.json").write_text("[]", encoding="utf-8")
                when = time.time()-3600*hours
                os.utime(cache/name, (when, when))
            body.tidy_up(cache)
            self.assertEqual({f.name for f in cache.iterdir()}, {"new", "used", "recent"})


class Outlines(unittest.TestCase):
    def test_the_simulated_shapes_enclose_the_real_parts(self):
        robot = body.build(["character"])
        ground = robot.dims["sole_z"]
        by = {}
        for link, name, kind, (_, _, n, off), _ in robot.shapes:
            self.assertEqual(kind, "hull")
            by.setdefault(link, []).append((np.asarray(n), np.asarray(off)))
        for p in body.outlines(robot):
            if p["kind"] in ("cosmetic", "provisional") or p["link"].endswith("_carrier") and p["module"] != "added":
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
    """The body as it is, and faults planted in it that an earlier version of these checks did not see."""

    @classmethod
    def setUpClass(cls):
        cls.robot = body.build(["character"])
        cls.rows = fitting.parts(cls.robot)

    def only(self, robot, *names):
        """Just these parts of a body, which is quicker."""
        rows = fitting.parts(robot, lambda p: p.name in names)
        self.assertEqual({p.name for p in rows}, set(names))
        return rows

    def test_nothing_overlaps_at_rest_and_a_shifted_part_is_noticed(self):
        self.assertEqual([p.name for p in self.rows if not p.closed], [])
        self.assertEqual(fitting.at_rest(self.rows, self.robot), [])
        frames = rb.frames(self.robot, rb.rest(self.robot))
        near = [r for r in self.rows if r.link in ("right_upper", "right_forearm")]
        q, p = frames["right_forearm"]
        self.assertTrue(fitting.touching(near, {**frames, "right_forearm": (q, p+q@np.array([0, 0, 1.5]))}, lambda a, b: a != b), "a forearm 1.5 mm too high went unseen")

    def test_an_overlap_is_judged_by_its_depth_and_not_by_its_volume(self):
        """A corner 0.7 mm inside another part shares only 0.3 mm3. The old limit of 0.6 mm3 let that pass, and with it a hip fork that rubbed on the torso shell."""
        block = dict(name="block", link="head", box=[10, 10, 10], at=[0, 0, 200], mass_g=1)
        for by, seen in ((.7, True), (.12, True), (.05, True), (.02, False), (-.2, False)):
            corner = with_added(block, dict(block, name="corner", at=[10-by, 10-by, 210-by]))
            flat = with_added(block, dict(block, name="flat", at=[0, 0, 210-by]))
            for robot, name in ((corner, "corner"), (flat, "flat")):
                with self.subTest(name, by=by):
                    self.assertEqual(bool(fitting.at_rest(self.only(robot, "block", name), robot)), seen)

    def test_an_elbow_stops_where_its_parts_meet(self):
        near = lambda p: p.link in ("right_upper", "right_forearm")
        free = fitting.sweep(self.rows, self.robot, "right_elbow", only=near)["free"]
        self.assertEqual(free, tuple(map(float, self.robot.joint("right_elbow").limits)))
        wide = body.build(["character", "limits.elbow=[0, 170]"])
        far = fitting.sweep(self.rows, wide, "right_elbow", only=near)
        self.assertLess(far["free"][1], 165)
        self.assertTrue(far["stopped_by"][1])

    def test_a_body_on_a_stand_is_not_asked_to_use_its_legs(self):
        """fit stopped with an error for every body on a stand, because it can neither shift its weight nor dip."""
        stand = body.build(["character", "legs=stand"])
        self.assertEqual((fitting.asked_of(stand), fitting.asked_of(self.robot)), (["hello", "offer"], ["shift", "bend", "hello", "offer"]))
        for trial in fitting.asked_of(stand):
            with self.subTest(trial):
                self.assertTrue(fitting.along(stand, trial, self.only(stand, "right hand", "left hand"), neighbours=False)["reached"])

    def test_two_thin_parts_that_pass_between_two_looks_are_found(self):
        """0.4 mm wide, 20 mm from the elbow: they share space for 2 deg only, between the 5 deg steps of the old sweep."""
        a, at = np.radians(37.5), self.robot.joint("right_elbow").at
        fixed = dict(name="right pin", link="right_upper", box=[.4, .4, .4], at=[40, 20*np.sin(a)+at[1], at[2]-20*np.cos(a)], mass_g=.1)
        robot = with_added(fixed, dict(fixed, name="right needle", link="right_forearm", at=[40, 0, -20]))
        rows, rest = self.only(robot, "right pin", "right needle"), rb.rest(robot)
        self.assertFalse([d for d in range(10, 116, 5) if fitting.touching(rows, rb.frames(robot, {**rest, "right_elbow": float(d)}))])
        found = fitting.sweep(rows, robot, "right_elbow")
        self.assertAlmostEqual(found["free"][1], 36.3, delta=.4)
        self.assertEqual(set(found["stopped_by"][1][0][1:3]), {"right pin", "right needle"})
        self.assertTrue(fitting.wrong(dict(open=[], rest=[], travel=[found], paths=[], poses=dict(meet={}, poses=0))))

    def test_parts_far_from_a_joint_are_compared_too(self):
        """What was more than 250 mm along the axis of the elbow, or 1 m away from it, was cut off before the comparison, and nothing said so."""
        a, at = np.radians(37.5), self.robot.joint("right_elbow").at
        for x, r in ((300, 20), (-1200, 20), (40, 1500)):
            fixed = dict(name="right pin", link="right_upper", box=[.4, .4, .4], at=[x, r*np.sin(a)+at[1], at[2]-r*np.cos(a)], mass_g=.1)
            robot = with_added(fixed, dict(fixed, name="right needle", link="right_forearm", at=[x, 0, -r]))
            with self.subTest(along=x, away=r):
                found = fitting.sweep(self.only(robot, "right pin", "right needle"), robot, "right_elbow")
                self.assertAlmostEqual(found["free"][1], 37.5, delta=1.6)
                self.assertEqual(set(found["stopped_by"][1][0][1:3]), {"right pin", "right needle"})
                self.assertTrue({"right arm right pin", "right arm right needle"} <= {name for _, name, *_ in robot.shapes})

    def test_a_proved_gap_is_never_larger_than_the_real_one(self):
        """Two parts that pass 1 mm from each other: what is said about the whole way is compared with looks every 0.02 deg."""
        at = self.robot.joint("right_elbow").at
        still = dict(name="right pin", link="right_upper", box=[3, 1, 1], at=[40, 21+at[1], at[2]-9], mass_g=.1)
        robot = with_added(still, dict(still, name="right needle", link="right_forearm", at=[43.6, 0, -23]))
        rows, rest = self.only(robot, "right pin", "right needle"), rb.rest(robot)
        path = moving.Path(robot, [rest, {**rest, "right_elbow": 115.}])
        found = moving.follow(moving.Scene(robot, rows), path)
        gap = lambda t: (lambda f: rows[0].placed(f[rows[0].link])[0].min_gap(rows[1].placed(f[rows[1].link])[0], 9.))(path.frames(t))
        true = min(gap(t) for t in np.linspace(0, 1, 5000))
        self.assertFalse(found["hits"] or found["only_looked"])
        self.assertLessEqual(found["floor"], true+1e-6)
        self.assertGreater(found["floor"], moving.MOVE-1e-6)
        self.assertGreaterEqual(found["nearest"]["moving"][0], true-moving.SURE-1e-6)

    def test_the_compared_meshes_are_as_close_to_the_drawing_as_the_gaps_assume(self):
        """They were said to be within 0.03 mm and were up to 0.078 mm off, more than the smallest gap that counts."""
        rough, close = ({s.name: s for s in f(self.robot)} for f in (body.solids, body.compared))
        self.assertEqual(moving.SURE, 2*kit.OFF)

        def off(part):
            """How far the middles of edges and triangles are from the drawn surface. The corners lie on it."""
            p, f = part.mesh
            spots = np.concatenate([p[f].mean(1), *(p[f[:, [i, i-1]]].mean(1) for i in range(3))])
            skin = BRepExtrema_DistShapeShape()
            skin.LoadS1(cq.Compound.makeCompound(rough[part.name].shape.Faces()).wrapped)
            far = []
            for q in spots[::max(1, len(spots)//250)]:
                skin.LoadS2(cq.Vertex.makeVertex(*map(float, q)).wrapped)
                skin.Perform()
                far.append(skin.Value())
            return max(far)
        for name in ("right hand", "right heel cup", "right forearm shell", "right shoulder block"):
            with self.subTest(name):
                self.assertLess(off(close[name]), kit.OFF)
        self.assertGreater(off(rough["right hand"]), 2*kit.OFF, "the meshes to look at would do now")

    def test_a_small_gap_between_two_looks_is_not_passed_over(self):
        """Two looks at 0.25 mm and 0.25 mm of travel between them: the gap may be half that in the middle, and the check went on without a word."""
        class Dip(moving.Pair):
            def travel(self, a, b):
                return .25*(b-a)

            def gap(self, t, enough):
                return min(enough, self.low+.25*abs(t-.5))
        for low, close in ((.125, True), (.19, True), (.21, False)):
            pair = Dip(("a", "b"), ("x", "y"), None, None, None, None, moving.MOVE)
            pair.low = low
            with self.subTest(low=low):
                found = pair.follow(0., 1.)
                self.assertEqual(moving.too_close(found, moving.MOVE) is not None, close)
                self.assertLessEqual(found["floor"], low+1e-9)
                self.assertTrue(close or found["floor"] >= moving.MOVE)

    def test_a_move_that_turns_back_between_two_looks_is_judged_by_its_closest_point(self):
        """A bead on the forearm heads straight for one on the upper arm and turns back just before it. Each look saw 0.2 mm or more, and the turning point went unmentioned."""
        at, r, ahead = self.robot.joint("right_elbow").at, 23., np.radians(80)
        still = dict(name="right bead", link="right_upper", ball=2, at=[40, r*np.sin(ahead)+at[1], at[2]-r*np.cos(ahead)], mass_g=.1)
        robot = with_added(still, dict(still, name="right clapper", link="right_forearm", at=[40, 0, -r]))
        rows, rest = self.only(robot, "right bead", "right clapper"), rb.rest(robot)
        scene = moving.Scene(robot, rows)
        for gap, close in ((.15, True), (.18, True), (.26, False)):
            turn = float(np.degrees(ahead-2*np.arcsin((2+gap)/2/r)))
            for start in np.arange(20, 25, .5):                 # so that the turning point lies somewhere else between two looks each time
                path = moving.Path(robot, [{**rest, "right_elbow": float(a)} for a in (start, turn, start)])
                with self.subTest(gap=gap, start=start):
                    found = moving.follow(scene, path)
                    self.assertFalse(found["hits"] or found["only_looked"])
                    self.assertEqual(bool(found["close"]), close)

    def test_a_part_that_is_hit_between_two_steps_of_a_recorded_move_is_found(self):
        """Only every fifth row of a recording was kept as a pose. What a joint did in between counted as travel, but its poses were gone."""
        at, r, ahead = self.robot.joint("right_elbow").at, 23., np.radians(40)
        still = dict(name="right bead", link="right_upper", ball=2, at=[40, r*np.sin(ahead)+at[1], at[2]-r*np.cos(ahead)], mass_g=.1)
        robot = with_added(still, dict(still, name="right clapper", link="right_forearm", at=[40, 0, -r]))
        rows = self.only(robot, "right bead", "right clapper")

        table = mass.table(robot)
        rec = fitting.trials.run(robot, table, fitting.trials.motion(robot, table, "shift", None, robot.exp))

        def twitch(row, angle):
            q = rec["qpos"].copy()
            q[row, rec["joints"]["right_elbow"]] = np.radians(angle)
            return lambda *a, **k: dict(rec, qpos=q)
        for row in (502, 505):
            for angle, hit in ((40, True), (20, False)):
                with self.subTest(row=row, angle=angle), mock.patch.object(fitting.trials, "run", twitch(row, angle)):
                    found = fitting.along(robot, "shift", rows, True)
                    self.assertTrue(found["reached"])
                    self.assertEqual({v[1:3] for v in found["overlaps"]}, {("right clapper", "right bead")} if hit else set())

    def test_parts_that_touch_on_the_path_of_a_move_are_reported(self):
        """Too close to prove anything, and too shallow for an overlap: that was written down for a move, but it was no fault."""
        frames, elbow = rb.frames(self.robot, rb.rest(self.robot)), 10.
        q, p = frames["right_forearm"]
        spot = q@np.array([40, 0, -23.])+p
        turn, origin = frames["head"]
        for gap, fits in ((.01, False), (.4, True)):
            robot = with_added(dict(name="lamp", link="head", ball=2, at=list(turn.T@(spot+[2+gap, 0, 0]-origin)), mass_g=.1), dict(name="right button", link="right_forearm", ball=2, at=[40, 0, -23], mass_g=.1))
            rows, rest = self.only(robot, "lamp", "right button"), rb.rest(robot)
            self.assertEqual(rest["right_elbow"], elbow)
            found = fitting.through(robot, rows, moving.Path(robot, [rest, {**rest, "right_elbow": 40.}]))
            with self.subTest(gap=gap):
                self.assertFalse(found["overlaps"])
                said = fitting.wrong(dict(open=[], rest=[], travel=[], paths=[dict(found, trial="a move", reached=True)], poses=dict(meet={}, poses=0)))
                self.assertEqual([w.split(":")[0] for w in said], [] if fits else ["a move"])

    def test_a_small_gap_within_what_is_asked_is_not_hidden_by_a_smaller_one_beyond(self):
        """One hip alone turns on until it hits something. Only its very smallest gap was kept, and that one lies where nobody asks it to go."""
        joint, r = self.robot.joint("right_hip_roll"), 40.
        limit = fitting.ALONE[1]
        for gap, fits in ((.15, False), (.35, True)):
            ahead = np.radians(limit)+2*np.arcsin((2+gap)/2/r)
            way = rb.rotation(joint.axis, np.degrees(ahead))
            robot = with_added(dict(name="post", link="torso", ball=2, at=list(np.array(joint.at)+way@[0, 60, -r]), mass_g=.1), dict(name="right knob", link=joint.child, ball=2, at=[0, 60, -r], mass_g=.1))
            found = fitting.sweep(self.only(robot, "post", "right knob"), robot, "right_hip_roll")
            with self.subTest(gap=gap):
                self.assertTrue(limit < found["free"][1] < joint.limits[1])
                self.assertEqual({v[1:3] for v in found["stopped_by"][1]}, {("right knob", "post")})
                said = fitting.wrong(dict(open=[], rest=[], travel=[found], paths=[], poses=dict(meet={}, poses=0)))
                self.assertEqual(not said, fits, said)

    def test_a_simulation_that_broke_off_proves_no_path(self):
        """MuJoCo starts over when it blows up, and what it had written down looked like a whole move."""
        real = fitting.trials.run

        def upset(p, i):
            if i == 3000:
                p.d.qpos[-3:] = np.nan
        rows = [p for p in self.rows if p.link in ("right_foot", "left_foot")]
        with tempfile.TemporaryDirectory() as folder, contextlib.chdir(folder), mock.patch.object(fitting.trials, "run", lambda *a, **k: real(*a, **k, sabotage=upset)):
            found = fitting.along(self.robot, "offer", rows, True)
        self.assertFalse(found["reached"])
        said = fitting.wrong(dict(open=[], rest=[], travel=[], paths=[found], poses=dict(meet={}, poses=0)))
        self.assertTrue(any("broke off" in w for w in said), said)

    def drum(self, radius, gap):
        """A round part that turns with the head, and a block on the torso that far from it, whatever the angle."""
        z = self.robot.joint("yaw").at[2]
        robot = with_added(dict(name="drum", link="head", cylinder=[2*radius, 6], at=[0, 0, 40], mass_g=1), dict(name="block", link="torso", box=[4, 40, 4], at=[radius+gap+2, 0, 40+z], mass_g=1))
        return self.only(robot, "drum", "block"), robot

    def test_a_gap_is_never_given_larger_than_it_is_drawn(self):
        for radius, gap, fits in ((30, .19, False), (30, .24, True), (21.3, .1, False), (47, .19, False)):
            with self.subTest(radius=radius, gap=gap):
                rows, robot = self.drum(radius, gap)
                found = fitting.sweep(rows, robot, "yaw")
                self.assertEqual(found["free"], (-45, 45))
                self.assertLessEqual(found["nearest"]["moving"][0], gap+.005)              # rounded to 0.01
                self.assertEqual(bool(found["close"]), not fits)

    def test_a_gap_on_the_border_of_two_rings_is_measured(self):
        """Parts were cut into rings around the joint. One that ended just inside a border was never compared with one that began just outside."""
        for border in moving.RINGS[2:4]:
            with self.subTest(border=border):
                rows, robot = self.drum(border-.05, .1)
                found = fitting.sweep(rows, robot, "yaw")
                self.assertTrue(found["close"])
                self.assertLessEqual(found["close"][0][0], .1)

    def test_an_overlap_of_a_sixteenth_of_a_millimetre_is_found(self):
        """Two parts were allowed 0.08 mm, for meshes that were not that good."""
        for deep, seen in ((.06, True), (0., False)):
            robot = with_added(dict(name="disc", link="torso", cylinder=[40, 6], at=[0, 0, 300], mass_g=1), dict(name="slab", link="torso", box=[4, 60, 4], at=[22-deep, 0, 300], mass_g=1))
            rows = self.only(robot, "disc", "slab")
            with self.subTest(deep=deep):
                self.assertEqual(bool(fitting.at_rest(rows, robot)), seen)

    def test_a_part_on_the_left_arm_only_is_found_on_the_left(self):
        """The old check turned the joints of the right side and took the left for its mirror image."""
        bag = dict(name="left bag", link="left_upper", box=[14, 14, 14], at=[0, 27, -24], mass_g=10)
        robot = with_added(bag)
        rows = fitting.parts(robot, lambda p: p.link in ("left_upper", "left_forearm", "left_carrier"))
        self.assertEqual({n for n, _ in fitting.turning(robot)}, {j.name for j in robot.joints if not j.fixed})
        plain = [p for p in rows if p.name != "left bag"]
        self.assertEqual(fitting.sweep(plain, robot, "left_elbow")["free"][1], 115)
        found = fitting.sweep(rows, robot, "left_elbow")
        self.assertLess(found["free"][1], 110)
        self.assertIn("left bag", found["stopped_by"][1][0])

    def test_one_hip_alone_is_not_taken_for_both(self):
        legs = lambda p: "hip" in p.link or "thigh" in p.link or "shin" in p.link or "ankle" in p.link or "foot" in p.link
        for joint, k, inward in (("right_hip_roll", 1, 1), ("left_hip_roll", 0, -1)):
            alone = fitting.sweep(self.rows, self.robot, joint, only=legs)
            with self.subTest(joint):
                self.assertTrue(2.5 <= inward*alone["free"][k] < 5, alone["free"])
                self.assertEqual(abs(alone["free"][1-k]), 15)
                self.assertEqual({p.split()[0] for p in alone["stopped_by"][k][0][1:3]}, {"left", "right"})
        self.assertEqual(fitting.sweep(self.rows, self.robot, "right_hip_roll", only=legs, with_other=True)["free"], (-15, 15))

    def test_something_in_the_way_of_a_move_is_found_as_asked_and_as_simulated(self):
        """A bead that the right hand passes on its way up. No joint on its own reaches it."""
        table = mass.table(self.robot)
        move = fitting.trials.motion(self.robot, table, "hello", None, self.robot.exp)
        t = int(np.argmax(move.upper[:, move.move and self.robot.channels.index("right_front")] > 60))
        R, p = rb.frames(self.robot, rb.complete(self.robot, {**rb.rest(self.robot), **dict(zip(self.robot.channels, move.upper[t]))}))["right_forearm"]
        hand = next(r for r in self.rows if r.name == "right hand")
        robot = with_added(dict(name="bead", link="torso", ball=16, at=(R@hand.mesh.bounds.mean(0)+p).tolist(), mass_g=.01))
        rows = self.only(robot, "bead", "right hand")
        self.assertEqual(fitting.at_rest(rows, robot), [])
        for simulated in (False, True):
            with self.subTest(simulated=simulated):
                found = fitting.along(self.robot, "hello", rows, simulated)               # the simulated body does not know the bead, which would stop its hand
                self.assertTrue(found["overlaps"])
                self.assertAlmostEqual(min(v[3] for v in found["overlaps"]), move.time[t], delta=.5)

    def test_what_meets_only_in_combined_poses_is_told_and_new_pairs_are_faults(self):
        robot = with_added(dict(name="left post", link="left_foot", cylinder=[4, 90], at=[0, -14, 45], mass_g=5))
        some = list(fitting.poses(robot, 24))
        rows = fitting.parts(robot, lambda p: p.link in ("left_foot", "left_shin", "left_thigh"))
        found = fitting.combined(rows, robot, some)["meet"]
        self.assertIn(("foot", "thigh", ""), found)
        self.assertNotIn(("foot", "thigh", ""), fitting.MAY_MEET)
        self.assertNotIn(("foot", "thigh", ""), fitting.combined([p for p in rows if p.name != "left post"], robot, some)["meet"])
        text = fitting.wrong(dict(open=[], rest=[], travel=[], paths=[], poses=dict(poses=24, meet=found)))
        self.assertTrue(any("left post" in w for w in text))

    def test_only_a_servo_and_its_own_shaft_may_touch_without_a_proof(self):
        self.assertTrue(fitting.bought("right knee fork screws", "right knee servo"))
        for a, b in (("left knee horn", "right knee servo"), ("right shin", "right knee servo"), ("right knee horn", "right shin"), ("right knee bearing", "right knee servo")):
            with self.subTest(a, b=b):
                self.assertFalse(fitting.bought(a, b))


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

    def test_every_part_weighs_and_balances_like_its_closed_mesh(self):
        """The CAD kernel's quick volume made a shoe 2 percent lighter than its print file and put its middle 2 mm too high. A tolerance of 3 percent hid that."""
        rows = [r for r in body.solids(body.build(["character"])) if r.kind == "designed"]
        for r in rows:
            m, (volume, centre, _) = files.solid_mesh(r), body.cad.sd.properties(r.shape)
            with self.subTest(r.name):
                self.assertAlmostEqual(m.volume/volume, 1, delta=.006)
                self.assertLess(np.linalg.norm(m.center_mass-centre), .1)
                self.assertAlmostEqual(r.mass/(volume*files.SPEC["print"][r.material]["density"]/1000), 1, 6)
        foot = next(r for r in rows if r.name == "right foot")
        self.assertGreater(abs(foot.shape.Volume()/files.solid_mesh(foot).volume-1), .015, "the quick way is exact now, so properties() can go")

    def test_every_part_lies_flat_and_keeps_its_size(self):
        for r in files.printed(body.solids(body.build(["character"])))[::9]:
            with self.subTest(r.name):
                flat, _, rests = files.lying(files.solid_mesh(r))
                self.assertAlmostEqual(float(flat.bounds[0][2]), 0, 3)
                self.assertAlmostEqual(flat.volume/files.solid_mesh(r).volume, 1, 6)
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
            met = self.same_contacts(robot, table, Path(d)/"sim"/"Kibi.xml")
            self.assertTrue([p for p in met if "touch_head" in p and any("forearm" in n or "hand" in n for n in p)], met)
            u = files.mujoco.MjModel.from_xml_path(str(Path(d)/"sim"/"Kibi.urdf"))
            low = [robot.dims["sole_z"]*1e-3, u.geom_pos[u.geom_type == files.mujoco.mjtGeom.mjGEOM_SPHERE][:, 2]-.0005]
            self.assertEqual(len(low[1]), 16)                   # it stood 1.5 mm too low, on the outlines of its shoes
            self.assertLess(np.abs(low[1]-low[0]).max(), 1e-6)

    def test_what_adds_no_support_in_the_trials_adds_none_in_the_exported_model(self):
        """A pad level with a sole carried the exported robot and not the one in the trials, so one of them tipped later."""
        sole = body.build(["character"]).dims["sole_z"]
        robot = with_added(dict(name="pad", link="left_foot", box=[30, 60, 4], at=[0, -40, sole+2], mass_g=1), dict(name="spur", link="right_foot", box=[4, 6, 4], at=[0, -24, sole+1], mass_g=1))
        table = mass.table(robot)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/"sim"/"Kibi.xml"
            files.simulators(robot, table, body.solids(robot), path.parent)
            met = self.same_contacts(robot, table, path)
            self.assertIn(frozenset(("floor", "touch_right-shoe-spur")), met)
            self.assertNotIn(frozenset(("floor", "touch_left-shoe-pad")), met)
            # Something that is put next to the robot meets the floor and the robot.
            path.write_text(path.read_text(encoding="utf-8").replace("</worldbody>", '<body name="ball"><freejoint/><geom name="ball" type="sphere" size=".2"/></body></worldbody>'), encoding="utf-8")
            m = files.mujoco.MjModel.from_xml_string(re.sub("<keyframe>.*</keyframe>", "", path.read_text(encoding="utf-8")).replace('meshdir="meshes"', f'meshdir="{path.parent/"meshes"}"'))
            hit = files.mujoco.MjData(m)
            files.mujoco.mj_forward(m, hit)
            other = {m.geom(g).name for c in hit.contact[:hit.ncon] for g in c.geom if "ball" in [m.geom(k).name for k in c.geom]}
            self.assertLessEqual({"floor", "touch_torso", "touch_left-shoe-pad"}, other)

    def same_contacts(self, robot, table, path):
        """In the exported model a forearm went straight through the head. It has to stop whatever the model of the trials stops, and nothing else."""
        ours, m = pl.Plant(robot, table, {}), files.mujoco.MjModel.from_xml_path(str(path))
        d, met = files.mujoco.MjData(m), set()
        name = lambda n: n if n == "floor" else n.replace(" sole", "") if " sole " in n else "touch_"+files.tidy(n)
        touching = lambda model, data, call: {frozenset(call(model.geom(g).name) for g in c.geom): c.dist for c in data.contact[:data.ncon] if c.dist < 0}
        rest = rb.complete(robot, rb.rest(robot))
        for pose in (rest, *({**rest, "right_ankle_pitch": a, "left_ankle_pitch": a} for a in (-15., 15.)), *fitting.poses(robot, 24)):
            ours.place(rb.complete(robot, pose))
            d.qpos[:7] = ours.d.qpos[:7]
            for j in robot.joints:
                if not j.fixed:
                    d.qpos[m.joint(j.name).qposadr[0]] = np.radians(pose[j.name])
            files.mujoco.mj_forward(m, d)
            theirs, mine = touching(m, d, str), touching(ours.m, ours.d, name)
            only = {k: v for a, b in ((mine, theirs), (theirs, mine)) for k, v in a.items() if k not in b}
            self.assertFalse({k: v for k, v in only.items() if v < -1e-5}, pose)        # files round to less than that
            met |= {k for k, v in mine.items() if v < -1e-5}
        return met

    def test_the_shopping_list_counts_every_servo(self):
        rows = body.solids(body.build(["character", "servos.elbow=SC09"]))
        self.assertEqual(fitting.at_rest(fitting.parts(body.build(["character", "servos.elbow=SC09"])), body.build(["character"])), [])
        text = json.dumps(files.shopping(rows))
        self.assertIn("STS3032", text)
        self.assertIn("SC09", text)


class Agreement(unittest.TestCase):
    """Faults put into finished files, one at a time. The check that ends every build has to name each of them."""

    @classmethod
    def setUpClass(cls):
        cls.folder = Path(cls.enterClassContext(tempfile.TemporaryDirectory()))
        cls.config = ["character", "without=bow,ears,hair,arm shells,leg shells",
                      "add="+json.dumps([dict(name="left pack", link="left_upper", box=[8, 12, 16], at=[-32, 0, -20], mass_g=9), *cls.from_the_guide()])]
        robot = body.build(cls.config)
        rows, table = body.solids(robot), mass.table(robot)
        with mock.patch.object(files, "thickness", lambda m: (np.full(9, 2.), None)):           # slow, and not what this is about
            made = files.prints(rows, cls.folder/"print", SimpleNamespace(map=lambda f, todo, chunksize: map(f, todo)))
        record = dict(config=robot.dims["config"], mass_g=round(table["total_g"], 1), prints=made, shopping=files.lists(rows, cls.folder), sim=files.simulators(robot, table, rows, cls.folder/"sim"))
        (cls.folder/"files.json").write_text(json.dumps(record, default=float), encoding="utf-8")
        parts, mesh = show.geometry(robot, rows)
        joints = [dict(name=j.name, limits=list(map(float, j.limits))) for j in robot.joints if not j.fixed]
        cls.page = dict(name="character", parts=parts, joints=joints)
        (cls.folder/"Character.html").write_text("const D="+json.dumps(cls.page, separators=(",", ":"), default=float)+";", encoding="utf-8")

    @staticmethod
    def from_the_guide():
        """The part that README.md shows. It is printed and lighter than solid plastic, and every build with it was called wrong."""
        text = (body.HERE/"README.md").read_text(encoding="utf-8")
        return json.loads("{"+next(v for v in text.splitlines() if v.startswith('"add": '))+"}")["add"]

    def faults(self):
        return agree.compare(self.folder, cad_file=False)

    def test_a_sound_build_with_a_part_on_one_side_only_agrees(self):
        self.assertEqual(self.faults(), [])

    def test_every_planted_disagreement_is_named(self):
        def swap(name, old, new, count=1):
            path = self.folder/name
            text = path.read_text(encoding="utf-8")
            self.assertIn(old, text)
            return path, text.replace(old, new, count)

        def page(change):
            d = json.loads(json.dumps(self.page, default=float))
            change(d)
            return self.folder/"Character.html", "const D="+json.dumps(d, separators=(",", ":"))+";"
        line = lambda name, start: next(v+"\n" for v in (self.folder/name).read_text(encoding="utf-8").splitlines() if v.startswith(start))
        elbow, backpack = line("parts.csv", "left elbow servo,"), line("parts.csv", "backpack,")
        self.assertIn(",12,", backpack)
        shin = f'{mass.table(body.build(self.config))["links"]["left_shin"]["mass_g"]*1e-3:.6g}'
        for (path, text), said in ((swap("parts.csv", line("parts.csv", "left shin,"), ""), "left shin is in"),
                                   (swap("shopping.csv", "17,STS3032 servo", "16,STS3032 servo"), "shopping.csv buys other servos"),
                                   (swap("parts.csv", elbow, elbow.replace("STS3032", "SC09")), "the configuration asks for"),
                                   (swap("parts.csv", backpack, backpack.replace(",12,", ",32,")), "backpack was given 12 g"),
                                   (swap("sim/Kibi.xml", f'mass="{shin}"', 'mass="0.0111"'), "shin weighs 11.10 g in Kibi.xml"),
                                   (swap("sim/Kibi.urdf", f'<mass value="{shin}"', '<mass value="0.0111"'), "in Kibi.urdf"),
                                   (page(lambda d: d["parts"].pop()), "is in parts.csv but not in the page"),
                                   (page(lambda d: d["parts"][0].update(grams=1.)), "g on"),
                                   (page(lambda d: d["parts"][0].update(link="torso")), "g on torso on the page"),
                                   (page(lambda d: d["joints"][0].update(limits=[-90, 90])), "yaw turns"),
                                   (page(lambda d: next(p for p in d["parts"] if p["name"] == "left pack").update(at=[32, 0, -20])), "left_upper balances")):
            was = path.read_text(encoding="utf-8")
            with self.subTest(said):
                try:
                    path.write_text(text, encoding="utf-8")
                    self.assertTrue(any(said in w for w in self.faults()), self.faults())
                finally:
                    path.write_text(was, encoding="utf-8")
        path = next((self.folder/"print").rglob("left-shin.stl"))
        was = path.read_bytes()
        for new, said in ((None, "left-shin.stl is in print.csv but not in the print folder"), (was[:80]+(int.from_bytes(was[80:84], "little")-9).to_bytes(4, "little")+was[84:-450], "left-shin.stl is not a closed solid")):
            with self.subTest(said):
                try:
                    path.write_bytes(new) if new else path.unlink()
                    self.assertTrue(any(said in w for w in self.faults()), self.faults())
                finally:
                    path.write_bytes(was)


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

    def test_a_joint_that_hardly_turns_can_be_tested(self):
        """With 6 deg of travel nothing was left of the sweep. With 10 the step began beyond the stop."""
        for limits, steps in (([-1, 1], None), ([-3, 3], 4.), ([-5, 5], 8.), ([-14, 14], 10.)):
            robot = body.build(["character", f"limits.neck={json.dumps(limits)}"])
            r = servos.test(robot, self.table, "yaw")
            with self.subTest(limits=limits):
                asked = np.concatenate([t[0] for t in r["traces"].values()])
                self.assertTrue(limits[0] <= asked.min() and asked.max() <= limits[1], (asked.min(), asked.max()))
                self.assertEqual((r["step"]["ok"], r["dash"]["ok"]), (None, None) if steps is None else (True, True))
                self.assertAlmostEqual(r["step"]["deg"], steps or 4/3, delta=.05)
                self.assertEqual(r["verdict"], "good")
                self.assertEqual("Too little travel" in servos.table_of(dict(joints=[r])), steps is None)

    def test_a_left_joint_is_tested_too_when_it_carries_something_else(self):
        """Only the right side was tested. A bag in the left hand took the left shoulder to its limit without a word."""
        self.assertEqual([j for j in servos.distinct(self.robot, self.table) if j.startswith("left_")], [])
        bag = dict(name="left bag", link="left_forearm", box=[14, 14, 14], at=[0, 0, -52], mass_g=120)
        for add, more in (([bag], {"left_front", "left_side", "left_elbow"}), ([dict(bag, link="left_thigh")], {"left_hip_roll", "left_hip_pitch"}), ([dict(bag, link="head")], set()),
                          ([bag, dict(bag, name="right bag", link="right_forearm")], set()), ([dict(bag, at=[4, 0, -52]), dict(bag, name="right bag", link="right_forearm", at=[4, 0, -52])], {"left_front", "left_side", "left_elbow"})):
            robot = with_added(*add)
            with self.subTest([a["link"] for a in add], at=add[-1]["at"]):
                self.assertEqual({j for j in servos.distinct(robot, mass.table(robot)) if j.startswith("left_")}, more)
        config = ["character", "add="+json.dumps([bag])]
        found = servos.everything(config, servos.named(config, ["elbow"]))
        rows = {r["joint"]: r for r in found["joints"]}
        self.assertEqual(set(rows), {"right_elbow", "left_elbow"})
        self.assertGreater(rows["left_elbow"]["hold"]["torque_mNm"], 5*rows["right_elbow"]["hold"]["torque_mNm"])
        self.assertIn("left elbow", servos.table_of(found))
        self.assertIn("right elbow", servos.table_of(found))
        self.assertEqual(servos.named(["character"], ["elbow"]), ["right_elbow"])
        self.assertEqual(servos.named(["character"], ["left_elbow"]), ["left_elbow"])

    def test_a_test_that_broke_off_gives_no_numbers(self):
        b = servos.Bench(self.robot, self.table)
        real, count = b.plant.advance, iter(range(10**6))

        def upset(command):
            if next(count) == 900:
                b.plant.d.qpos[-3:] = np.nan
            return real(command)
        with tempfile.TemporaryDirectory() as folder, contextlib.chdir(folder), mock.patch.object(b.plant, "advance", upset), self.assertRaisesRegex(ValueError, "broke off"):
            b.run("right_elbow", 20., lambda t: 30., .5)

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

    def test_a_left_part_that_is_not_the_mirror_image_is_shown_as_it_is(self):
        """The page took any left part for the mirror image of the right one if only their volumes were the same."""
        pack = dict(name="right pack", link="right_upper", box=[8, 12, 20], at=[30, 0, -10], mass_g=5)
        same, turned, moved = [with_added(pack, dict(pack, name="left pack", link="left_upper", **k)) for k in (dict(at=[-30, 0, -10]), dict(at=[-30, 0, -10], box=[12, 8, 20]), dict(at=[-30, 3, -10]))]
        for robot, alike in ((same, True), (turned, False), (moved, False)):
            rows = {r.name: r for r in body.solids(robot)}
            with self.subTest(robot.dims["config"]["add"][1]):
                self.assertEqual(bool(show.mirrored(rows["right pack"], rows["left pack"])), alike)
                shown = {p["name"]: p["flip"] for p in replay.parts_of(robot, SimpleNamespace(add=lambda shape: 0))}
                self.assertEqual(shown["left pack"], -1 if alike else 1)        # the page of the trials went by volume alone
                self.assertEqual({v for k, v in shown.items() if k.startswith("left ") and "pack" not in k and rows[k].link.startswith("left_")}, {-1})
        parts, mesh = show.geometry(turned, [r for r in body.solids(turned) if r.name.endswith("pack")])
        self.assertEqual(([p["flip"] for p in parts], len({p["mesh"] for p in parts})), ([1, 1], 2))
        rows = {r.name: r for r in body.solids(body.build(["character"]))}
        self.assertEqual([n for n in rows if n.startswith("left ") and not show.mirrored(rows[n.replace("left", "right", 1)], rows[n])], [])

    def test_a_part_far_out_is_drawn_where_it_is(self):
        """Corners are stored as whole numbers of 16 bits. A part 400 mm to the right was drawn 255 mm to the left, on both pages."""
        for at, unit in (([300, 0, 0], .01), ([400, 0, 0], .02), ([0, -1500, 20], .05)):
            shape = kit.box([v-2 for v in at], [v+2 for v in at])
            meshes = show.view.Meshes()
            row = meshes.rows[meshes.add(shape)]
            with self.subTest(at):
                self.assertEqual(row[4:], [unit] if unit > .01 else [])
                corners = meshes.vertices[0][:, :3]*(row[4:] or [.01])[0]
                self.assertLess(np.abs(np.array([corners.min(0), corners.max(0)])-[[v-2 for v in at], [v+2 for v in at]]).max(), unit)
        near = show.view.Meshes()
        self.assertNotEqual(near.add(kit.box((250, -1, -1), (300, 1, 1))), near.add(kit.box((500, -2, -2), (600, 2, 2))))      # the same whole numbers

    def test_a_move_that_a_body_cannot_do_is_named_and_not_a_crash(self):
        """A head that hardly turns cannot look at the person it hands a cup to. The page had no recording then, and was not made at all."""
        config = ["character", "limits.neck=[-3,3]"]
        found = show.recorded((config, *show.MOVES[1]))
        self.assertEqual((found["status"], "data" in found), ("fail", False))
        self.assertIn("yaw", found["why"])
        self.assertEqual(set(show.poses(body.build(["character"])))-set(show.poses(body.build(config))), {"Cup"})

    def test_poses_stay_inside_the_limits(self):
        robot = body.build(["character"])
        for name, pose in show.poses(robot).items():
            for j in robot.joints:
                if not j.fixed:
                    with self.subTest(pose=name, joint=j.name):
                        self.assertTrue(j.limits[0] <= pose[j.name] <= j.limits[1])


class Names(unittest.TestCase):
    """Whoever adds a part can call it what they like, as long as its files can be told apart."""
    ODD = ['5" screen', "camera & light", "<b>Kibi's</b> lamp; #1", "a/b, 100 %"]

    def test_a_part_with_signs_in_its_name_is_simulated_and_exported(self):
        """A quotation mark ended the name early in the file for MuJoCo, and the whole body could not be loaded."""
        parts = [dict(name=n, link="head", box=[4, 4, 4+i], at=[60+9*i, 0, 70], mass_g=2) for i, n in enumerate(self.ODD)]
        parts.append(dict(name="screen \\ 5", link="right_forearm", box=[4, 4, 4], at=[0, 60, 0], mass_g=2))
        robot = with_added(*parts)
        table = mass.table(robot)
        p = pl.Plant(robot, table)
        for n in self.ODD:
            self.assertGreaterEqual(p.m.geom(f"head {n}").id, 0)
        with tempfile.TemporaryDirectory() as d:
            rows = [r for r in body.solids(robot) if r.module == "added" or r.name.endswith("eye screen")]         # the others are exported in Files
            self.assertTrue(files.simulators(robot, table, rows, Path(d)/"sim")["ok"])
            self.assertEqual(files.step(rows, robot, Path(d)/"Kibi.step")["wrong"], [])

    def test_a_name_that_no_file_can_have_is_refused(self):
        lamp = lambda n: dict(name=n, link="head", box=[4, 4, 4], at=[0, 0, 70], mass_g=2)
        for names, why in ((["  "], "cannot be a name"), (["カメラ"], "cannot be a name"), (["Bär"], "cannot be a name"), ([5], "cannot be a name"), (["a\nb"], "cannot be a name"), (["left lamp", "left-lamp"], "share the file")):
            with self.subTest(names), self.assertRaisesRegex(ValueError, why):
                mass.table(with_added(*map(lamp, names)))

    def test_a_part_does_not_melt_into_an_outline_of_the_same_name(self):
        """Something called neck on the head was wrapped into one outline together with the real neck."""
        robot = with_added(dict(name="neck", link="head", box=[4, 4, 4], at=[0, 0, 150], mass_g=2))
        size_of = {n: np.ptp(s[0], axis=0) for _, n, _, s, _ in robot.shapes}
        plain = {n: np.ptp(s[0], axis=0) for _, n, _, s, _ in body.build(["character"]).shapes}
        self.assertEqual(set(size_of)-set(plain), {"head neck (added)"})
        self.assertTrue(np.allclose(size_of["head neck"], plain["head neck"]))
        self.assertLess(size_of["head neck (added)"].max(), 4.1)


class Command(unittest.TestCase):
    def test_a_change_with_spaces_reaches_the_simulation_whole(self):
        """The changes were joined with spaces and split at them again."""
        import importlib.util
        spec = importlib.util.spec_from_file_location("character_command", body.HERE.parent/"character.py")
        command = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(command)
        import workbench
        changes = ["without=torso shell,arm shells", 'add=[{"name": "my box; a=b", "link": "torso", "box": [5, 5, 5], "at": [0, 60, 0], "mass_g": 3}]']
        with mock.patch("subprocess.run", return_value=SimpleNamespace(returncode=0)) as ran, mock.patch("builtins.print"), mock.patch.object(sys, "path", list(sys.path)):
            command.main(["sim", *changes])
        self.assertEqual(list(workbench.parse([ran.call_args.args[0][2]]).values()), [["character", *changes]])


class Layouts(unittest.TestCase):
    def test_what_is_not_drawn_is_refused_in_words(self):
        for change in ("legs=\"twelve\"", "servos.elbow=XL330", "eyes=lamps", "extras=[\"nod\"]"):
            with self.subTest(change), self.assertRaises(ValueError) as e:
                body.drawn(size.load("character", [change]))
            self.assertGreater(len(str(e.exception)), 20)

    def test_the_same_body_can_go_back_to_blocks(self):
        plain = rb.build(config=["character", "body=blocks"])
        self.assertFalse(plain.dims.get("drawn"))
        self.assertEqual(len(plain.driven), len(body.build(["character"]).driven))


if __name__ == "__main__":
    unittest.main()
