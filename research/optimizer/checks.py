"""External measurements of the same poses. MuJoCo distances, CadQuery solids, Mango joints."""
from math import isclose, radians

import numpy as np

import model as km


class Disagreement(ValueError):
    """Two engines measured different geometry. Nothing may be ranked until this is explained."""


def frame_lines(shape, arm, yaw, keep):
    """Centrelines at one pose in shoulder coordinates."""
    turn = np.array([yaw, yaw], float)
    raw = km.lines(shape, np.array([arm], float), np.array([yaw], float), keep)
    return {k: km.to_shoulder(shape, turn, np.array([np.reshape(p, (-1, 3))[0] for p in v]))
            for k, v in raw.items()}


def mjcf(shape, size, keep=None):
    """The head enters as a vertex cloud. MuJoCo builds its own hull and joint transforms.

    Keep the solver tolerance at 1e-9 m. At 1e-10 and below, MuJoCo 3.3.7 reported zero for
    clear parts and could crash.
    """
    def m(*v):
        return " ".join(f"{x/1000:.15g}" for x in v)
    cloud = "  ".join(m(*v) for v in shape.head.vertices)
    low = np.array([0, 0, shape.head.size[2]/2])
    ear = cable = ""
    if keep:
        a, b = (np.array(p)-low for p in keep.ear)
        ear = f'<geom name="ear" type="capsule" size="{m(size.ear)}" fromto="{m(*a)} {m(*b)}"/>'
        cable = f'<geom name="cable" type="capsule" size="{m(size.cable, 10)}"/>'
    return f"""<mujoco model="Kibi optimizer clearance">
  <compiler angle="radian"/>
  <option ccd_tolerance="1e-9" ccd_iterations="50"/>
  <asset><mesh name="cut_head" vertex="{cloud}"/></asset>
  <worldbody>
    <geom name="cover" type="sphere" size="{m(size.cover)}"/>
    {cable}
    <body name="shoulder">
      <joint name="raise" axis="0 -1 0"/>
      <geom name="arm" type="capsule" size="{m(size.arm)}" fromto="0 0 0 0 0 {m(-shape.length)}"/>
    </body>
    <body name="neck" pos="{m(*shape.center)}">
      <joint name="yaw" axis="0 0 1"/>
      <geom name="head" type="mesh" mesh="cut_head"/>
      {ear}
    </body>
  </worldbody>
</mujoco>
"""


def mujoco(shape, size, poses, keep=None, xml=None, tolerance=1e-4):
    """Compare every tested pair at every pose. Depth is compared only while centrelines stay out."""
    import mujoco as mj

    xml = xml or mjcf(shape, size, keep)
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    pairs = km.PAIRS if keep else km.BARE
    worst, overlap_only = 0., 0
    for arm, yaw in poses:
        data.joint("raise").qpos[0], data.joint("yaw").qpos[0] = radians(arm), radians(yaw)
        if keep:
            # Only this envelope changes length. Its head anchor comes from trigonometry here.
            c, s = np.cos(radians(yaw)), np.sin(radians(yaw))
            x, y, z = keep.cable_head
            top = np.array([shape.center[0]+c*x-s*y, shape.forward+s*x+c*y, shape.edge+z])
            bottom = np.array(keep.cable_torso)+[shape.center[0], shape.forward, 0]
            g, axis = model.geom("cable").id, (top-bottom)/1000
            # Without this MuJoCo keeps using the body frame and ignores the new pose.
            model.geom_sameframe[g] = 0
            model.geom_size[g, 1] = np.linalg.norm(axis)/2
            model.geom_rbound[g] = model.geom_size[g, :2].sum()
            model.geom_pos[g] = (top+bottom)/2000
            mj.mju_quatZ2Vec(model.geom_quat[g], axis/np.linalg.norm(axis))
        mj.mj_forward(model, data)
        for pair in pairs:
            one, two = pair.split("-")
            axis = float(km.measure(shape, pair, arm, yaw, keep)[0])
            expected = axis-size.of(pair)
            value = 1000*mj.mj_geomDistance(model, data, model.geom(two).id, model.geom(one).id, 1., None)
            if axis < 1e-9 and value < 0:
                overlap_only += 1
                continue
            if not isclose(expected, value, abs_tol=tolerance) or (expected < -tolerance) != (value < -tolerance):
                raise Disagreement(("MuJoCo", pair, arm, yaw, expected, value))
            worst = max(worst, abs(expected-value))
    return dict(version=mj.__version__, poses=len(poses), distances=len(poses)*len(pairs),
                overlap_only=overlap_only, max_difference_mm=worst)


def cad_head(shape, yaw):
    """A box minus two wedges, then turned. Built from the cut dimensions, not from our vertices."""
    import cadquery as cq

    w, d, h = shape.head.size
    x, y, z = shape.center
    solid = cq.Solid.makeBox(w, d, h, (x-w/2, y-d/2, z-h/2))
    if shape.head.relief:
        for side in (-1, 1):
            corner = x+side*w/2
            points = [cq.Vector(corner, y-d/2, shape.edge), cq.Vector(corner-side*shape.head.cut_width, y-d/2, shape.edge),
                      cq.Vector(corner, y-d/2, shape.edge+shape.head.relief)]
            wire = cq.Wire.makePolygon(points, close=True)
            wedge = cq.Solid.extrudeLinear(wire, [], cq.Vector(0, d, 0))
            solid = solid.cut(wedge)
    return solid.rotate((x, y, 0), (x, y, 1), yaw)


def rod(a, b, radius):
    import cadquery as cq

    a, b = cq.Vector(*a), cq.Vector(*b)
    shaft = cq.Solid.makeCylinder(radius, (b-a).Length, a, b-a)
    ends = [cq.Solid.makeSphere(radius, p, angleDegrees1=-90) for p in (a, b)]
    return shaft.fuse(*ends)


def one(shape):
    solids = shape.Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise Disagreement("CAD did not produce one valid solid")
    return solids[0]


def slope_faces(head, shape):
    """The cut surfaces themselves, found by their normals rather than by name or order."""
    found = []
    for face in head.Faces():
        n = face.normalAt()
        if face.geomType() == "PLANE" and n.z < -1e-6 and abs(n.z) < 1-1e-6:
            found.append((face.Area(), n.toTuple(), face.Center().toTuple()))
    return sorted(found, key=lambda f: -f[2][0])


def check_surfaces(head, shape, yaw):
    """Area, direction and position of both cut faces after STEP import and rotation."""
    found = slope_faces(head, shape)
    r, w = shape.head.relief, shape.head.cut_width
    if len(found) != (2 if r else 0):
        raise Disagreement(f"Expected {2 if r else 0} cut faces, found {len(found)}")
    error = 0.
    for side, (area, normal, centre) in zip((1, -1), found):
        long = np.hypot(r, w)
        n = np.array([[side*r/long, 0, -w/long]])
        middle = np.array([[side*(shape.head.size[0]/2-w/2), 0, -shape.head.size[2]/2+r/2]])
        turn = np.array([float(yaw)])
        want_n = km.to_shoulder(shape, turn, n)[0]-shape.center
        want_c = km.to_shoulder(shape, turn, middle)[0]
        error = max(error, abs(area-long*shape.head.size[1]), float(abs(want_n-normal).max()),
                    float(abs(want_c-centre).max()))
    if error > 1e-5:
        raise Disagreement(f"Cut surface differs by {error} after import")
    return dict(faces=len(found), max_difference=error)


def step(shape, size, arm, yaw, path, keep=None, build=cad_head):
    """Export, reimport and remeasure one pose. Overlap is classified by shared volume."""
    import cadquery as cq

    head = one(build(shape, yaw))
    line = frame_lines(shape, arm, yaw, keep)
    limb = one(rod(*line["arm"], size.arm))
    cover = cq.Solid.makeSphere(size.cover, (0, 0, 0), angleDegrees1=-90)
    whole = cq.Solid.makeBox(*shape.head.size).Volume()
    if not isclose(whole-head.Volume(), shape.head.removed_mm3, abs_tol=1e-6):
        raise Disagreement("CAD removed a different volume")
    cq.exporters.export(cq.Compound.makeCompound([head, limb, cover]), str(path))
    solids = cq.importers.importStep(str(path)).solids().vals()
    if len(solids) != 3 or not all(s.isValid() for s in solids):
        raise Disagreement("STEP reimport failed")
    head, limb, cover = sorted(solids, key=lambda s: len(s.Faces()), reverse=True)
    parts = {"arm": limb, "cover": cover}
    if keep:
        parts |= {"ear": one(rod(*line["ear"], size.ear)), "cable": one(rod(*line["cable"], size.cable))}
    parts["head"] = head
    worst, gaps, overlaps = 0., {}, []
    for pair in km.PAIRS if keep else km.BARE:
        a, b = (parts[p] for p in pair.split("-"))
        expected = float(km.measure(shape, pair, arm, yaw, keep)[0])-size.of(pair)
        value = a.distance(b)
        if not isclose(value, max(0, expected), abs_tol=2e-5):
            raise Disagreement(("STEP distance", pair, arm, yaw, expected, value))
        volume = a.intersect(b).Volume() if expected < 0 else 0.
        if expected < -1e-3 and not volume > 0:
            raise Disagreement(("Missing STEP overlap", pair))
        if volume > 0:
            overlaps.append(dict(pair=pair, shared_mm3=volume))
        gaps[pair] = value
        worst = max(worst, abs(value-max(0, expected)))
    return dict(version=cq.__version__, file=path.name, distances_mm=gaps, overlaps=overlaps,
                removed_mm3=shape.head.removed_mm3, surfaces=check_surfaces(head, shape, yaw),
                max_difference_mm=worst)


def mango(sim, study, gesture, delays):
    """Replay commanded joints through the pinned engine. Its angles must match ours."""
    from bridges import mango_motion
    from geometry import Assembly, Pose
    import motion as mv

    ref = study.spec["reference"]
    body = Assembly(study.size, ref["edge_mm"], ref["overhang_mm"], study.length, study.radius, study.cover)
    worst = 0.
    for delay in delays:
        yaw = study.turn*mv.base_yaw(gesture, study.half, delay/1000)
        track = [Pose(float(t), float(a), float(round(y, 6))) for t, a, y in zip(gesture.time, gesture.command, yaw)]
        for p, q in zip(track, mango_motion(sim, body, track)):
            worst = max(worst, abs(p.arm-q.arm), abs(p.yaw-q.yaw))
        try:
            mango_motion(sim, body, track, direction=-1)
        except ValueError as exc:
            if "landmark mismatch" not in str(exc):
                raise
        else:
            raise Disagreement("Mango missed a reversed shoulder")
    if worst > 2e-6:
        raise Disagreement(("Mango angles", worst))
    return dict(gesture=gesture.name, delays_ms=list(delays), frames=len(track), max_difference_deg=worst,
                reversal_detected=True)
