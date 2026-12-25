"""Optional independent replays of the same wave. No hardware interfaces."""
from math import sin, cos, radians, degrees, dist, isclose

from geometry import Pose, halfway


def mango_motion(sim, body, track, direction=1):
    """Turn sampled angle demands into Mango's incremental counts and recover joint motion."""
    scale = 1_000_000  # Virtual counts/degree, not a hardware encoder specification.
    dt = track[1].t - track[0].t
    commands = []
    previous = [0, 0]
    for i, pose in enumerate(track):
        target = [round(v*scale) for v in pose[1:]]
        moves = [j-k for j, k in zip(target, previous)]
        commands.append(dict(start_s=i*dt, duration_s=dt, counts=dict(lift=moves[0], turn=moves[1])))
        previous = target
    spec = dict(parameters={}, parts=[dict(id=k) for k in ("base", "arm", "head")],
                requirements=[], motion={
        "frame": {"forward": "+y", "origin": "right shoulder"},
        "joints": [
            dict(id="raise", type="revolute", parent="base", child="arm",
                 origin=[0, 0, 0], axis=[0, -1, 0]),
            dict(id="yaw", type="revolute", parent="base", child="head",
                 origin=list(body.center), axis=[0, 0, 1])],
        "actuators": [
            dict(id="lift", part="base", joint="raise", counts_per_rev=360*scale, direction=direction),
            dict(id="turn", part="base", joint="yaw", counts_per_rev=360*scale, direction=1)],
        "commands": commands})
    replay = sim.Replay(sim.motion(spec), timestep=dt)
    # One setup interval positions the arm. Never score the setup move.
    x, _, z = body.center
    w = body.size[0]/2
    def resolve(p):
        t = p.t + dt
        segment = replay.at(t)
        angles = replay.angles(segment, t)
        tip = replay.place("arm", segment, t)((0, 0, -body.length))
        rim = replay.place("head", segment, t)((x+w, 0, z))
        arm, yaw = radians(p.arm), radians(p.yaw)
        if (dist(tip, (body.length*sin(arm), 0, -body.length*cos(arm))) > 0.00001
                or dist(rim, (x+w*cos(yaw), w*sin(yaw), z)) > 0.00001):
            raise ValueError(f"Mango landmark mismatch at {p.t} s")
        return Pose(p.t, round(degrees(angles["raise"]), 6), round(degrees(angles["yaw"]), 6))

    for a, b in zip(track, track[1:]):
        resolve(halfway(a, b))
    return [resolve(p) for p in track]


def mjcf(body):
    def metres(*numbers):
        return " ".join(f"{n/1000:.12g}" for n in numbers)

    half = metres(*(d/2 for d in body.size))
    return f"""<mujoco model="Kibi wave clearance">
  <compiler angle="radian"/>
  <worldbody>
    <geom name="cap" type="sphere" size="{metres(body.cap)}" rgba="0.2 0.5 0.5 1"/>
    <body name="shoulder">
      <joint name="raise" axis="0 -1 0"/>
      <geom name="arm" type="capsule" size="{metres(body.radius)}"
            fromto="0 0 0 0 0 {metres(-body.length)}" rgba="0.9 0.5 0.2 1"/>
    </body>
    <body name="neck" pos="{metres(*body.center)}">
      <joint name="yaw" axis="0 0 1"/>
      <geom name="head" type="box" size="{half}" rgba="0.2 0.7 0.6 1"/>
    </body>
  </worldbody>
  <contact><exclude body1="world" body2="shoulder"/></contact>
</mujoco>
"""


def check_mujoco(body, xml, poses):
    import mujoco as mj

    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    head = model.geom("head").id
    worst = deep = 0
    for pose in poses:
        data.joint("raise").qpos[0] = radians(pose.arm)
        data.joint("yaw").qpos[0] = radians(pose.yaw)
        mj.mj_forward(model, data)
        for name, expected in zip(("arm", "cap"), body.gaps(pose)):
            value = 1000*mj.mj_geomDistance(model, data, model.geom(name).id, head, 1., None)
            # With the centreline inside the box our proxy saturates at
            # minus the radius. Only compare overlap classification there.
            if expected <= -(body.radius if name == "arm" else body.cap)+1e-8 and value < 0:
                deep += 1
                continue
            if not isclose(expected, value, abs_tol=1e-4) or (expected < -1e-6 and value >= 0):
                raise ValueError(("MuJoCo", name, pose, expected, value))
            worst = max(worst, abs(expected-value))
    return dict(version=mj.__version__, pairs=2*len(poses), overlap_only=deep, max_error_mm=worst)


def verify_step(body, pose, path):
    """Build, reimport and measure the three solids at a critical pose."""
    import cadquery as cq

    w, d, h = body.size
    x, _, z = body.center
    box = cq.Solid.makeBox(w, d, h, (x-w/2, -d/2, z-h/2))
    head = box.rotate((x, 0, 0), (x, 0, 1), pose.yaw)
    def sphere(r, z=0):
        return cq.Solid.makeSphere(r, (0, 0, z), angleDegrees1=-90)
    cap = sphere(body.cap)
    shaft = cq.Solid.makeCylinder(body.radius, body.length, (0, 0, 0), (0, 0, -1))
    arm = shaft.fuse(sphere(body.radius), sphere(body.radius, -body.length))
    arm = arm.rotate((0, 0, 0), (0, -1, 0), pose.arm)
    cq.exporters.export(cq.Compound.makeCompound([head, arm, cap]), str(path))
    solids = cq.importers.importStep(str(path)).solids().vals()
    if len(solids) != 3 or not all(s.isValid() for s in solids):
        raise ValueError("STEP reimport failed")
    # Identify by topology rather than STEP entity order.
    head, arm, cap = sorted(solids, key=lambda s: len(s.Faces()), reverse=True)
    errors = []
    for solid, expected in zip((arm, cap), body.gaps(pose)):
        value = head.distance(solid)
        if not isclose(value, max(0, expected), abs_tol=1e-5):
            raise ValueError(("STEP distance", pose, expected, value))
        if expected < -1e-4 and not head.intersect(solid).Volume() > 0:
            raise ValueError(("Missing STEP overlap", pose))
        errors.append(abs(max(0, expected)-value))
    return dict(version=cq.__version__, file=path.name, max_error_mm=max(errors))
