"""Parts for the first physical checks: lockable stand-ins for both servo families and a load stand for the two-servo legs.

Nothing here has been printed. Fits assume 0.1 to 0.2 mm of clearance on a well set up printer.
"""
import math

import cadquery as cq
import numpy as np

import cad
import mass as mass_mod
import robot as rb
from upper import sd

box, cyl, join, shift = cad.box, cad.cyl, cad.join, cad.shift
POINTER = 200.                      # mm above the floor where the readings are taken
COIN = dict(name="CA$2 coin", mass_g=6.92, across_mm=28., thick_mm=1.75, source="https://laws.justice.gc.ca/eng/acts/R-9/section-sched429122-20111216.html")


def dummy(spec, name, arm=True, design=None):
    """A stand-in with the case, tabs and output of a real servo. One long M2 screw down the middle locks the output.

    Output along +y at the origin, case hanging down -z, as in research/upper-body.
    """
    a = rb.actuator(spec, name)
    face = a["case"][2]
    bore, seat, deep = 3.2, 4.6, 1.8
    top = face+a["boss"]
    case = sd.servo({**a, "spline": .01, "spline_radius": .5}, face)
    case = case.cut(cyl("y", bore, -1, face+5), cyl("y", seat, -1, 3.2), cyl("y", seat, face-deep, face+5))
    rows = [("case", case, "Same outline, tabs and screw holes as the servo")]
    core = join(cyl("y", bore-.12, 3.6, face), cyl("y", seat-.12, face-deep, top+.05))        # the collar carries the clamping force
    if arm:
        h = design["stack"]["horn"]
        t = top+.1+h["hub_height"]
        out = join(core, cyl("y", h["hub_radius"], top, t), box((-h["arm_width"]/2, t-h["arm_thick"], -h["trim"]), (h["arm_width"]/2, t, 0)))
        note = "Output with the trimmed arm horn in one piece"
    else:
        t = top+a["spline"]
        out = join(core, cyl("y", a["spline_radius"]-.05, top, t))
        note = "Output with a plain stub in place of the spline. Fix it in the drive plate with a drop of glue."
    out = out.cut(cyl("y", 1.1, -1, t+1))
    rows.append(("output", out, note))
    # The clamp disc sits in the back of the case and pulls the collar of the output against the front.
    disc = cyl("y", seat-.12, .3, 3.0).cut(cyl("y", 1.1, -1, 9), sd.extrude([(2.36*math.cos(k*math.pi/3), 2.36*math.sin(k*math.pi/3)) for k in range(6)], "y", -.5, 1.9))
    rows.append(("clamp disc", disc, "Takes an M2 nut. Tightening the M2 screw clamps the case between this disc and the output."))
    return rows, dict(screw=f"M2 x {math.ceil((t-1.9)/5)*5}", case_mm=a["case"], real_mass_g=a["mass"])


def upper_load(robot, table):
    """Mass and centre of everything the waist carries, without the yoke that the stand reuses."""
    import clearances
    rows = [r for r in cad.everything(robot) if r.group != "lower"]
    placed = clearances.posed(robot, rows, rb.rest(robot))
    m = np.array([r.mass for r in rows])
    c = np.array([cq.Shape.centerOfMass(s).toTuple() for s in placed])
    return float(m.sum()), m@c/m.sum()+np.array([0, 0, 145.])


def stand(robot, table):
    """Base with a shallow pocket for each foot, a coin cup in place of the torso and two scale posts. Heights are from the floor of the pockets."""
    d = robot.dims
    if robot.lower != "L2":
        raise ValueError("The load stand is drawn for the two-servo legs")
    y0 = d["d"]["hip_y"]
    fx, fy = d["foot"]["x"], d["foot"]["y"]
    g = .3
    base = cq.Workplane(obj=box((-66, -52, -4), (66, 56, 0))).edges("|Z").fillet(8).val()
    for sg in (1, -1):
        x = sorted(sg*(d["leg_x"]+v) for v in (fx[0]-g, fx[1]+g))
        outer = cq.Workplane(obj=box((x[0]-1.6, y0+fy[0]-g-1.6, -.01), (x[1]+1.6, y0+fy[1]+g+1.6, 1.2))).edges("|Z").fillet(8.).val()
        inner = cq.Workplane(obj=box((x[0], y0+fy[0]-g, 0), (x[1], y0+fy[1]+g, 9))).edges("|Z").fillet(6.9).val()
        base = join(base, outer).cut(inner)
    slots = {"behind": (0, -46), "beside": (59, 0)}
    base = base.cut(box((-6.1, -49.1, -5), (6.1, -42.9, 5)), box((55.9, -6.1, -5), (62.1, 6.1, 5)))
    # Cup: its floor is set so a full stack of coins has its centre where the upper body's is.
    load, centre = upper_load(robot, table)
    deck = 145.+d["bottom"]             # underside of the torso, where the yoke bolts on
    r = COIN["across_mm"]/2+.3
    cup_mass = 18.
    coins = round((load-cup_mass)/COIN["mass_g"])
    stack = coins*COIN["thick_mm"]
    low = centre[2]-stack/2
    wall = 1.2
    x, y = 0., round(centre[1], 1)
    cup = cyl("z", r+wall, low-2, POINTER, (x, y)).cut(cyl("z", r, low, POINTER+1, (x, y)))
    cup = cup.cut(*[box((-5, -40, low+4), (5, 40, POINTER-8))])                                     # coins stay visible and can be pushed out
    plate = box((-13, y0-10.5, deck), (13, y0+10.5, deck+3))
    post = join(box((-5, y-5, deck+1), (5, y+5, low-1)), box((-9, y-1.5, deck+1), (9, y+1.5, low-1)))
    fingers = join(box((-1.2, y-r-wall-14, POINTER-3), (1.2, y-r-wall+.6, POINTER)), box((r+wall-.6, y-1.2, POINTER-3), (r+wall+30, y+1.2, POINTER)))
    mast = join(plate, post, cup, fingers).cut(*[cyl("z", 1.1, deck-1, deck+4, (sx*9, y0+sy*5.5)) for sx in (-1, 1) for sy in (-1, 1)], *[cyl("z", 2.3, deck+3, deck+6, (sx*9, y0+sy*5.5)) for sx in (-1, 1) for sy in (-1, 1)])
    # A post with 1 mm grooves. One stands behind for the forward reading and one beside for the sideways reading.
    ruler = join(box((-6, -3, -4), (6, 3, POINTER+3)), box((-15, -3, POINTER-9), (15, 0, POINTER+3)))
    ruler = ruler.cut(*[box((k-.2, -3.1, POINTER+3-(6 if k % 5 == 0 else 3.5)), (k+.2, -2.5, POINTER+4)) for k in range(-14, 15)])
    rows = [("stand base", base, "Both feet drop into 1.2 mm deep pockets at their designed spacing"), ("coin cup", mast, f"Bolts to the waist yoke in place of the torso. {coins} CA$2 coins put {coins*COIN['mass_g']+cup_mass:.0f} g at the height of the upper body's centre."),
            ("scale post", ruler, "Print two. Grooves are 1 mm apart.")]
    facts = dict(coins=coins, coin=COIN, upper_g=round(load, 1), centre_mm=[round(float(v), 2) for v in centre], stack_mm=round(stack, 1), cup_assumed_g=cup_mass, cup_g=round(mast.Volume()*1.24e-3, 1), pointer_mm=POINTER, mm_per_deg=round(POINTER*math.pi/180, 2), slots=slots)
    return rows, facts


def everything(robot, table):
    """name -> (shape, note) for every fixture part, plus the facts printed in the instructions."""
    out, facts = {}, {}
    for name, short, arm in (("SCS0009", "SC09", True), ("STS3032", "STS3032", False)):
        rows, f = dummy(robot.upper_spec, name, arm, robot.design)
        facts[f"dummy {short}"] = f
        out.update({f"dummy {short} {n}": (s, note) for n, s, note in rows})
    rows, facts["stand"] = stand(robot, table)
    out.update({n: (s, note) for n, s, note in rows})
    return out, facts


if __name__ == "__main__":
    r = rb.build("L2")
    parts, f = everything(r, mass_mod.table(r))
    for n, (s, note) in parts.items():
        b = s.BoundingBox()
        print(n, len(s.Solids()), round(s.Volume()/1000, 2), "cm3", [round(v, 1) for v in (b.xlen, b.ylen, b.zlen)], s.isValid())
    print(f)
