"""Build every part as a solid from design.json, weigh it, and export or reimport the assemblies.

Supplier parts are original simplified solids drawn from published dimensions. No supplier CAD is copied.
Coordinates are mm in the frame of the link that carries the part.
"""
from dataclasses import dataclass
import math

import cadquery as cq
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
import numpy as np

import design as dm

V = cq.Vector
DIR = {"x": V(1, 0, 0), "y": V(0, 1, 0), "z": V(0, 0, 1)}
COLOURS = dict(shell="#f1ede2", dark="#34333a", hair="#2f2e33", skin="#efcfa4", ink="#141414", bow="#d67476",
               metal="#a9adb3", gear="#d8a23a", servo="#4a6fa5", frame="#8aa39b", cable="#c0392b", board="#3f8f5f",
               blush="#e79c93", white="#ffffff", load="#7d5ba6")


@dataclass
class Solid:
    name: str
    link: str
    shape: object
    kind: str                # designed, supplier, provisional or cosmetic
    colour: str
    mass: float              # g
    note: str = ""


def cyl(axis, r, a, b, at=(0, 0)):
    p = {"x": (a, *at), "y": (at[0], a, at[1]), "z": (*at, a)}[axis]
    return cq.Solid.makeCylinder(r, b-a, V(*p), DIR[axis])


def ring(axis, r, hole, a, b, at=(0, 0)):
    return cyl(axis, r, a, b, at).cut(cyl(axis, hole, a, b, at))


def cone(axis, r0, r1, a, b):
    return cq.Solid.makeCone(r0, r1, b-a, V(*{"x": (a, 0, 0), "y": (0, a, 0), "z": (0, 0, a)}[axis]), DIR[axis])


def box(lo, hi):
    return cq.Solid.makeBox(*(h-l for l, h in zip(lo, hi)), V(*lo))


def extrude(points, axis, a, b):
    k = "xyz".index(axis)
    rest = [i for i in range(3) if i != k]
    def at(p):
        v = [0., 0., 0.]
        v[rest[0]], v[rest[1]], v[k] = p[0], p[1], a
        return V(*v)
    wire = cq.Wire.makePolygon([at(p) for p in points], close=True)
    d = DIR[axis]*(b-a)
    return cq.Solid.extrudeLinear(wire, [], d)


def join(*shapes):
    return shapes[0].fuse(*shapes[1:]).clean() if len(shapes) > 1 else shapes[0]


def capsule(r, z0, z1):
    """Along z between two sphere centres."""
    lo, hi = min(z0, z1), max(z0, z1)
    return join(cyl("z", r, lo, hi), cq.Solid.makeSphere(r, V(0, 0, lo), angleDegrees1=-90),
                cq.Solid.makeSphere(r, V(0, 0, hi), angleDegrees1=-90))


def servo(a, face, tabs=True):
    """Output along +y at the origin, long side along -z, output face of the case at y = face."""
    case, tab = dm.servo_box(a, face)
    body = join(box(*case), cyl("y", 4.5, face, face+a["boss"]),
                cyl("y", a["spline_radius"], face+a["boss"], face+a["boss"]+a["spline"]))
    if tabs:
        holes = [cyl("y", 1.05, tab[0][1], tab[1][1], (0, z)) for z in (tab[1][2]-2, tab[0][2]+2)]
        body = join(body, box(*tab).cut(*holes))
    return body


def turn(shape, axis, angle, at=(0, 0, 0)):
    p = V(*at)
    return shape.rotate(p, p+DIR[axis], angle)


def servo_x(a, y, z, face):
    """A torso servo. Output along +x, long side hanging down."""
    return turn(servo(a, face), "z", -90).moved(cq.Location(V(0, y, z)))


def spur(g, axis, a, b, at=(0, 0), bore=1.5):
    return cyl(axis, g["pitch_radius"], a, b, at).cut(cyl(axis, bore, a, b, at))


def miter(g, axis, sign, back):
    """Pitch solid of a miter gear with its apex at the origin, on the sign side of the axis."""
    heel = g["pitch_radius"]
    toe = heel-g["face"]*math.cos(math.pi/4)
    body = join(cone(axis, toe, heel, toe, heel), cone(axis, heel, g["hub_radius"], heel, heel+1.3),
                cyl(axis, g["hub_radius"], heel+1.3, back))
    body = body.cut(cyl(axis, g["bore"]/2, toe-1, back+1))
    if sign < 0:
        body = turn(body, "z" if axis != "z" else "x", 180)
    return body


def arm_parts(spec, top, link="arm"):
    """White shells with dark bands. Everything stays inside the 7 mm arm envelope."""
    arm = spec["arm"]
    r, w, end = arm["radius"], arm["wall"], -arm["length"]
    outer = capsule(r, -(top+r), end)
    hollow = capsule(r-w, -(top+r), end)
    def between(lo, hi, s):
        return s.intersect(box((-9, -9, lo), (9, 9, hi)))
    shell = outer.cut(hollow)
    span = -end
    elbow, wrist = -(top+.45*(span-top)), -arm["hand_from"]*span/70
    pa = spec["materials"]["PA12"]
    rows = []
    def add(name, s, colour, kind="designed", density=pa, note=""):
        rows.append(Solid(name, link, s, kind, colour, s.Volume()*density/1000, note))
    add("upper arm shell", between(elbow+2, -top, shell), "shell")
    band = capsule(r-.7, -(top+r), end)
    add("elbow band", between(elbow-2, elbow+2, band.cut(hollow)), "dark", note="Rigid. Drawn as a joint only.")
    add("forearm shell", between(wrist+1.2, elbow-2, shell), "shell")
    add("wrist band", between(wrist-1.2, wrist+1.2, band.cut(hollow)), "dark")
    hand = between(end-r, wrist-1.2, shell)
    slots = [box((-9, -.35+y, end-r), (9, .35+y, end+3)).cut(capsule(r-.6, end, end+20)) for y in (-3.4, 0, 3.4)]
    add("hand", hand.cut(*slots), "shell", note="Finger lines are 0.6 mm grooves.")
    return rows


def side_a(spec):
    d, g, mat = spec["A"], spec["gears"][spec["A"]["miter"]], spec["materials"]
    rows, pa, st, al = [], mat["PA12"], mat["steel"], mat["aluminium"]
    def add(name, link, s, kind, colour, density=None, mass=None, note=""):
        rows.append(Solid(name, link, s, kind, colour, s.Volume()*density/1000 if mass is None else mass, note))
    x0, x1 = d["base"]
    y0, y1, y2 = d["tine_inner"], d["tine_inner"]+d["tine"], d["tine_inner"]+d["tine"]+d["cheek"]
    keep = box((x0, -30, -20), (30, 30, 20))
    tine = lambda a, b: cyl("y", d["tine_radius"], a, b).intersect(keep)
    fork = join(box((x0, -y1, -d["base_half_height"]), (x1, y1, d["base_half_height"])), tine(y0, y1), tine(-y1, -y0))
    pin = cyl("y", 1., y0-1, y1+1, (0, -7.6))
    fork = fork.cut(cyl("x", d["flare_radius"], x0-1, x1+1), cyl("y", 3, y0-1, y1+1), cyl("y", 3, -y1-1, -y0+1), pin,
                    cyl("x", 1., x0-1, x1+1, (-11.2, 0)))
    add("fork", "carrier", fork, "designed", "frame", pa, note="PA12. 2 mm pin holes set both zeros.")
    for s, a, b in (("front", y1, y2), ("rear", -y2, -y1)):
        add(f"{s} shoulder cap", "carrier", tine(a, b), "cosmetic", "shell", pa)
    for s, a in (("front", y0), ("rear", -y1)):
        add(f"{s} axle bearing", "carrier", ring("y", 3, 1.5, a, a+2.5), "supplier", "metal", mass=.33, note="MR63, 3 x 6 x 2.5")
    end = d["tube_end"]
    flare = d["flare_from"]
    tube = join(ring("x", d["tube_radius"], 3, end, flare+.4), ring("x", d["flare_radius"], 4.2, flare+.4, x1),
                ring("x", d["flare_radius"], 3, flare, flare+.4))
    add("front tube", "carrier", tube, "designed", "metal", al, note="Flared to clear the gear hub. Runs in one MR128 bearing and on the inner shaft.")
    for i, a in enumerate((end, end+2.5)):
        add(f"shaft bearing {i+1}", "carrier", ring("x", 3, 1.5, a, a+2.5), "supplier", "metal", mass=.33, note="MR63")
    add("drive miter gear", "carrier", miter(g, "x", -1, g["mount"]-d["hub_trim"]), "supplier", "gear", mass=g["mass"], note=f"KHK {g['part']} as a pitch solid, hub shortened 1.1 mm")
    l0, l1 = d["lug_inner"], d["lug_inner"]+d["lug"]
    r = d["lug_radius"]
    lug = lambda a, b: join(cyl("y", r, a, b), box((-r, a, -d["bridge"][1]), (r, b, 0)))
    neck = cyl("z", spec["arm"]["neck_radius"], -(d["shell_from"]+7), -d["bridge"][0])
    root = join(lug(l0, l1), lug(-l1, -l0), box((-r, -l1, -d["bridge"][1]), (r, l1, -d["bridge"][0])), neck)
    root = root.cut(cyl("y", g["hub_radius"], l0-1, l1+1), cyl("y", 1.5, -l1-1, -l0+1), cyl("y", 1., l0-1, l1+1, (0, -7.6)))
    add("arm root", "arm", root, "designed", "frame", pa, note="Two lugs straddle the drive gear.")
    add("side axle", "arm", cyl("y", 1.5, -y1, y1), "designed", "metal", st, note="3 mm steel, pinned to the gear and both lugs")
    add("driven miter gear", "arm", miter(g, "y", d["gear_side"], l1), "supplier", "gear", mass=g["mass"], note="Hub trimmed to the lug")
    shells = arm_parts(spec, d["shell_from"])
    shells[0].shape = shells[0].shape.cut(root)
    return rows+shells


def side_b(spec):
    d, a, mat = spec["B"], spec["actuators"][spec["B"]["side_servo"]], spec["materials"]
    rows, pa, st, al = [], mat["PA12"], mat["steel"], mat["aluminium"]
    def add(name, link, s, kind, colour, density=None, mass=None, note=""):
        rows.append(Solid(name, link, s, kind, colour, s.Volume()*density/1000 if mass is None else mass, note))
    shapes = {n: s for n, _, s, _ in dm.shoulder("B", spec)}
    lo = lambda n: shapes[n].v.min(0)
    hi = lambda n: shapes[n].v.max(0)
    w = a["case"][0]/2
    face = hi("servo case")[1]
    add("shoulder servo", "carrier", servo(a, face), "supplier", "servo", mass=a["mass"], note=f"{d['side_servo']}. Rides on the front axis.")
    x0, x1 = lo("cradle plate")[0], hi("cradle plate")[0]
    rear, back = lo("cradle back")[1], hi("cradle back")[1]
    t0, t1 = lo("servo tabs"), hi("servo tabs")
    lead = spec["B"]["cable"]
    shelf = lambda z0, z1: box((x0, t0[1]-d["shelf"], z0), (t1[0], t0[1], z1))
    cradle = join(box((x0, rear, t0[2]), (x1, t0[1]+3, t1[2])), box((x0, rear, -7), (w, back, 7)),
                  shelf(hi("servo case")[2], t1[2]), shelf(t0[2], lo("servo case")[2]))
    slot = box((x0-1, rear-1, -14-2), (x0+2*lead["radius"]-.35, 1.8, -14+2))
    slot = join(slot, box((x0-1, -1.8, -14), (x0+2*lead["radius"]-.35, 1.8, 1.8)))
    cradle = cradle.intersect(join(cyl("y", 11.95, rear-1, 30), box((-9, rear-1, -40), (9, 30, 0))))
    cradle = cradle.cut(slot, cyl("x", d["bore_radius"], x0-1, x1+1), cyl("y", 1.5, rear-1, back+1),
                        cyl("y", 1., rear-1, back+1, (0, -5.4)), cyl("x", 1., x0-1, x1+1, (rear+5, 7.6)),
                        *[cyl("y", .8, t0[1]-4, t0[1]+1, (0, z)) for z in (t1[2]-2, t0[2]+2)])
    add("cradle", "carrier", cradle, "designed", "frame", pa, note="PA12. Holds the servo by its tabs and the rear idler pin.")
    zi0, zi1 = lo("idler tine")[1], hi("idler tine")[1]
    add("idler pin", "carrier", cyl("y", 1.5, zi0, back), "designed", "metal", st)
    ribbon = join(box((x0-.35, rear+1, -14-1.6), (x0+.95, 1.6, -14+1.6)), box((x0-.35, -1.6, -14), (x0+.95, 1.6, 1.6)))
    add("servo lead", "carrier", ribbon, "provisional", "cable", mass=.6, note="Three leads. They turn into the hollow front shaft.")
    # Extend the 10 mm land under the entire gear, leaving the 8 mm journal
    # inside the inner bearing. The gear plane is in the torso frame.
    land = d["front_plane"][0] - (spec["head"]["width"]/2-spec["head"]["overhang"])
    tube = ring("x", d["tube_radius"], d["bore_radius"], land, x0)
    tube = join(tube, ring("x", 4, d["bore_radius"], d["tube_end"], land)).cut(ribbon)
    add("front tube", "carrier", tube, "designed", "metal", al, note="Two bearings 9.7 mm apart. The servo lead passes through.")
    ty0, ty1 = lo("drive tine")[1], hi("drive tine")[1]
    leg = lambda a_, b_: join(cyl("y", d["tine_radius"], a_, b_), box((-d["tine_half"], a_, -d["bridge"][1]), (d["tine_half"], b_, 0)))
    neck = cyl("z", spec["arm"]["neck_radius"], -(d["shell_from"]+7), -d["bridge"][0])
    sx, sz, sr = d["plate_screws"]
    holes = [cyl("y", sr, ty0-6, ty1+1, (x, sz)) for x in (-sx, sx)]
    yoke = join(leg(zi0, zi1), box((-d["tine_half"], zi0, -d["bridge"][1]), (d["tine_half"], ty0, -d["bridge"][0])), neck)
    yoke = yoke.cut(cyl("y", 3, zi0-1, zi1+1), cyl("y", 1., zi0-1, zi1+1, (0, -5.4)), *holes)
    add("yoke", "arm", yoke, "designed", "frame", pa, note="PA12. Open at the front so it can pass the servo spline.")
    clamp = d["drive_fix"] == "clamp"
    plate = leg(ty0, ty1).cut(cyl("y", a["spline_radius"], ty0-1, ty1+1), *holes, *[cyl("y", 1.5, ty1-.9, ty1+1, (x, sz)) for x in (-sx, sx)])
    if clamp:                   # split hub, because the spline fills the whole plate and leaves no room for a screw head
        mid = (ty0+ty1)/2+d["clamp_offset"]
        plate = plate.cut(box((-.3, ty0-1, 0), (.3, ty1+1, 9)), cyl("x", .8, -9, 9, (mid, 3.95)), cyl("y", 4.5+d["boss_clearance"], ty0-1, face+a["boss"]+d["boss_clearance"]))
        add("clamp screw", "arm", cyl("x", .8, -2.6, 2.6, (mid, 3.95)), "supplier", "metal", st, note="M1.6 x 5 across the split hub")
    add("drive plate", "arm", plate, "designed", "frame", pa, note="Separate front tine with the spline moulded or a metal insert")
    add("plate screws", "arm", cq.Compound.makeCompound([join(cyl("y", sr, ty0-5, ty1-.9), cyl("y", 1.5, ty1-.9, ty1)).moved(cq.Location(V(x, 0, sz))) for x in (-sx, sx)]),
        "supplier", "metal", st, note="Two M1.6 x 8")
    add("idler bearing", "arm", ring("y", 3, 1.5, zi0+(zi1-zi0-2.5)/2, zi1-(zi1-zi0-2.5)/2), "supplier", "metal", mass=.33, note="MR63")
    c = d["cheek"]
    if not clamp:
        add("horn screw", "arm", join(cyl("y", 1., ty1-2.6, ty1), cyl("y", 1.9, ty1, ty1+c)), "supplier", "metal", st, note="M2 x 4, reached from outside")
    for s, a_, b_ in (("front", ty1, ty1+c), ("rear", zi0-c, zi0)):
        cap = cyl("y", d["cheek_radius"], a_, b_)
        opening = a["spline_radius"]+.2 if clamp else 2.1
        add(f"{s} shoulder cap", "arm", cap.cut(cyl("y", opening, a_-1, b_+1)) if s == "front" else cap, "cosmetic", "shell", pa)
    shells = arm_parts(spec, d["shell_from"])
    shells[0].shape = shells[0].shape.cut(yoke)
    return rows+shells


def torso_parts(key, spec):
    t, d, mat = spec["torso"], spec[key], spec["materials"]
    pivot = spec["head"]["width"]/2-spec["head"]["overhang"]
    w, dy, z0, z1, wall = t["half_width"], t["half_depth"], t["bottom"], t["top"], t["wall"]
    rows, pa, st, al = [], mat["PA12"], mat["steel"], mat["aluminium"]
    def add(name, s, kind, colour, density=None, mass=None, note=""):
        rows.append(Solid(name, "torso", s, kind, colour, s.Volume()*density/1000 if mass is None else mass, note))
    round_ = lambda b, r: cq.Workplane(obj=b).edges().fillet(r).val()
    outer = round_(box((-w, -dy, z0), (w, dy, z1)), t["round"])
    inner = round_(box((-w+wall, -dy+wall, z0+wall), (w-wall, dy-wall, z1-wall)), t["round"]-wall)
    skin = outer.cut(inner)
    ob = d["outer_bearing"]
    rb = ob["od"]/2
    seat = [ring("x", rb+ob["seat"], rb, 16, w-wall+.5), ring("x", rb+ob["seat"], rb, -(w-wall+.5), -16)]
    n = spec["neck"]["radius"]
    ly, lz = t["low_screws"]
    half, up = t["spine"]/2, rb+ob["seat"]+(.5 if key == "B" else 1.6)
    posts = [ring("x", 2.3, 1.1, half+.1, w-wall+.5, (y, lz)) for y in (-ly, ly)]
    posts += [ring("x", 2.3, 1.1, -(w-wall+.5), -half-.1, (y, lz)) for y in (-ly, ly)]
    drill = [cyl("x", 1.1, -w-1, w+1, (y, lz)) for y in (-ly, ly)]+[cyl("x", 1.1, a_, b_, (0, up)) for a_, b_ in ((-w-1, -16), (16, w+1))]
    skin = join(skin, *seat).cut(cyl("x", rb, -w-1, -16), cyl("x", rb, 16, w+1), cyl("z", n-1.9, z1-5, z1+1))
    skin = join(skin, *posts).cut(*drill)
    add("torso right shell", skin.intersect(box((.05, -40, -99), (99, 40, 99))), "designed", "dark", pa, note="Carries its own bearing. Comes off sideways with the arm.")
    add("torso left shell", skin.intersect(box((-99, -40, -99), (-.05, 40, 99))), "designed", "dark", pa, note="Mirror of the right shell")
    for name, x in (("right", 1), ("left", -1)):
        long = [cyl("x", 1., *sorted((x*.1, x*(w-1.2))), (y, lz)) for y in (-ly, ly)]
        add(f"{name} shell screws", cq.Compound.makeCompound(long+[cyl("x", 1., *sorted((x*d["rib_screw_from"], x*(w-.2))), (0, up))]), "supplier", "metal", st, note="Three M2 into the cassette")
    turned = lambda s: turn(s, "z", 180)
    def frame(rib, servos, rib_hole):
        """The cassette: a spine plate, the servo pads, both inner bearing seats and the neck."""
        plate = join(box((-half, -19.5, -24), (half, 19.5, 6.5)), box((-half, -15.2, z0+wall+.2), (half, 15.2, -24)),
                     box((-half, -7.2, 6.5), (half, 7.2, z1-wall-2)))
        collar = join(cyl("z", n-2, z1-wall-2, z1+.1), cyl("z", n, z1+.1, spec["head"]["edge"]-.6))
        body = join(plate, rib, collar)
        cuts, pads = [], []
        for at, face in servos:
            case, tab = dm.servo_box(spec["actuators"]["STS3032"], face)
            grow = .3
            window = turn(box((case[0][0]-grow, -40, case[0][2]-grow), (case[1][0]+grow, 40, case[1][2]+grow)), "z", -90).moved(cq.Location(V(0, *at)))
            cuts += [window.intersect(box((-8, -40, -99), (8, 40, 99))), ]
            deep = tab[0][1]
            for zc, zd in ((case[1][2]+grow, tab[1][2]), (tab[0][2], case[0][2]-grow)):
                pad = box((half-.5 if deep > half+.01 else -half, at[0]-5.5, at[1]+zc), (deep, at[0]+5.5, at[1]+zd))
                hole = cyl("x", .8, -half, deep+.1, (at[0], at[1]+(tab[1][2]-2 if zc > 0 else tab[0][2]+2)))
                pads.append((pad, hole))
        everything = [pad for pad, _ in pads]+[turned(pad) for pad, _ in pads]
        body = join(body, *everything).cut(*cuts, *[turned(c) for c in cuts], *[h for _, h in pads], *[turned(h) for _, h in pads])
        body = body.cut(cyl("z", n-3, -1, 40).cut(box((-20, -20, -2), (20, 20, z1-wall-2))), *rib_hole,
                        *drill, *[cyl("x", 1., *sorted((x*4, x*13)), (0, up)) for x in (-1, 1)])
        # Integral socket in the stationary neck. The bore represents the
        # spline pitch surface, with clearance to the rotating servo boss.
        top = spec["head"]["edge"]
        yaw = spec["actuators"]["STS3032"]
        socket_top = top + spec["head"]["wall"] + .3 - spec["neck"]["socket_clearance"]
        body = join(body, ring("z", n-3, yaw["spline_radius"], top-5, top-.6),
                    ring("z", n-3.2, yaw["spline_radius"], top-.6, socket_top))
        solids = sorted(body.Solids(), key=lambda s: -s.Volume())
        if len(solids) > 1 and solids[1].Volume() > 1:
            raise ValueError(f"The cassette falls into {len(solids)} pieces")
        return solids[0]
    both = lambda f: [f, turn(f, "z", 180)]
    def pair(name, s, *a, **k):
        for side, x in zip(("right", "left"), both(s)):
            add(f"{side} {name}", x, *a, **k)
    pair("outer bearing", ring("x", rb, d["tube_radius"], 16, 16+ob["width"]), "supplier", "metal", mass=ob["mass"], note=ob["name"])
    sts = spec["actuators"][d["front_servo"]]
    g = spec["gears"]["spur26"]
    p0, p1 = d["front_plane"]
    y, z = d["front_servo_at"]
    pair("front servo", servo_x(sts, y, z, p0-sts["boss"]-.1), "supplier", "servo", mass=sts["mass"], note=d["front_servo"])
    if key == "A":
        b = spec["belt"]
        for name, at, bore in (("front tube pulley", (0, 0), d["tube_radius"]), ("front servo pulley", (y, z), sts["spline_radius"])):
            pair(name, ring("x", b["pitch_radius"]-.36, bore, p0, p1, at), "provisional", "gear", al, note="GT2, 18 teeth, pitch solid")
        ux, uy = np.array([y, z])/math.hypot(y, z)
        nrm = np.array([-uy, ux])*b["outer_radius"]
        outline = lambda r: join(cyl("x", r, p0, p1), cyl("x", r, p0, p1, (y, z)),
                                 extrude([tuple(c*r/b["outer_radius"]+e) for c, e in ((nrm, np.zeros(2)), (nrm, np.array([y, z])), (-nrm, np.array([y, z])), (-nrm, np.zeros(2)))], "x", p0, p1))
        pair("front belt", outline(b["outer_radius"]).cut(outline(b["pitch_radius"]-.35)), "provisional", "ink", mass=.6, note="3 mm belt envelope")
        ss = spec["actuators"][d["side_servo"]]
        s0, s1 = d["side_plane"]
        sy, sz = d["side_servo_at"]
        pair("side servo", servo_x(ss, sy, sz, s0-ss["boss"]-.1), "supplier", "servo", mass=ss["mass"], note=d["side_servo"]+", fixed in the torso")
        pair("side servo gear", spur(g, "x", s0, s1, (sy, sz), ss["spline_radius"]), "provisional", "gear", mat["acetal"], note="0.5 module, 26 teeth, pitch solid")
        pair("side shaft gear", spur(g, "x", s0, s1), "provisional", "gear", mat["acetal"])
        m = spec["gears"][d["miter"]]
        pair("side drive shaft", cyl("x", 1.5, 4.6, pivot-(m["mount"]-m["total"])-.4), "designed", "metal", st, note="3 mm steel through the hollow front tube")
        pair("inner shaft bearing", ring("x", 3, 1.5, 4.6, 7.1), "supplier", "metal", mass=.33, note="MR63 in the centre rib")
        rib = join(box((-7.1, -5.5, -5), (7.1, 5.5, 5)), box((-7.1, -5.5, 5), (-4.6, 5.5, z1-wall)), box((4.6, -5.5, 5), (7.1, 5.5, z1-wall)))
        add("cassette", frame(rib, [((y, z), p0-sts["boss"]-.1), ((sy, sz), s0-ss["boss"]-.1)], [cyl("x", 3, 4.6, 8), cyl("x", 3, -8, -4.6), cyl("x", 1.9, -8, 8)]), "designed", "frame", pa,
            note="Spine, servo pads, inner bearing seats and neck in one part")
    else:
        pair("front servo gear", spur(g, "x", p0, p1, (y, z), sts["spline_radius"]), "provisional", "gear", mat["acetal"], note="0.5 module, 26 teeth, pitch solid")
        pair("front tube gear", spur(g, "x", p0, p1, bore=d["tube_radius"]), "provisional", "gear", mat["acetal"], note="Pitch solid bonded to tube land. Bond strength unverified.")
        pair("inner bearing", ring("x", 6, 4, 8, 11.5), "supplier", "metal", mass=1.1, note="MR128, 8 x 12 x 3.5")
        rib = join(box((-11.5, -6.8, -7), (-8, 6.8, 7)), box((8, -6.8, -7), (11.5, 6.8, 7)), box((-11.5, -6.8, 7), (11.5, 6.8, z1-wall)))
        add("cassette", frame(rib, [((y, z), p0-sts["boss"]-.1)], [cyl("x", 6, -12, 12)]), "designed", "frame", pa,
            note="Spine, servo pads, inner bearing seats and neck in one part")
        pair("servo lead in the shaft", cyl("x", 1.6, 2, pivot+d["plate"][0]-.4), "provisional", "cable", mass=.4, note="Twists with the front axis")
    cw, cd, ch = t["controller"]
    zc = z0+wall+3
    y1 = dy-wall-.3
    add("controller space", box((-cw/2, y1-cd, zc), (cw/2, y1, zc+ch)), "provisional", "board", mass=t["controller_g"], note="Reserved volume")
    pw, pd, ph = t["power"]
    add("power connector space", box((-pw/2, y1-pd, zc+ch+1), (pw/2, y1, zc+ch+1+ph)), "provisional", "board", mass=t["power_g"], note="Reserved volume")
    return rows


def head_parts(spec):
    h, mat = spec["head"], spec["materials"]
    w, dy, z0 = h["width"]/2, h["depth"]/2, h["edge"]
    z1, pa = z0+h["height"], mat["PA12"]
    rows = []
    def add(name, s, kind, colour, density=None, mass=None, note=""):
        rows.append(Solid(name, "head", s, kind, colour, s.Volume()*density/1000 if mass is None else mass, note))
    def rounded(inset):
        W, D, a, b = w-inset, dy-inset, z0+inset, z1-inset
        c, e = h["chamfer_width"], h["chamfer_depth"]
        outline = box((-W, -D, a), (W, D, b))
        block = cq.Workplane(obj=outline).edges("|Y and >Z").fillet(30-inset).edges("|Z").fillet(min(20., D-2)-inset).val()
        if e:
            k = e/c
            # Cut plane offset inward by the inset.
            off = inset*math.sqrt(1+k*k)
            line = lambda x: z0+(x-(w-c))*k+off
            pts = [(w-c-6, line(w-c-6)), (w+2, line(w+2)), (w+2, a-6), (w-c-6, a-6)]
            block = block.cut(extrude(pts, "y", -D-1, D+1), extrude([(-x, z) for x, z in pts], "y", -D-1, D+1))
        return block
    solid = rounded(0)
    hollow = rounded(h["wall"])
    face_box = box((-w+13, dy-1, z0+4), (w-13, dy+1, z0+46))
    neck = cyl("z", spec["neck"]["radius"]+1, z0-1, z0+h["wall"]+1)
    shell = solid.cut(hollow).cut(neck)
    lines = [box((x-.3, dy-.5, z0+46), (x+.3, dy+1, z0+66)) for x in (-26, -9, 9, 26)]
    hair = shell.cut(face_box, *lines)
    # Two integral rails bridge the neck opening. Both tab undersides
    # are bonded to seats, clear of the case when inserted from above.
    a = spec["actuators"]["STS3032"]
    case, tab = dm.servo_box(a, 0.)
    floor = z0+h["wall"]
    seat = floor+a["boss"]+.3-tab[1][1]
    inner = spec["neck"]["radius"]+1.5
    outer = inner+spec["neck"]["rail_width"]
    lo, hi = tab[0][2]+.3, tab[1][2]-.3
    rails = [box((x, lo, floor), (x+spec["neck"]["rail_width"], hi, seat)) for x in (-outer, inner)]
    pads = [box((-outer, y, floor+2), (outer, end, seat))
            for y, end in ((lo, case[0][2]-.4), (case[1][2]+.4, hi))]
    hair = join(hair, *rails, *pads)
    add("hair shell", hair, "designed", "hair", pa, note="Shell with integral seats for both yaw servo tabs. Bond strength unverified.")
    add("face", solid.intersect(box((-w+13, dy-1, z0+4), (w-13, dy-.35, z0+46))), "cosmetic", "skin", pa)
    def slot(x, z, half_w, half_h, a, b):
        r = half_w
        return join(box((x-half_w, a, z-half_h+r), (x+half_w, b, z+half_h-r)), cyl("y", r, a, b, (x, z-half_h+r)), cyl("y", r, a, b, (x, z+half_h-r)))
    f = dy-.35
    for s in (-1, 1):
        eye = slot(s*20, z0+31, 6.2, 10.5, f, f+.2)
        light = slot(s*20, z0+31, 2.6, 7.5, f, f+.3)
        name = "right" if s > 0 else "left"
        add(f"{name} eye", eye.cut(light), "cosmetic", "ink", pa)
        add(f"{name} eye light", light, "cosmetic", "white", pa)
        add(f"{name} blush", slot(s*28.5, z0+16.5, 2.6, 2.61, f, f+.15), "cosmetic", "blush", pa)
    smile = ring("y", 9, 8.1, f, f+.2, (0, z0+19)).intersect(box((-6.5, 0, z0), (6.5, dy+1, z0+13.5)))
    add("smile", smile, "cosmetic", "ink", pa)
    y, z = h["ear_forward"], z0+h["ear_up"]
    for s in (-1, 1):
        a, b = sorted((s*w, s*(w+h["ear_out"])))
        pod = cyl("x", h["ear_radius"], a, b, (y, z))
        pod = pod.cut(ring("x", h["ear_radius"]-3.6, h["ear_radius"]-4.2, *((b-.5, b) if s > 0 else (a, a+.5)), (y, z)))
        add(f"{'right' if s > 0 else 'left'} ear", pod, "cosmetic", "shell", mass=pod.Volume()*pa/1000*.35, note="Hollow pod, 35 percent of solid")
    bz, (b0, b1), bw = z1+7, h["bow_y"], h["bow_half_width"]
    for s in (-1, 1):
        wing = extrude([(s*5.5, bz-2.5), (s*bw, bz-9+.2), (s*(bw-2), bz+h["bow_height"]-7.4), (s*5.5, bz+3)], "y", b0, b1)
        add(f"{'right' if s > 0 else 'left'} bow wing", cq.Workplane(obj=wing).edges("|Y").fillet(1.8).val(), "cosmetic", "bow", mass=1.5, note="Hollow")
    add("bow knot", box((-5.5, b0-.0, bz-4), (5.5, b1, bz+4)), "cosmetic", "bow", mass=.6)
    a = spec["actuators"]["STS3032"]
    yaw = turn(servo(a, 0), "x", -90).moved(cq.Location(V(0, 0, z0+h["wall"]+a["boss"]+.3)))
    add("yaw servo", yaw, "supplier", "servo", mass=a["mass"], note="STS3032, fixed to head rails. Spline seats in the stationary neck socket.")
    q = h["display"]
    add("face display space", box((-q["half_width"], q["y"][0], z0+q["z"][0]), (q["half_width"], q["y"][1], z0+q["z"][1])),
        "provisional", "board", mass=h["contents_g"], note="Reserved volume with driver")
    k = h["boss"]
    for sx in (-1, 1):
        for sy in (-1, 1):
            post = cyl("z", k["radius"], z0+h["wall"], z0+h["wall"]+k["height"], (sx*k["x"], sy*k["y"])).cut(cyl("z", .8, z0+h["wall"], z0+20, (sx*k["x"], sy*k["y"])))
            add(f"head boss {'right' if sx > 0 else 'left'} {'front' if sy > 0 else 'rear'}", post, "designed", "frame", pa)
    return rows


def assembly(key, spec, sides=("right", "left")):
    """All solids in their own link frames."""
    rows = head_parts(spec)+torso_parts(key, spec)
    local = (side_a if key == "A" else side_b)(spec)
    for side in sides:
        for r in local:
            s = r.shape if side == "right" else r.shape.mirror("YZ")
            rows.append(Solid(f"{side} {r.name}", f"{side}_{r.link}", s, r.kind, r.colour, r.mass, r.note))
    return rows


def properties(shape):
    """Volume in mm3, centre in mm and the spread of volume about the centre in mm5. The CAD kernel's quick way, Shape.Volume(), is up to 2 percent off for a smooth shoe or hand, so this one refines until it settles."""
    found = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, found, 1e-6, False, False)
    m = found.MatrixOfInertia()
    return found.Mass(), np.array(found.CentreOfMass().Coord()), np.array([[m.Value(i, k) for k in (1, 2, 3)] for i in (1, 2, 3)])


def weigh(rows):
    """Mass in g, centre in mm and inertia about the link origin in kg.m2, with uniform density inside each part."""
    total, moment, inertia = 0., np.zeros(3), np.zeros((3, 3))
    for r in rows:
        volume, c, own = properties(r.shape)
        own = own*(r.mass/volume)                               # g.mm2 about its centre
        total += r.mass
        moment += r.mass*c
        inertia += own+r.mass*((c@c)*np.eye(3)-np.outer(c, c))
    return dict(mass_g=total, centre_mm=(moment/total if total else moment).tolist(), inertia_kgm2=(inertia*1e-9).tolist())


def place(rows, frames):
    """Move solids from link frames to a pose. frames come from design.frames for one pose."""
    out = []
    for r in rows:
        m, p = (np.asarray(x)[0] for x in frames[r.link])
        out.append(r.shape.moved(cq.Location(cq.Plane(V(*p), V(*m[:, 0]), V(*m[:, 2])))))
    return out
