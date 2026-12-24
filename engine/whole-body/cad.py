"""Every part of the whole robot as a solid, in the frame of the link that carries it.

The upper body is engine/shoulder's own B2 solids. The two lower bodies and the torso contents are drawn here from
design.json. Supplier parts are plain original solids drawn from published dimensions, not supplier CAD.
"""
import math

import cadquery as cq
import numpy as np

import robot as rb
from upper import sd
from upper import dm

Solid, V = sd.Solid, cq.Vector
box, cyl, ring, join, turn = sd.box, sd.cyl, sd.ring, sd.join, sd.turn
STEEL, PA = 7.85, 1.01
sd.COLOURS.setdefault("printed", "#e9b44c")
sd.COLOURS.update(printed="#e9b44c", printed2="#d98e4a", battery="#5b8c5a", shoe="#d67476")


def shift(s, x=0., y=0., z=0.):
    return s.moved(cq.Location(V(x, y, z)))


def slab(p, q, r, axis, a, b):
    """A bar with round ends between two points of the plane across an axis."""
    p, q = np.array(p, float), np.array(q, float)
    d = q-p
    if math.hypot(*d) < 1e-6:
        return cyl(axis, r, a, b, tuple(p))
    n = np.array([-d[1], d[0]])/math.hypot(*d)*r
    return join(cyl(axis, r, a, b, tuple(p)), cyl(axis, r, a, b, tuple(q)), sd.extrude([tuple(p+n), tuple(p-n), tuple(q-n), tuple(q+n)], axis, a, b))


class Drive:
    """A servo, its pocket and the fork it turns, all along +X with the output at the origin and the case hanging down -Z.

    u counts from the back of the case. Position x = u - middle, so the whole stack is centred.
    """
    def __init__(self, design, servo):
        self.d, self.a, self.s = design, servo, rb.stack(design, servo)
        self.mid = self.s["middle"]
        self.near, self.far = servo["axis_from_end"], servo["case"][1]-servo["axis_from_end"]
        self.half = servo["case"][0]/2
        self.tab_far = servo["tab_length"]-servo["tab_axis_near"]
        self.wall = design["L10"]["wall"]
        self.pocket = design["fit"]["pocket"]

    def x(self, name):
        return self.s[name]-self.mid

    def servo(self, keep="far"):
        """keep names the mounting tab that stays: far, near or both."""
        a = self.a
        s = sd.servo(a, self.s["face"])
        z0, z1 = {"far": (-99, self.near), "near": (-self.far, 99), "both": (-99, 99), "none": (-self.far, self.near)}[keep]
        s = s.intersect(box((-50, -50, z0), (50, 90, z1)))
        return shift(turn(s, "z", -90), -self.mid)

    def horn(self, both=True):
        """The supplied arm horn, trimmed. It sits in the driven part."""
        h, f = self.d["stack"]["horn"], self.s["face"]+self.a["boss"]+.1
        top = f+h["hub_height"]
        arm = box((top-h["arm_thick"], -h["arm_width"]/2, -h["trim"]), (top, h["arm_width"]/2, h["trim"] if both else 0))
        s = join(cyl("x", h["hub_radius"], f, top), arm).cut(cyl("x", self.a["spline_radius"], f-1, f+self.a["spline"]))
        return shift(s, -self.mid)

    def screws(self, both=True):
        """Two horn screws from outside and the centre screw into the spline."""
        h, f = self.d["stack"]["horn"], self.s["face"]+self.a["boss"]+.1
        top, r = f+h["hub_height"], .6
        rows = [cyl("x", r, top-3.2, top+.5, (0, z)) for z in ((-7.2, 7.2) if both else (-7.2, -5.0))]
        return shift(cq.Compound.makeCompound(rows+[cyl("x", 1.7, top+.02, top+.6)]), -self.mid)

    def hub(self, body, both=True):
        """Cut the seat for the horn into a driven plate. The seat is open along the horn, so the fork can slide on."""
        h, f = self.d["stack"]["horn"], self.s["face"]+self.a["boss"]+.1
        top, g = f+h["hub_height"], .12
        z = (-h["trim"]-g, 30) if not both else (-h["trim"]-g, h["trim"]+g)
        cuts = [shift(box((top-h["arm_thick"]-g, -h["arm_width"]/2-g, z[0]), (99, h["arm_width"]/2+g, z[1])), -self.mid),
                shift(join(cyl("x", h["hub_radius"]+.15, 0, 99), box((0, -h["hub_radius"]-.15, 0), (99, h["hub_radius"]+.15, 30))), -self.mid)]
        return body.cut(*cuts)

    def pocket_walls(self, tab="far", bare_front=None, extra=()):
        """The printed cradle. Its closed back carries the idler pin and the servo slides in along the axis."""
        g, w, s = self.pocket, self.wall, self.s
        h, lo, hi = self.half+g, -self.far-g, self.near+g
        end = self.a["tab_z"][0]
        outer = box((s["cradle"], -h-w, lo-w), (end, h+w, hi+w))
        if tab in ("far", "none"):
            # The axis end stays inside the swing of the neighbouring link, and its closed back is narrower still so a rolled
            # leg clears the sole and the torso.
            swing = join(cyl("x", 8.65, s["cradle"], end), box((s["cradle"], -h-w, lo-w), (end, h+w, -4.6)))
            back = join(cyl("x", 6., s["cradle"], -.2), box((s["cradle"], -h-w, lo-w), (-.2, h+w, -4.2)), box((-.2, -99, -99), (99, 99, hi)))
            outer = outer.intersect(swing).intersect(back)
        if tab in ("far", "both"):
            outer = join(outer, box((end-6, -self.half, -self.tab_far), (end, self.half, lo-w+.2)))
        if tab in ("near", "both"):
            outer = join(outer, box((end-6, -self.half, hi), (end, self.half, self.a["tab_axis_near"])))
        body = join(outer, *extra) if extra else outer
        body = body.cut(box((-g, -h, lo), (99, h, hi)), cyl("x", self.d["stack"]["pin_radius"], s["cradle"]-1, .5))
        holes = {"far": [-self.tab_far+2], "near": [self.a["tab_axis_near"]-2], "both": [-self.tab_far+2, self.a["tab_axis_near"]-2], "none": []}[tab]
        if holes:
            body = body.cut(*[cyl("x", self.d["stack"]["screw"], end-5.5, end+1, (0, z)) for z in holes])
        if bare_front:
            body = body.cut(box((-99, h-.01, bare_front), (99, 99, 99)))
        return shift(body, -self.mid)

    def tab_screws(self, tab="far"):
        e = self.a["tab_z"]
        holes = {"far": [-self.tab_far+2], "near": [self.a["tab_axis_near"]-2], "both": [-self.tab_far+2, self.a["tab_axis_near"]-2]}[tab]
        return shift(cq.Compound.makeCompound([join(cyl("x", self.d["stack"]["screw"], e[0]-5, e[1], (0, z)), cyl("x", 1.5, e[1], e[1]+1., (0, z))) for z in holes]), -self.mid)

    def pin(self):
        s = self.s
        return shift(cyl("x", self.d["stack"]["pin_radius"], s["idler_out"], -.3), -self.mid)

    def plates(self, reach, half=None):
        """Both fork cheeks along -Z from the axis to reach, with the idler hole and the horn seat."""
        s, r = self.s, self.d["stack"]["disc_radius"]
        hub = shift(join(cyl("x", r, s["hub_in"], s["hub_out"]), box((s["hub_in"], -(half or r), reach), (s["hub_out"], half or r, 0))), -self.mid)
        idle = shift(join(cyl("x", r-2, s["idler_out"], s["idler_in"]), box((s["idler_out"], -(half or r)+2, reach), (s["idler_in"], (half or r)-2, 0))), -self.mid)
        return hub, idle.cut(shift(cyl("x", self.d["stack"]["pin_radius"], -99, 0), -self.mid))


def adder(rows, density=PA):
    def add(name, link, s, kind="designed", colour="printed", mass=None, density=density, note=""):
        rows.append(Solid(name, link, s, kind, colour, s.Volume()*density/1000 if mass is None else mass, note))
    return add


def leads(add, link, name, points, mass, r=.9):
    """A servo lead as a round run through points."""
    pieces = []
    for p, q in zip(points, points[1:]):
        p, q = np.array(p, float), np.array(q, float)
        n = np.linalg.norm(q-p)
        pieces += [cq.Solid.makeCylinder(r, n, V(*p), V(*((q-p)/n)))]
    add(name, link, join(*pieces), "provisional", "cable", mass=mass, note="Lead envelope, about 1.8 mm across")


def ten(robot):
    """Right leg in link frames, mirrored for the left. Torso-fixed pelvis parts are drawn once."""
    dims, d, design, spec = robot.dims, robot.dims["d"], robot.design, robot.upper_spec
    kinds = {k: rb.actuator(spec, v) for k, v in dims["kind"].items()}
    P = {k: Drive(design, a) for k, a in kinds.items()}
    half, x = dims["half"], dims["leg_x"]
    local, rows = [], []
    add, tor = adder(local), adder(rows)
    lead = design["servo_lead_g"]
    g, w = design["fit"]["pocket"], d["wall"]
    # --- thigh: hip servo hanging down, knee servo pointing forward
    hip, knee = P["hip_pitch"], P["knee"]
    down = lambda s: shift(turn(s, "x", 90), 0, 0, -half)       # long side forward
    a0, a1 = hip.x("cradle"), hip.a["tab_z"][0]-hip.mid
    top, bottom = -hip.far-g-w+.3, -half+knee.half+g+w-.3
    tube = box((a0, -hip.half-g-w, bottom), (a1, hip.half+g+w, top)).cut(box((a0+1.4, -hip.half-g, bottom-1), (a1-1.4, hip.half+g, top+1)))
    thigh = join(hip.pocket_walls("far", bare_front=-13.0), tube, down(knee.pocket_walls("far")))
    thigh = thigh.cut(shift(box((-g, -hip.half-g, -hip.far-g), (99, hip.half+g, hip.near+g)), -hip.mid), down(shift(box((-g, -knee.half-g, -knee.far-g), (99, knee.half+g, knee.near+g)), -knee.mid)))
    add("thigh", "thigh", thigh, note="Two servo pockets in one print. Servos slide in from the outside of the leg.")
    add("hip pitch servo", "thigh", hip.servo(), "supplier", "servo", mass=hip.a["mass"], note=dims["kind"]["hip_pitch"])
    add("knee servo", "thigh", down(knee.servo()), "supplier", "servo", mass=knee.a["mass"], note=dims["kind"]["knee"])
    add("thigh tab screws", "thigh", cq.Compound.makeCompound([hip.tab_screws(), down(knee.tab_screws())]), "supplier", "metal", density=STEEL, note="Two M1.6 x 6")
    add("thigh idler pins", "thigh", cq.Compound.makeCompound([hip.pin(), down(knee.pin())]), "supplier", "metal", density=STEEL, note="Two 3 mm pins, pushed in from outside after the fork is on")
    yb = -hip.half-g-w-1.1
    leads(add, "thigh", "thigh leads", [(a0+2.5, yb, 2), (a0+2.5, yb, -half+3)], 2*lead)
    # --- shin: fork over the knee servo, ankle servo pointing up. The outer cheek comes off so the servo can go in.
    ankle = P["ankle_pitch"]
    up = lambda s: shift(turn(s, "x", 180), 0, 0, -half)
    t0, t1 = -half+9.2, -half+ankle.far+g+w
    hub, idle = knee.plates(t0)
    post, yb1 = 3.2, ankle.half+g+3.2
    e = ankle.x("face")+.4
    shoulder = box((knee.x("idler_out"), -ankle.half-g-w, t0), (ankle.x("cradle")+.5, ankle.half+g+w, t1))
    posts = [box((-3., a, t0+1), (e, b, t1-.3)) for a, b in ((-yb1, -yb1+post), (yb1-post, yb1))]
    shin = join(up(ankle.pocket_walls("none", bare_front=-12.0)), shoulder, *posts, idle)
    shin = shin.cut(up(shift(box((-g, -ankle.half-g, -ankle.far-g), (99, ankle.half+g, ankle.near+g)), -ankle.mid)))
    zs = (t0+t1)/2+.3
    holes = [cyl("x", .8, e-6, 99, (sy*(yb1-post/2), zs)) for sy in (-1, 1)]
    shin = shin.cut(*holes, box((-99, ankle.half+g-.01, -99), (99, 99, t0+1)))
    outer = join(hub, box((e, -yb1, t0+1), (knee.x("hub_out"), yb1, t1-.3)))
    outer = knee.hub(outer, both=False).cut(*holes)
    add("shin", "shin", shin, note="Ankle pocket and inner cheek in one print")
    add("shin plate", "shin", outer, colour="printed2", note="Outer cheek. Holds the ankle servo in its pocket.")
    add("shin plate screws", "shin", cq.Compound.makeCompound([cyl("x", .8, e-5.5, knee.x("hub_out"), (sy*(yb1-post/2), zs)) for sy in (-1, 1)]), "supplier", "metal", density=STEEL, note="Two M1.6 x 10")
    add("knee horn", "shin", knee.horn(False), "supplier", "ink", mass=.5, note="Supplied arm horn, trimmed")
    add("knee horn screws", "shin", knee.screws(False), "supplier", "metal", density=STEEL, note="Two self-tapping screws and the centre screw, all from outside")
    add("ankle pitch servo", "shin", up(ankle.servo("none")), "supplier", "servo", mass=ankle.a["mass"], note=dims["kind"]["ankle_pitch"]+", both tabs trimmed")
    add("shin idler pin", "shin", up(ankle.pin()), "supplier", "metal", density=STEEL, note="3 mm pin")
    leads(add, "shin", "shin leads", [(a0+2.5, yb, -8), (a0+2.5, yb, -half+2)], 2*lead)
    # --- two-axis blocks at hip and ankle: a fork behind, a round boss in front
    fy0, fy1 = d["roll_clear"], d["roll_clear"]+d["roll_plate"]
    for link, dr, roll, dz, flip in (("ankle", ankle, P["ankle_roll"], d["ankle_roll_z"]-d["ankle_pitch_z"], 1), ("hip", hip, P["hip_roll"], d["hip_pitch_z"]-d["hip_roll_z"], -1)):
        # Both are drawn around the pitch axis. dz is where the roll axis lies from it.
        s = dr.s
        rz = dz if link == "ankle" else -dz
        lo, hi = (rz-4.6, .5) if link == "ankle" else (-.5, rz+4.6)
        web = box((dr.x("idler_out"), fy0, lo), (dr.x("hub_out"), fy1, hi))
        edge, e = (lo, -1) if link == "ankle" else (hi, 1)
        for sx in (-1, 1):                                      # corners cut so the block can roll without touching sole or torso
            web = web.cut(sd.extrude([(sx*5, edge), (sx*30, edge), (sx*30, rz+e*1.1), (sx*18, rz+e*2.2), (sx*12, rz+e*3.2)], "y", fy0-1, fy1+1))
        fr = 5.
        arm = lambda a, b, r: join(cyl("x", r, a, b), box((a, 0, max(lo, -r)), (b, fy1, min(hi, r))))
        body = join(arm(dr.x("hub_in"), dr.x("hub_out"), fr), arm(dr.x("idler_out"), dr.x("idler_in"), 4.4), web, cyl("y", 5.2, fy1-.5, fy1+d["ring"], (0, rz)))
        body = body.cut(shift(cyl("x", design["stack"]["pin_radius"], -99, 0), -dr.mid))
        if link == "hip":                                       # the resting hand hangs beside the outer front corner
            out, c = dr.x("hub_out"), 1.6
            body = body.cut(sd.extrude([(out-c, fy1+.01), (out+.01, fy1+.01), (out+.01, fy1-c)], "z", -20, 20))
        forward = lambda q: turn(q, "x", 90)                    # horn arm forward, seat open to the rear
        body = forward(dr.hub(turn(body, "x", -90), both=False))
        # Horn of the roll servo, let into the front of the web.
        h = design["stack"]["horn"]
        face = dims["roll_face"]-d["pitch_y"]
        tip = face-roll.a["boss"]-.1-h["hub_height"]
        rh = join(cyl("y", h["hub_radius"], tip, tip+h["hub_height"], (0, rz)), box((-12, tip, rz-h["arm_width"]/2), (12, tip+h["arm_thick"], rz+h["arm_width"]/2)))
        rh = rh.cut(cyl("y", roll.a["spline_radius"], tip+h["hub_height"]-roll.a["spline"], 99, (0, rz)))
        body = body.cut(join(cyl("y", h["hub_radius"]+.12, tip-.05, 99, (0, rz)), box((-12.15, tip-.05, rz-h["arm_width"]/2-.12), (12.15, 99, rz+h["arm_width"]/2+.12)).cut(cyl("y", 5.2, fy1, 99, (0, rz)).cut(box((-12.15, 0, rz-h["arm_width"]/2-.12), (12.15, 99, rz+h["arm_width"]/2+.12))))))
        rs = cq.Compound.makeCompound([cyl("y", .6, fy0, tip+h["arm_thick"], (sx*q, rz)) for sx in (-1, 1) for q in (6.5, 10)])
        body = body.cut(*[cyl("y", .6, 0, 99, (sx*q, rz)) for sx in (-1, 1) for q in (6.5, 10)])
        name = f"{link} block"
        # The ankle block's frame is the pitch axis, the hip block's frame is the roll axis.
        move = (lambda q: q) if link == "ankle" else (lambda q: shift(q, 0, 0, dz))
        add(name, link, move(body), colour="printed2", note="One print. Its round boss turns in the split ring of the foot or pelvis.")
        add(f"{link} pitch horn", link, move(forward(dr.horn(False))), "supplier", "ink", mass=.5, note="Supplied arm horn, trimmed")
        add(f"{link} pitch horn screws", link, move(forward(dr.screws(False))), "supplier", "metal", density=STEEL)
        add(f"{link} roll horn", link, move(rh), "supplier", "ink", mass=.5, note="Supplied arm horn, trimmed. Fitted before the fork goes on.")
        add(f"{link} roll horn screws", link, move(rs), "supplier", "metal", density=STEEL, note="Four, driven from the fork side before the leg is attached")
    # --- foot and pelvis: roll servos lying flat with the output to the rear
    def lay(dr, out, keep="near"):
        """Roll servo with its output toward -Y and its long side toward out (+1 or -1) along X."""
        s = shift(sd.servo(dr.a, dr.s["face"]), 0, -dr.s["face"], 0)
        z0, z1 = (-dr.far, 99) if keep == "near" else (-99, dr.near)
        s = s.intersect(box((-50, -90, z0), (50, 90, z1)))
        s = turn(s, "x", 180)                                   # output -Y, long side +Z
        return turn(s, "y", 90*out)
    roll = P["ankle_roll"]
    face = dims["roll_face"]-d["pitch_y"]
    sole = -d["ankle_roll_z"]
    fy = dims["foot"]["y"]
    fx = (d["foot_inner"], d["foot_outer"])
    c = roll.a["case"]
    r0, r1 = fy1+.3, fy1+.3+d["ring"]
    add("ankle roll servo", "foot", shift(lay(roll, 1), 0, face), "supplier", "servo", mass=roll.a["mass"], note=dims["kind"]["ankle_roll"])
    plate = cq.Workplane(obj=box((fx[0], fy[0], sole), (fx[1], fy[1], sole+d["sole"]))).edges("|Z").fillet(6).val()
    hz = c[0]/2+g
    ty0, ty1 = face+c[2]-roll.a["tab_z"][1], face+c[2]-roll.a["tab_z"][0]          # tab plane from the output side
    inner = (-roll.near-g, roll.far+g)
    walls = box((fx[0], r0, sole), (fx[1], fy[1], .0)).cut(box((inner[0], face-.02, -hz), (inner[1], fy[1]-w, 9)))
    walls = walls.cut(box((-roll.a["tab_axis_near"]-.3, ty0-.2, -hz), (inner[0]+.1, ty1+.05, 9)))
    walls = walls.intersect(cq.Workplane(obj=box((fx[0], fy[0], sole-1), (fx[1], fy[1], 9))).edges("|Z").fillet(6).val())
    bore = join(cyl("y", 5.4, r0-1, face+.1), )
    relief = box((-99, -8.5, sole+1.4), (99, 8.5, 9))
    foot = join(plate, walls).cut(bore, relief)
    foot = foot.cut(box((inner[0], face-.02, -hz), (inner[1], fy[1]-w, 9)))
    add("foot", "foot", foot, colour="shoe", note="Sole, lower half of the bearing ring and servo tray")
    roof = c[0]/2+g+d["roof"]
    cap = box((fx[0], r0, .1), (fx[1], fy[1], roof)).cut(box((inner[0], face-.02, -9), (inner[1], fy[1]-w, hz)))
    cap = cap.cut(box((-roll.a["tab_axis_near"]-.3, ty0-.2, -9), (inner[0]+.1, ty1+.05, hz)), box((-99, -99, 6.6), (99, face-.2, 99)), box((-99, -99, hz-.02), (99, face+8, 99)))
    cap = cap.intersect(cq.Workplane(obj=box((fx[0], r0, -9), (fx[1], fy[1], roof))).edges("|Z and >Y").fillet(6).edges(">Z and >Y").chamfer(3).val()).cut(bore)
    add("toe cap", "foot", cap, colour="shoe", note="Upper half of the bearing ring. Clamps the servo.")
    sx = [(fx[0]+2.2, r0+4), (fx[0]+2.2, fy[1]-7.)]
    add("toe cap screws", "foot", cq.Compound.makeCompound([cyl("z", .8, -4.5, 5, p) for p in sx]), "supplier", "metal", density=STEEL, note="Two M1.6 x 10 beside the servo")
    leads(add, "foot", "foot lead", [(-9.6, face+c[2]-9.8, 7.), (-9.6, r0+1, 7.)], lead)
    # --- pelvis, fixed to the torso, holding both hip roll servos
    hr = P["hip_roll"]
    zc = -145.+d["hip_roll_z"]
    cr = hr.a["case"]
    top = dims["bottom"]
    f2 = dims["roll_face"]
    y0, y1 = d["pitch_y"]+r0, f2+cr[2]+g+w
    wide = x+hr.near+g+w
    hz = cr[0]/2+g
    ty0, ty1 = f2+cr[2]-hr.a["tab_z"][1], f2+cr[2]-hr.a["tab_z"][0]
    def hollow(sg):
        a, b = sorted((sg*(x-hr.far-g), sg*(x+hr.near+g)))
        ta, tb = sorted((sg*(x+hr.near), sg*(x+hr.a["tab_axis_near"]+.3)))
        return join(box((a, f2-.02, zc-hz), (b, f2+cr[2]+g, zc+hz)), box((ta, ty0-.2, zc-hz), (tb, ty1+.05, zc+hz)))
    block = join(box((-wide, y0, zc-hz-w), (wide, y1, top)), *[box((min(sg*wide, sg*(wide+3.6)), ty1, zc-hz-w), (max(sg*wide, sg*(wide+3.6)), ty1+5, top)) for sg in (-1, 1)])
    cut = [hollow(1), hollow(-1)]+[cyl("y", 5.4, y0-1, f2+.1, (sg*x, zc)) for sg in (-1, 1)]
    keep_top = box((-99, -99, zc+.05), (99, 99, 99))
    base = block.intersect(keep_top).cut(*cut)
    screws = [(sx_*12, sy) for sx_ in (-1, 1) for sy in (3., 15.5)]
    base = base.cut(*[cyl("z", 1.1, zc, top+1, p) for p in screws])
    tor("pelvis", "torso", base, colour="printed2", note="Bolted under the torso shell with four M2. Upper halves of both bearing rings.")
    lower = block.intersect(box((-99, -99, -999), (99, 99, zc-.05))).cut(*cut)
    # Room for the thighs: a ring half, one strip under the servos and the side walls are all that is left below.
    ringed = join(*[cyl("y", 6.7, y0, f2, (sg*x, zc)) for sg in (-1, 1)], box((-99, y0, zc-3.4), (99, f2, zc)))
    lower = lower.cut(box((-99, -99, -999), (99, f2-.02, 999)).cut(ringed), box((-99, f2-.02, -999), (99, 5., zc-hz+.02)), box((-99, 13., -999), (99, 99, zc-hz+1.2)))
    tor("pelvis cap", "torso", lower, colour="printed2", note="Clamps both hip roll servos from below")
    for sg in (1, -1):
        s = shift(lay(hr, -1), x, f2, zc)
        tor(f"{'right' if sg > 0 else 'left'} hip roll servo", "torso", s if sg > 0 else s.mirror("YZ"), "supplier", "servo", mass=hr.a["mass"], note=dims["kind"]["hip_roll"])
    tor("pelvis cap screws", "torso", cq.Compound.makeCompound([cyl("z", .8, zc-6, zc+6, (sg*(x+hr.near+g+w+1.8), ty1+2.4)) for sg in (-1, 1)]), "supplier", "metal", density=STEEL, note="Two M1.6 x 12 in the ears")
    tor("pelvis bolts", "torso", cq.Compound.makeCompound([join(cyl("z", 1., top-1.9, top+4, p), cyl("z", 2.2, top+1.5, top+3.1, p)) for p in screws]), "supplier", "metal", density=STEEL, note="Four M2 x 6 with nuts inside the torso shell")
    leads(tor, "torso", "hip leads", [(0, -19.4, -64.), (0, -19.4, -63)], 2*lead)
    return rows+mirrored(local)


def mirrored(local):
    out = []
    for side, _ in rb.SIDES:
        for r in local:
            out.append(Solid(f"{side} {r.name}", f"{side}_{r.link}", r.shape if side == "right" else r.shape.mirror("YZ"), r.kind, r.colour, r.mass, r.note))
    return out


def toothed(m, n, a, b, at, tooth, tip=.8, root=1.1, slack=.12):
    """A 20 deg involute spur gear along x. With tooth a tooth points down, otherwise a gap points up, so a pair meshes when both links hang straight.

    slack thins every tooth at the pitch circle, so a pair has that much play in mm.
    """
    r, press = m*n/2, math.radians(20)
    base = r*math.cos(press)
    inv = lambda p: math.tan(p)-p
    half = lambda q: (math.pi*m/2-slack/2)/2/r+inv(press)-inv(math.acos(min(1., base/q)))
    flank = [(r-root, half(max(base, r-root)))]+[(q, half(q)) for q in np.linspace(max(base, r-root), r+tip, 7)]
    first = -math.pi/2 if tooth else math.pi/2+math.pi/n
    points = []
    for k in range(n):
        c = first+2*math.pi*k/n
        points += [(q*math.cos(c-h), q*math.sin(c-h)) for q, h in flank]+[(q*math.cos(c+h), q*math.sin(c+h)) for q, h in reversed(flank)]
    return sd.extrude([(at[0]+y, at[1]+z) for y, z in points], "x", a, b)


def two(robot):
    """Waist servo, one squat servo and two double-parallelogram legs."""
    dims, d, design, spec = robot.dims, robot.dims["d"], robot.design, robot.upper_spec
    W, S = (Drive(design, rb.actuator(spec, dims["kind"][k])) for k in ("waist", "squat"))
    rows, local = [], []
    add, leg = adder(rows), adder(local)
    lead = design["servo_lead_g"]
    half, lx, gear, rx = dims["half"], dims["leg_x"], dims["gear"], dims["rod_x"]
    zw = -145.+d["waist_z"]                             # waist axis in the torso frame
    drop = dims["hip_z"]-d["waist_z"]                   # hip axis in the pelvis frame
    front = lambda q: turn(turn(q, "z", 90), "y", -90)  # output +Y, long side +X
    back = lambda q: shift(turn(q, "x", -90), 0, 0, drop)       # output +X, long side to the rear
    # --- yoke under the torso
    r = design["stack"]["disc_radius"]
    top = dims["bottom"]-zw
    y0, y1 = W.x("idler_out"), W.x("hub_out")
    yw = d["yoke_half_width"]
    yoke = join(box((-yw, y0, top-d["yoke_top"]), (yw, y1, top)), cyl("y", r, W.x("hub_in"), y1), box((-r, W.x("hub_in"), 0), (r, y1, top)),
                cyl("y", 4.5, y0, W.x("idler_in")), box((-4.5, y0, 0), (4.5, W.x("idler_in"), top)))
    up = lambda q: turn(turn(q, "z", 90), "y", 180)              # output +Y, long side +Z
    yoke = yoke.cut(cyl("y", design["stack"]["pin_radius"], y0-1, 0))
    yoke = up(W.hub(turn(turn(yoke, "y", -180), "z", -90), both=False))
    bolts = [(sx*9, sy*5.5) for sx in (-1, 1) for sy in (-1, 1)]
    yoke = yoke.cut(*[cyl("z", 1.1, 0, 99, p) for p in bolts])
    low = lambda q: shift(q, 0, d["hip_y"], zw)
    add("waist yoke", "torso", low(yoke), colour="printed2", note="Bolted under the torso shell before the pelvis goes on")
    add("waist horn", "torso", low(up(W.horn(False))), "supplier", "ink", mass=.5, note="Supplied arm horn, trimmed")
    add("waist horn screws", "torso", low(up(W.screws(False))), "supplier", "metal", density=STEEL, note="From the front")
    add("yoke bolts", "torso", cq.Compound.makeCompound([join(cyl("z", 1., dims["bottom"]-2.6, dims["bottom"]+4, p), cyl("z", 2.2, dims["bottom"]+1.5, dims["bottom"]+3.1, p)) for p in bolts]), "supplier", "metal", density=STEEL, note="Four countersunk M2 x 8 with nuts inside the shell")
    # --- pelvis
    g, w = design["fit"]["pocket"], design["L10"]["wall"]
    a0, a1 = S.x("cradle"), S.a["tab_z"][0]-S.mid
    oy = -d["arm_offset"]
    waist, squat = front(W.pocket_walls("both")), back(S.pocket_walls("far"))
    deck = box((a0, W.x("cradle"), -W.half-g-d["deck"]+.1), (a1, W.a["tab_z"][0]-W.mid, -W.half-g+.05))
    rod_in = rx-d["rod"]/2-d["gap"]
    left_boss = cyl("x", d["rod_radius"]+.4, -rod_in, a0+.5, (oy, drop))
    waist = waist.cut(box((-99, -99, W.half+g-.01), (99, 99, 99)))
    kx = S.x("face")+S.a["boss"]                        # the keeper starts where the servo ends
    zl = drop-S.half-g
    post = box((a1-4, -17.2, zl-3.4), (kx, -11., zl))
    pelvis = join(waist, squat, deck, left_boss, post)
    cavities = [front(shift(box((-g, -W.half-g, -W.far-g), (99, W.half+g, W.near+g)), -W.mid)), back(shift(box((-g, -S.half-g, -S.far-g), (99, S.half+g, S.near+g)), -S.mid))]
    pelvis = pelvis.cut(*cavities, cyl("x", d["pin"], -30, -rx+9, (oy, drop)), cyl("x", .8, kx-7, 99, (-14.1, zl-1.7)))
    # Keeper on the right: clamps the squat servo's tab, closes its pocket and carries the right rod pin.
    tab = S.a["tab_z"][1]-S.mid
    keeper = join(box((tab, -S.tab_far, drop-5.5), (kx, -S.far-g, drop+5.5)), box((kx, -S.tab_far, zl-3.4), (kx+1.8, -7., drop+4.6)), cyl("x", d["rod_radius"]+.4, kx, rod_in, (oy, drop)))
    far_hole = (-S.tab_far+2, drop)
    keeper = keeper.cut(cyl("x", d["pin"], 0, 99, (oy, drop)), cyl("x", .8, 0, 99, far_hole), cyl("x", .8, 0, 99, (-14.1, zl-1.7)))
    add("squat servo keeper", "pelvis", keeper, colour="printed2", note="Goes on after the squat servo. Carries the right rod pin.")
    add("keeper screws", "pelvis", cq.Compound.makeCompound([cyl("x", .8, S.a["tab_z"][0]-S.mid-5, kx+1.8, far_hole), cyl("x", .8, kx-6.5, kx+1.8, (-14.1, zl-1.7))]), "supplier", "metal", density=STEEL, note="M1.6 x 16 through the servo tab and M1.6 x 8")
    add("pelvis", "pelvis", pelvis, note="Two crossed servo pockets in one print")
    add("waist servo", "pelvis", front(W.servo("both")), "supplier", "servo", mass=W.a["mass"], note=dims["kind"]["waist"])
    add("squat servo", "pelvis", back(S.servo("far")), "supplier", "servo", mass=S.a["mass"], note=dims["kind"]["squat"])
    add("pelvis tab screws", "pelvis", front(W.tab_screws("both")), "supplier", "metal", density=STEEL, note="Two M1.6 x 6")
    add("waist idler pin", "pelvis", front(W.pin()), "supplier", "metal", density=STEEL, note="3 mm pin, from the rear")
    add("hip idler pin", "pelvis", back(S.pin()), "supplier", "metal", density=STEEL, note="3 mm pin, from the left")
    pin = lambda a, b, at: cyl("x", d["pin"], a, b, at)
    add("pelvis rod pins", "pelvis", cq.Compound.makeCompound([pin(*sorted((sg*(rx-6), sg*(rx+d["rod"]/2+.8))), (oy, drop)) for sg in (-1, 1)]), "supplier", "metal", density=STEEL, note="Two 2 mm pins")
    leads(add, "pelvis", "pelvis leads", [(6, W.x("cradle")-1.4, 2), (6, W.x("cradle")-1.4, -5.6)], 2*lead)
    # --- both thighs in one part
    t0, t1 = lx-d["thigh"]/2, lx+d["thigh"]/2
    p0, p1 = lx-d["thigh"]/2-d["gap"]-d["plate"], lx-d["thigh"]/2-d["gap"]
    m, n = d["gear_module"], d["gear_teeth"]
    s = S.s
    right = join(cyl("x", 5.4, S.x("hub_in"), S.x("hub_out")), slab((0, 0), (0, -half), 3.6, "x", t0, t1), toothed(m, n, t0, t1, (0, -half), True))
    left = join(cyl("x", 4.6, S.x("idler_out"), S.x("idler_in")), slab((0, 0), (0, -half), 3.6, "x", S.x("idler_out"), S.x("idler_in")),
                slab((0, -13.), (0, -half), 3.6, "x", -t1, -t0), toothed(m, n, -t1, -t0, (0, -half), True))
    # The left thigh is driven only through this bar, so it has to be stiff in twist. It is deepest between the knee plates.
    bar = join(box((-t1, -4.5, -15.4), (t1, 4.5, -10.4)), box((-p0+.6, -4.5, -18.), (p0-.6, 4.5, -10.4)))
    thighs = S.hub(turn(join(right, left, bar), "x", 0), both=False)
    thighs = thighs.cut(shift(cyl("x", design["stack"]["pin_radius"], -99, 0), -S.mid), cyl("x", d["pin"], -99, 99, (0, -half)))
    add("thighs", "thighs", thighs, colour="printed2", note="Both thighs, the cross bar and two nine-tooth gear ends in one print")
    add("squat horn", "thighs", S.horn(False), "supplier", "ink", mass=.5, note="Supplied arm horn, trimmed")
    add("squat horn screws", "thighs", S.screws(False), "supplier", "metal", density=STEEL, note="From the right")
    # --- right leg linkage, mirrored
    q0, q1 = lx+d["thigh"]/2+d["gap"], lx+d["thigh"]/2+d["gap"]+d["plate"]
    r0, r1 = q1+d["gap"], q1+d["gap"]+d["rod"]
    loc = lambda q, x=lx: shift(q, -x)
    bore = lambda *at: [cyl("x", d["pin"], -99, 99, p) for p in at]
    inner = slab((0, 0), (0, -gear), 3.4, "x", p0, p1).cut(*bore((0, 0), (0, -gear)))
    # A flat triangular plate that stays level. It carries both knee pins and the ends of both rods.
    outer = join(slab((0, 0), (0, -gear), 3.4, "x", q0, q1), slab((0, 0), (oy, 0), 2.6, "x", q0, q1), slab((0, -gear), (oy, -gear), 2.6, "x", q0, q1), slab((oy, 0), (oy, -gear), 2.2, "x", q0, q1))
    outer = outer.cut(*bore((0, 0), (0, -gear), (oy, 0), (oy, -gear)))
    leg("inner knee plate", "plate", loc(inner))
    leg("outer knee plate", "plate", loc(outer), note="Stays level. Carries both knee pins and both rods.")
    leg("knee pins", "plate", loc(cq.Compound.makeCompound([pin(p0-.6, q1+.2, (0, 0)), pin(p0-.6, q1+.2, (0, -gear)), pin(q0, r1+.8, (oy, 0)), pin(q0, r1+.8, (oy, -gear))])), "supplier", "metal", density=STEEL, note="Four 2 mm pins, pressed into the plates")
    shin = join(slab((0, 0), (0, -half), 3.6, "x", t0, t1), toothed(m, n, t0, t1, (0, 0), False)).cut(*bore((0, 0), (0, -half)))
    leg("shin", "shin", loc(shin), colour="printed2", note="Nine-tooth gear end, a gap at the top mark")
    rod = slab((0, 0), (0, -half), d["rod_radius"], "x", r0, r1).cut(*bore((0, 0), (0, -half)))
    leg("upper rod", "upper_rod", loc(rod, rx))
    leg("lower rod", "lower_rod", loc(rod, rx))
    f, sole = d["foot"], dims["sole_z"]
    fx, fy = dims["foot"]["x"], dims["foot"]["y"]
    outline = lambda a, b, k: cq.Workplane(obj=box((fx[0]+k, fy[0]+k, a), (fx[1]-k, fy[1]-k, b))).edges("|Z").fillet(7-k).val()
    shoe = outline(sole, sole+f["rim"], 0).cut(outline(sole+d["sole"], sole+9, d["wall"]))
    lugs = [slab((0, 0), (0, sole+1), 3.4, "x", a-lx, b-lx) for a, b in ((p0, p1), (q0, q1))]+[slab((oy, 0), (oy, sole+1), 2.6, "x", q0-lx, q1-lx)]
    shoe = join(shoe, *[q.intersect(box((-99, -99, sole+.5), (99, 99, 99))) for q in lugs]).cut(*bore((0, 0), (oy, 0)))
    leg("foot", "foot", shoe, colour="shoe", note="Sole, rim and three pin lugs in one print")
    leg("foot pins", "foot", loc(cq.Compound.makeCompound([pin(p0-.3, q1+.2, (0, 0)), pin(q0, r1+.8, (oy, 0))])), "supplier", "metal", density=STEEL, note="Two 2 mm pins")
    return rows+mirrored(local)


def contents(robot):
    """Electronics in the torso. PR 2 already counts 12 g of controller and 3 g of power connector there."""
    rows = []
    add = adder(rows)
    for name, c in robot.design["torso_contents"].items():
        size, at = np.array(c["size"], float), np.array(c["at"], float)
        colour = "battery" if name == "battery" else "cable" if "wiring" in name or "plug" in name else "board"
        add(name, "torso", box(at-size/2, at+size/2), "provisional", colour, mass=c["mass_g"], note="Reserved volume")
    return rows


def upper_body(robot):
    return sd.assembly("B", robot.upper_spec)


def lower_body(robot):
    return (ten if robot.lower == "L10" else two)(robot)


def drilled(rows):
    """Every screw, bolt and lead gets its hole or channel in the printed parts and horns of its own link."""
    tools = [r for r in rows if any(k in r.name for k in ("screw", "bolts", "foot lead", "hip leads"))]
    for r in rows:
        if r in tools or not (r.kind in ("designed", "cosmetic") or "horn" in r.name):
            continue
        a = r.shape.BoundingBox()
        volume = r.shape.Volume()
        for q in tools:
            b = q.shape.BoundingBox()
            if q.link != r.link or min(a.xmax-b.xmin, b.xmax-a.xmin, a.ymax-b.ymin, b.ymax-a.ymin, a.zmax-b.zmin, b.zmax-a.zmin) <= 0:
                continue
            cut = r.shape.cut(q.shape)
            if cut.Volume() < r.shape.Volume()-1e-3:
                solids = sorted(cut.Solids(), key=lambda s: -s.Volume())
                if len(solids) > 1 and solids[1].Volume() > 2:
                    raise ValueError(f"{q.name} cuts {r.name} in two")
                r.shape = solids[0]
        if r.kind != "supplier":
            r.mass *= r.shape.Volume()/volume
    return rows


def everything(robot):
    if robot.shapes is not None:
        import blocks
        return blocks.solids(robot)
    groups = dict(upper=upper_body(robot), electronics=contents(robot), lower=lower_body(robot))
    for name, rows in groups.items():
        for r in rows:
            r.group = name
    return drilled(sum(groups.values(), []))
