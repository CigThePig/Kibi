"""Hips, legs, ankles and feet that are moved by cranks and rods, drawn for the right side in the frame of the link that carries each part.

Every joint of the leg is an M3 screw in two ball bearings. The servos stand beside it, where there is room: one for the hip roll in the pelvis, one for
the hip pitch in the thigh, two back to back across the shin for knee and ankle pitch. Each turns a crank, and a rod pulls on a lever of the next part.
The knee has its rod in front, like a kneecap, and the ankle has it behind, like a heel tendon, so a standing Kibi pulls on both. These two rods move in
one plane and run on small ball bearings. Those of the hip also tilt sideways, so they end in balls.
Only the ankle roll servo, inside the shoe, sits on its joint as before.

All lengths are in design/legs/legs.json. legplan.py gives the same ones to the simulator and to the controller. x is outward, y forward and z up.
A crank and a rod have frames of their own (see hung() in rods.py), because neither turns with one joint alone.
"""
import copy
import math

import cadquery as cq
import numpy as np

import kit
from kit import at, box, cyl, extrude, join, largest, loft, placed
from legplan import D, JOINTS, Plan, c, s                       # puts engine/whole-body on the path
from limbs import UP, forward, idle, shell_screw
from rods import Rod, hung

STEEL = 7.85
WALL = 1.2


class Leg(Plan):
    """The same with what the pelvis needs, for trunk.py. All of it is seen from the middle of the right hip roll joint."""

    def stand(self, R):
        """How the roll servo stands: output backward, long side up."""
        dx, dz = self.servo_roll
        return lambda v: placed(v, (dx, roll_places(R)[0]+R.face-R.mid, dz), x=(0, -1, 0), **UP)

    def beside(self, R):
        """How far outside the joint that servo stands, and the back and front of the walls around it."""
        _, rim, end = roll_places(R)
        return self.servo_roll[0], rim, end

    def mount(self, R):
        return mount(self, R)

    def mount_cuts(self, R):
        tab = R.s["tab_z"][1]
        ways = [cyl("x", 1.8, tab, tab+14, (y, z)) for z, y in R.s["holes"]]                  # for the screwdriver, past the blocks that the back is screwed to
        ways = [at(v, -R.mid) for v in (*ways, box((R.rim, -R.half-.15, -R.s["tab_far"]-.2), (tab+14, R.half+.15, -R.far)))]              # and for the tabs of the servo itself
        return [self.stand(R)(v) for v in [*R.pocket(nut=False), *ways]]+[cyl("y", 1.6, -99, 99)]

    def hang(self, add, link, put):
        """The screw that the leg turns on."""
        pin(add, "hip roll", link, lambda v: put(forward(v)), D["screw"]["roll_long"], (EARS[1]+.3, EARS[0]-.3))


# --- pieces that come back everywhere ----------------------------------------

def bar(axis, p, r, q, t, a, b):
    """Two discs with the plate that wraps both, pulled along an axis from a to b. Points are in the order of the other two axes."""
    p, q = np.array(p, float), np.array(q, float)
    far = np.linalg.norm(q-p)
    if far <= abs(r-t):
        return cyl(axis, max(r, t), a, b, tuple(p if r > t else q))
    u = (q-p)/far
    n = np.array([-u[1], u[0]])
    k = (r-t)/far
    e, f = n*math.sqrt(1-k*k)+u*k, -n*math.sqrt(1-k*k)+u*k
    pts = [p+r*f, q+t*f, q+t*e, p+r*e]
    return join(cyl(axis, r, a, b, tuple(p)), cyl(axis, t, a, b, tuple(q)), extrude([tuple(v) for v in pts], axis, a, b))


def swung(points, deg, at_=(0., 0.)):
    """Points (y, z) of the part on one side of a joint along x, as the part on the other side sees them when the joint has turned by deg."""
    return [(at_[0]+y*c(deg)-z*s(deg), at_[1]+y*s(deg)+z*c(deg)) for y, z in points]


def ends(joint):
    """The angles at which the frame parts of a joint meet, a little beyond what it may be asked for. Servos keep their joints within the limits. This is for the day one does not."""
    low, high = D["limits"][joint]
    return low-D["stops"]["beyond_deg"], high+D["stops"]["beyond_deg"]


def hexagon(across, axis, a, b, spot=(0, 0), turn=0.):
    r = across/math.sqrt(3)
    return extrude([(spot[0]+r*c(60*k+turn), spot[1]+r*s(60*k+turn)) for k in range(6)], axis, a, b)


def ball_at(r, place):
    return cq.Solid.makeSphere(r, kit.V(0, 0, 0), angleDegrees1=-90).moved(cq.Location(kit.V(*map(float, place))))


def span(sign, a, b):
    return tuple(sorted((sign*a, sign*b)))


def stud(axis, sign, ball, spot, depth, stand=None):
    """A ball on its M2 thread, with the nut: the ball is at ball along the axis and its base stands stand below. depth is how much plate the thread goes through."""
    b = D["ball"]
    face = ball-sign*(stand or b["stand"])
    screw = join(cyl(axis, b["base"], *sorted((face, face+sign*.3)), spot), cyl(axis, 1., *sorted((face, ball)), spot), ball_at(b["radius"], where(axis, ball, spot)),
                 cyl(axis, b["stud"], *sorted((face, face-sign*depth)), spot))
    nut = hexagon(b["nut"][0], axis, *sorted((face-sign*depth, face-sign*(depth-b["nut"][1]))), spot).cut(cyl(axis, b["stud"], *sorted((face+1, face-sign*(depth+1))), spot))
    return join(screw, nut)


def stud_cuts(axis, sign, ball, spot, depth, deep=20., stand=None):
    """The hole for that thread, and a pocket for the nut that is open on the far side of the plate."""
    b = D["ball"]
    face = ball-sign*(stand or b["stand"])
    return [cyl(axis, b["stud"]+.1, *sorted((face+sign, face-sign*(depth+deep))), spot), hexagon(b["nut"][0]+.2, axis, *sorted((face-sign*(depth-b["nut"][1]-.05), face-sign*(depth+deep))), spot)]


def pivot(axis, sign, ball, spot, depth):
    """The same for a rod that runs on ball bearings: an M2 screw with a thin head, the spacer and the washer that it clamps, and the nut. ball is the middle of the bearing."""
    p, b = D["pivot"], D["ball"]
    a, face = ball+sign*p["wide"]/2, ball-sign*p["wide"]/2
    screw = join(cyl(axis, p["head"][0], *sorted((a, a+sign*p["head"][1])), spot), cyl(axis, p["inner"], *sorted((face, a)), spot), cyl(axis, p["washer"][0], *sorted((face, face-sign*p["washer"][1])), spot), cyl(axis, b["stud"], *sorted((face+sign*.1, face-sign*depth)), spot))
    nut = hexagon(b["nut"][0], axis, *sorted((face-sign*depth, face-sign*(depth-b["nut"][1]))), spot).cut(cyl(axis, b["stud"], *sorted((face+1, face-sign*(depth+1))), spot))
    return join(screw, nut)


def pivot_cuts(axis, sign, ball, spot, depth):
    return stud_cuts(axis, sign, ball, spot, depth, stand=D["pivot"]["wide"]/2)


PLATE = D["pivot"]["wide"]/2+D["pivot"]["washer"][1]            # from the middle of such a bearing to the plate below it
PIN_NOTE = "M2 screw with a thin head, brass spacer 3 mm across and 2.5 mm long, washer 4.5 x 0.3 mm, and a nut"


def where(axis, along, spot):
    return dict(x=(along, *spot), y=(spot[0], along, spot[1]), z=(*spot, along))[axis]


def bearing(axis, a, b, spot=(0, 0)):
    """An MR85ZZ between a and b."""
    g = D["bearing"]
    return cyl(axis, g["outer"], a, b, spot).cut(cyl(axis, g["inner"], a-1, b+1, spot))


def pin(add, name, link, put, long, tongue, module="leg frame", head=1):
    """The screw of a joint along x, with a brass spacer on each side of the tongue that it clamps. tongue gives both faces of the tongue, head the side with the head."""
    j, k = D["joint"], D["screw"]
    r, t = j["spacer"]
    lo, hi = tongue
    a, b = lo-t, hi+t
    base = b if head > 0 else a
    tip = base-head*long
    end = a if head > 0 else b
    screw = join(cyl("x", 1.5, *sorted((base, tip))), cyl("x", k["head"][0], *sorted((base, base+head*k["head"][1]))), hexagon(k["nut"][0], "x", *sorted((end, end-head*k["nut"][1]))))
    add(f"{name} screw", link, put(screw), "supplier", "metal", density=STEEL, module=module, note=f"M3 x {long} button head with a thin lock nut")
    tube = lambda p, q: cyl("x", r, p, q).cut(cyl("x", 1.5, p-1, q+1))
    add(f"{name} spacers", link, put(cq.Compound.makeCompound([tube(a, lo), tube(hi, b)])), "supplier", "gear", density=8.5, module=module, note=f"2 brass spacers, 3 mm bore, {2*r:g} mm across, {t:g} mm long. The bearings run on them")


def cheek_cuts(spot, lip=None):
    """Seats for both bearings of a joint along x, open toward the tongue, and the way through for the screw."""
    g, (a, b) = D["bearing"], Leg().cheek
    out = [cyl("x", g["inner"]+.5, -99, 99, spot)]
    return out+[cyl("x", g["outer"]+g["seat"], *span(m, a-1, a+g["wide"]), spot) for m in (-1, 1)]


def cheek_bearings(add, name, link, z):
    g, (a, _) = D["bearing"], Leg().cheek
    add(f"{name} bearings", link, cq.Compound.makeCompound([bearing("x", *span(m, a, a+g["wide"]), (0, z)) for m in (-1, 1)]), "supplier", "metal", mass=2*g["mass_g"], module="leg frame", note="2 x MR85ZZ, 5 x 8 x 2.5 mm")


def crank(add, name, bay, row, up, stand, end="ball"):
    """Crank plate on the horn of a servo, in the frame of the crank: the horn's face is up below the ball. Everything here turns together."""
    k, b, j = D["crank"], D["ball"], bay.j
    r, face = row["radius"], -up
    link = f"{name}_crank"
    nice = name.replace("_", " ")
    top = -stand if end == "ball" else -D["pivot"]["wide"]/2
    plate = bar("z", (0, 0), k["hub"], (r, 0), k["tip"], face, face+k["plate"])
    if end == "ball" and top > face+k["plate"]+.01:
        plate = join(plate, cyl("z", k["tip"], face, top-1.4, (r, 0)), cyl("z", b["base"], face, top, (r, 0)))
    turn = 45.                                                  # so that the ball stands between two of the horn's screws
    spots = [(bay.s["horn"]["circle"]*c(turn+90*i), bay.s["horn"]["circle"]*s(turn+90*i)) for i in range(4)]
    seat = face+k["plate"]-j["m2_head"][1]
    cuts = [cyl("z", j["centre_hole"] if r > 5.9 else 2.4, face-1, face+9)]+stud_cuts("z", 1, 0, (r, 0), top-face, stand=-top)
    for p in spots:
        cuts += [cyl("z", j["m2_hole"], face-1, face+9, p), cyl("z", j["m2_head"][0]+.15, seat, face+9, p)]
    add(f"{nice} crank", link, kit.solid(plate.cut(*cuts)), module="leg frame", note="Screws onto the horn of its servo. Press the nut in from behind first")
    horn = placed(at(bay.horn(), -(bay.face-bay.mid)), (0, 0, face), x=(0, 0, 1), z=(1, 0, 0))
    add(f"{nice} horn", link, horn, "supplier", "metal", mass=bay.s["horn"]["mass_g"], module="servos", note=bay.s["horn"]["name"])
    rows = [join(cyl("z", .85, seat-j["m2_length"], seat, p), cyl("z", 1.9, seat, seat+j["m2_head"][1], p)) for p in spots]
    root = face-(bay.face-bay.deep-bay.s["boss"][1])
    rows.append(join(cyl("z", 1.1, root, face), cyl("z", 2.2, face, face+1.6)))
    add(f"{nice} horn screws", link, cq.Compound.makeCompound(rows), "supplier", "metal", density=STEEL, module="servos", note=f"4 x M2 x {j['m2_length']} countersunk and the servo's own centre screw")
    if end == "pivot":
        return add(f"{nice} crank pin", link, pivot("z", 1, 0, (r, 0), top-face), "supplier", "metal", density=STEEL, module="leg frame", note=PIN_NOTE)
    add(f"{nice} crank ball", link, stud("z", 1, 0, (r, 0), top-face, stand), "supplier", "metal", density=STEEL, module="leg frame", note="4 mm steel ball on an M2 thread, with a nut")


def flat_rod(add, name, row, solved):
    """A printed rod with a ball bearing in each eye, in the frame of the rod. The bearings go in from the side of the cranks, against a lip."""
    p, link, nice, L = D["pivot"], f"{name}_rod", name.replace("_", " "), solved.length
    _, (R, _) = hung(row, solved, [0.]*len(solved.chain))
    way = float(np.sign((R.T@solved.axis)[0]))                  # both pins lie along x, with their heads on this side
    lo, hi, race = -p["wide"]/2, p["wide"]/2+p["lip"][1], p["wide"]/2
    x = lambda a, b: sorted((way*a, way*b))
    plate = join(*[cyl("x", p["eye"], *x(lo, hi), (0, z)) for z in (0, L)], box((x(lo, hi)[0], -p["waist"]/2, 0), (x(lo, hi)[1], p["waist"]/2, L)))
    cuts = [cyl("x", r, *x(a, b), (0, z)) for z in (0, L) for r, a, b in ((p["outer"]+p["seat"], lo-1, race), (p["lip"][0], lo-1, hi+1))]
    add(f"{nice} rod", link, kit.solid(plate.cut(*cuts)), module="leg frame", note=f"Its bearings are {L:.2f} mm apart. Print it lying flat")
    race_ = lambda z: cyl("x", p["outer"], lo, race, (0, z)).cut(cyl("x", p["inner"], lo-1, race+1, (0, z)))
    add(f"{nice} rod bearings", link, cq.Compound.makeCompound([race_(0), race_(L)]), "supplier", "metal", mass=2*p["mass_g"], module="leg frame", note="2 x MR63ZZ, 3 x 6 x 2.5 mm")


def socket():
    """The room for a ball in its link, wider toward both faces so that the link can tilt. One turned shape, because STEP files lose a face of the same room put together from a ball and cones."""
    r = D["ball"]["radius"]+.05
    h = .59*r                                                   # where the cone meets the ball
    x = math.sqrt(r*r-h*h)
    turn = cq.Workplane("XZ").moveTo(0, -2.2).lineTo(2.15, -2.2).lineTo(x, -h).threePointArc((r, 0), (x, h)).lineTo(2.15, 2.2).lineTo(0, 2.2).close()
    return turn.revolve(360, (0, 0, 0), (0, 1, 0)).val()


def rod(add, name, row, solved):
    """Two ball links on a threaded M2 rod, in the frame of the rod: the ball of the crank at the origin, that of the lever up along z."""
    b, link, nice = D["ball"], f"{name}_rod", name.replace("_", " ")
    L = solved.length
    _, (R, _) = hung(row, solved, [0.]*len(solved.chain))
    ends = []
    for z, way, axis in ((0., 1, R.T@solved.axis), (L, -1, R.T@np.array(row["stud"], float))):
        flat = np.array([axis[0], axis[1], 0.])/np.hypot(axis[0], axis[1])
        eye = placed(cyl("z", b["eye"], -b["eye_half"], b["eye_half"]), (0, 0, z), x=(0, 0, 1), z=tuple(flat))
        shank = cyl("z", b["neck"], *sorted((z, z+way*b["link"])))
        ends.append(join(eye, shank).cut(placed(socket(), (0, 0, z), x=(0, 0, 1), z=tuple(flat)), cyl("z", .95, *sorted((z+way*(b["eye"]+.6), z+way*20)))))
    add(f"{nice} rod ends", link, cq.Compound.makeCompound(ends), "supplier", "metal", density=1.41, module="leg frame", note="2 plastic ball links for a 4 mm ball and an M2 thread")
    a = b["eye"]+.7
    add(f"{nice} rod", link, cyl("z", .95, a, L-a), "supplier", "metal", density=STEEL, module="leg frame", note=f"M2 threaded rod, {L-2*a:.1f} mm. The balls are {L:.2f} mm apart")


def servo_in(add, bay, joint, link, put):
    """A servo hanging on its tabs, with its screws. Its horn is drawn with the crank."""
    nice = joint.replace("_", " ")
    add(f"{nice} servo", link, put(bay.servo()), "supplier", "servo", mass=None, module="servos", note=bay.name, servo=joint)
    add(f"{nice} tab screws", link, put(bay.tab_screws()), "supplier", "metal", density=STEEL, module="servos", note=f"{len(bay.s['holes'])} x M2 x {bay.j['tab_screw']} self-tapping")


def seat_cuts(bay):
    """What a servo takes out of the part that holds it: its case, the holes for its tab screws and everything in front of the tabs."""
    j, g = bay.j, bay.j["pocket"]
    return [at(box((-99, -bay.half-g, -bay.far-g), (bay.rim+.01, bay.half+g, bay.near+g)), -bay.mid), *[at(cyl("x", j["m2_pilot"], bay.rim-7., bay.rim+1, (y, z)), -bay.mid) for z, y in bay.s["holes"]]]


# --- the parts ----------------------------------------------------------------

def leg(add, L):
    """All parts of the right leg. add is told the link of each, L is the layout of the whole body."""
    G = L.legs
    R, H, K, A, F = (L.bay[k] for k in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"))
    rows = G.rods("right")
    solved = {n: Rod(rows[f"right_{n}"]) for n in JOINTS}
    for n, bay in zip(JOINTS, (R, H, K, A)):
        end = D[n].get("end", "ball")
        crank(add, n, bay, rows[f"right_{n}"], D[n]["up"], D[n].get("stand", D["ball"]["stand"]), end)
        (flat_rod if end == "pivot" else rod)(add, n, rows[f"right_{n}"], solved[n])
    yoke(add, G)
    thigh(add, G, H)
    shin(add, G, K, A)
    ankle(add, G, F)
    foot(add, L, G, F)


def yoke(add, G):
    """The cross of the hip. Its two ears turn on the roll axis at the origin, and the tongue below is the pitch axis."""
    r, n, t, z = G.round, G.neck, G.tongue, -G.drop
    (f0, b0), wide = EARS, D["joint"]["cheek"]                  # ears along y
    f1, b1 = f0+wide, b0-wide
    q = D["hip_roll"]
    roll = (-q["lever"]*c(q["lever_deg"]), q["lever"]*s(q["lever_deg"]))
    flat = q["ball_y"]+D["ball"]["stand"]
    p = D["hip_pitch"]
    side = p["ball_x"]-p["stand"]                       # the pitch lever's ball stands on this face
    ball = (-p["lever"]*c(p["lever_deg"]), z-p["lever"]*s(p["lever_deg"]))
    top, low = YOKE_TOP, z-n
    ears = [join(cyl("y", r, a, b), box((-r, a, low), (r, b, 0))) for a, b in ((f0, f1), (b1, b0))]
    base = join(box((-r, b1, low), (r, f1, top)), cyl("x", n, -t, t, (0, z)), box((-t, -n, z), (t, n, top)))
    lever = join(bar("y", (0, 0), r, roll, 3.2, b1, b0), bar("y", (roll[0]*.45, roll[1]*.45), 3.2, roll, 3.2, *sorted((flat, b0))))
    boss = join(cyl("x", 3.2, -r, side-1.4, ball), cyl("x", D["ball"]["base"], 0, side, ball))
    g = D["bearing"]
    cuts = [cyl("y", g["inner"]+.5, -99, 99), cyl("y", g["outer"]+g["seat"], f0-1, f0+g["wide"]), cyl("y", g["outer"]+g["seat"], b0-g["wide"], b0+1), cyl("x", 1.6, -99, 99, (0, z)), box((-r-9, b0, -2.5), (r+9, f0, 99))]
    cuts += stud_cuts("y", -1, q["ball_y"], roll, b0-flat)+stud_cuts("x", 1, p["ball_x"], ball, 4.2, stand=p["stand"])
    notch = box((side-1.4, b1-1, low-1), (99, ball[0]+4., ball[1]+4.4))         # the rod swings past here
    add("hip yoke", "hip", kit.solid(join(join(base, *ears, lever).cut(notch), boss).cut(*cuts)), module="leg frame", note="Turns on the tongue of the pelvis and carries the thigh. The arm to the inside is the roll lever, the ball behind is that of the pitch lever")
    add("hip roll bearings", "hip", cq.Compound.makeCompound([bearing("y", f0, f0+g["wide"]), bearing("y", b0-g["wide"], b0)]), "supplier", "metal", mass=2*g["mass_g"], module="leg frame", note="2 x MR85ZZ, 5 x 8 x 2.5 mm")
    add("hip roll lever ball", "hip", stud("y", -1, q["ball_y"], roll, b0-flat), "supplier", "metal", density=STEEL, module="leg frame", note="4 mm steel ball on an M2 thread, with a nut")
    add("hip pitch lever ball", "hip", stud("x", 1, p["ball_x"], ball, 4.2, p["stand"]), "supplier", "metal", density=STEEL, module="leg frame", note="4 mm steel ball on an M2 thread, with a nut")
    pin(add, "hip pitch", "hip", lambda v: at(v, 0, 0, z), D["screw"]["long"], (-t, t))


def thigh(add, G, H):
    """A flat ring around the hip pitch servo, with a pair of cheeks at each end. The outer plate runs from joint to joint and carries the load."""
    p, r, z = D["hip_pitch"], G.round, -G.half
    a, b = G.cheek
    put = lambda v: placed(v, (p["lane"], -(p["face"]-H.face+H.mid), p["height"]), x=(0, -1, 0))
    rim = H.face-p["face"]-H.rim                                # y of the back of the tabs
    front = rim+8.
    inner = p["lane"]-H.half-H.j["pocket"]-1.5
    up, down = p["height"]+H.near+H.j["pocket"], p["height"]-H.far-H.j["pocket"]
    top, low = up+5.4, down-4.6
    outer = join(cyl("x", r, a, b), cyl("x", r, a, b, (0, z)), extrude([(-r, 0), (r, 0), (front, top), (front, low), (r, z), (-r, z)], "x", a, b))
    ring_ = join(box((inner, rim, low), (b, front, top)))
    hollow = box((p["lane"]+H.half+H.j["pocket"]+1.4, rim-1, down), (a, front+1, up))
    cheeks = [extrude([(-r, 0), (r, 0), (r, -7), (front, top-.2), (rim, top-.2)], "x", -b, -a), cyl("x", r, -b, -a), extrude([(rim, low+.2), (front, low+.2), (r, z), (-r, z)], "x", -b, -a), cyl("x", r, -b, -a, (0, z))]
    k = D["knee"]
    ball = (k["lever"]*c(k["lever_deg"]), z+k["lever"]*s(k["lever_deg"]))
    flat = -(k["ball_x"]-PLATE)
    arm = bar("x", (0, z), r, ball, 3.2, flat, -a).cut(cyl("x", 3.9, -99, -b, (0, z)), box((-99, -99, -99), (-b, 4.6, 99)))
    # End stops. The wedge below the hip meets the flat bottom of the yoke at both ends of the travel, the blocks above the knee meet the top of the shin.
    low_, high_ = ends("hip_pitch")
    front_, back_ = swung([(2., -G.neck), (8.6, -G.neck)], -high_), swung([(-2., -G.neck), (-9., -G.neck)], -low_)
    wedge = extrude([crossing(*front_, *back_), front_[1], (front_[1][0], -11.6), (back_[1][0]+1.5, -11.6), back_[1]], "x", -a-.1, a+.1)
    far, near = -ends("knee")[1], -ends("knee")[0]              # a bent knee is negative in the model
    straight, bent = swung([(6.8, SHIN_TOP), (9.6, SHIN_TOP)], near, (0, z)), swung([(-6.8, SHIN_TOP), (-11., SHIN_TOP)], far, (0, z))
    blocks = [extrude([*straight, (straight[1][0], low+.3), (straight[0][0], low+.3)], "x", -a-.1, a+.1), extrude([*bent, (rim+1, bent[1][1]), (rim+1, bent[0][1])], "x", p["lane"]+H.half+.3, a+.1)]
    body = join(outer, ring_, *cheeks, arm, wedge, *blocks)
    cuts = [put(v) for v in seat_cuts(H)]+[hollow]+cheek_cuts((0, 0))+cheek_cuts((0, z))+pivot_cuts("x", -1, -k["ball_x"], ball, 3.6)
    cuts += [cyl("x", G.neck+.5, -a, a, (0, z)), cyl("x", .85, a-1, b+1, (4.5, p["height"])), cyl("x", .85, a-1, b+1, (-2.2, p["height"]))]
    add("thigh", "thigh", kit.solid(body.cut(*cuts)), module="leg frame", note="Holds the hip pitch servo. Bearings for hip and knee at the ends, and the lever for the knee in front")
    servo_in(add, H, "hip_pitch", "thigh", put)
    cheek_bearings(add, "hip pitch", "thigh", 0)
    cheek_bearings(add, "knee", "thigh", z)
    thigh_shell(add, G)
    add("knee lever pin", "thigh", pivot("x", -1, -k["ball_x"], ball, 3.6), "supplier", "metal", density=STEEL, module="leg frame", note=PIN_NOTE)


SHIN_TOP = -6.1                                                 # z of the top of the shin, from the knee
FOOT_OF_SHIN = 5.65                                             # where it gets wider, from the ankle


def crossing(p, q, u, v):
    """Where the line through p and q meets the line through u and v."""
    a = np.column_stack([np.subtract(q, p), np.subtract(u, v)])
    return tuple(np.array(p)+np.linalg.solve(a, np.subtract(u, p))[0]*np.subtract(q, p))


def shin(add, G, K, A):
    """Two servos back to back across the shin, in a ring that ends in a tongue above and below."""
    k, q, t, n, z = D["knee"], D["ankle_pitch"], G.tongue, G.neck, -G.half
    out = {}
    for bay, d, way in ((K, k, -1), (A, q, 1)):
        face = d["ball_x"]-d["up"]
        out[d["side"]] = lambda v, d=d, bay=bay, way=way, face=face: placed(v, (way*(face-bay.face+bay.mid), d["lane"], d["height"]), x=(way, 0, 0))
    knee, foot_ = out[-1], out[1]
    wall, g = 1.5, K.j["pocket"]
    y1, y0 = k["lane"]+K.half+g+wall, q["lane"]-A.half-g-wall
    seat = K.face-(k["ball_x"]-k["up"])-K.rim                   # x of the back of the tabs of the knee servo. Those of the other one are at -seat
    top = SHIN_TOP
    kt, kb = k["height"]+K.near+g, k["height"]-K.far-g          # roof and floor of the two servo cases
    at_, ab = q["height"]+A.near+g, q["height"]-A.far-g
    kf, af = k["height"]-K.s["tab_far"]-.2, q["height"]-A.s["tab_far"]-.2
    roof = k["height"]+K.s["tab_near"]+.2
    deck = box((-t, y0, roof), (t, y1, top))
    neck = join(cyl("x", n, -t, t), box((-t, -n, top-.1), (t, n, 0)))
    blocks = [box((seat, .3, kt), (t, y1, roof+.1)), box((seat, .3, kf), (t, y1, kb)), box((-t, y0, at_), (-seat, -.3, roof+.1)), box((-t, y0, af), (-seat, -.3, ab))]
    walls = [box((-6.6, -.8, min(kf, af)), (6.6, .8, top)), box((-2.2, y1-wall, kf), (17.5, y1, top)), box((-17.5, y0, af), (2.2, y0+wall, top))]
    low = join(extrude([(-n, z), (n, z), (n, z+FOOT_OF_SHIN), (10.5, kf), (y1, kf+4.), (y1, kb+.1), (0, kb+.1), (0, ab+.1), (y0, ab+.1), (y0, af), (-10.5, af), (-n, z+FOOT_OF_SHIN)], "x", -t, t), cyl("x", n, -t, t, (0, z)))
    lug, lug_y = af-2.9, -17.                                   # where the back shell screws on
    body = join(deck, neck, *blocks, *walls, low, cyl("y", 2.7, lug_y, -4., (0, lug)))
    free = [box((-99, .8, kf-.1), (seat, y1-wall, roof-.05)), box((-seat, y0+wall, af-.1), (99, -.8, roof-.05))]          # in front of the tabs, where the screwdriver comes in
    cuts = free+[extrude([(11.9, kf-.1), (y1+.1, kf-.1), (y1+.1, kf+3.2)], "x", -99, 99)]+[knee(v) for v in seat_cuts(K)]+[foot_(v) for v in seat_cuts(A)]+[cyl("x", 1.6, -99, 99), cyl("x", 1.6, -99, 99, (0, z))]
    screw_z = (top+roof)/2
    cuts += [cyl("y", .85, y1-9, 99, (0, screw_z)), cyl("y", .85, lug_y-1, -3., (0, lug))]
    add("shin", "shin", kit.solid(body.cut(*cuts)), module="leg frame", note="The knee servo slides in from the inside of the leg and the ankle servo from the outside")
    servo_in(add, K, "knee", "shin", knee)
    servo_in(add, A, "ankle_pitch", "shin", foot_)
    pin(add, "knee", "shin", lambda v: v, D["screw"]["long"], (-t, t))
    pin(add, "ankle pitch", "shin", lambda v: at(v, 0, 0, z), D["screw"]["long"], (-t, t), head=-1)
    shin_shell(add, G, ((0, screw_z), (0, lug)), (y1, lug_y), (10, 8))


def rounded(half, front, back, z0, z1, r, x=0.):
    """A box with round corners, and softer edges above and below."""
    b = box((x-half, back, z0), (x+half, front, z1))
    return cq.Workplane(obj=b).edges("|Z").fillet(r).edges("|X or |Y").fillet(1.).val()


def sleeve(half, front, back, z0, z1, r, x=0.):
    return rounded(half, front, back, z0, z1, r, x).cut(rounded(half-WALL, front-WALL, back+WALL, z0-9, z1+9, r-WALL, x))


def thigh_shell(add, G):
    """Two halves around the thigh, each with one screw from outside. The back one ends higher, where the calf comes up."""
    q, z = D["shell"], D["hip_pitch"]["height"]
    whole = sleeve(q["thigh_half"], q["thigh_front"], q["thigh_back"], q["thigh_low"], q["thigh_top"], 5., q["thigh_x"])
    face = q["thigh_x"]+q["thigh_half"]
    for label, y, side in (("front", 4.5, box((-99, 1.1, -99), (99, 99, 99))), ("back", -2.2, box((-99, -99, q["thigh_low_back"]), (99, .9, 99)))):
        half = whole.intersect(side)
        screw, cut = shell_screw("x", face-.2, 1, (y, z), 6)
        post = cyl("x", 3., G.cheek[1]+.05, face-.4, (y, z)).intersect(side)
        add(f"thigh shell {label}", "thigh", largest(kit.onto(half, post).cut(*cut)), colour="shell", module="leg shells", material="shell", note="Held by one M2 x 6 screw from outside")
        add(f"thigh shell {label} screw", "thigh", screw, "supplier", "metal", density=STEEL, module="leg shells", note="M2 x 6 self-tapping")


def shin_shell(add, G, spots, stops, longs):
    """Two halves around the shin with one screw each. The hem rises in front, where the shoe comes up, and behind."""
    q = D["shell"]
    whole = sleeve(q["shin_half"], q["shin_front"], q["shin_back"], q["shin_low"], q["shin_top"], q["shin_round"])
    def under(tilt, height, y):                                 # everything of the shin that is lower than height above the pitch axis when the ankle is tilted
        v = box((-99, y, -99), (99, 199, height)) if tilt > 0 else box((-99, -199, -99), (99, y, height))
        return v.rotate(kit.V(0, 0, 0), kit.V(1, 0, 0), tilt).moved(cq.Location(kit.V(0, 0, -G.half)))
    whole = whole.cut(under(D["limits"]["ankle_pitch"][1], q["hem_front"], q["hem_from"]), under(D["limits"]["ankle_pitch"][0], q["hem_back"], -9.))
    a, b, floor = q["scoop"]
    scoop = cq.Workplane(obj=box((a, -99, floor), (b, -9., 99))).edges("|Y").fillet(4.).val()
    whole = whole.cut(scoop)
    for label, m, face, spot, stop, long in zip(("front", "back"), (1, -1), (q["shin_front"], q["shin_back"]), spots, stops, longs):
        side = box((-99, min(m*.1, m*99), -199), (99, max(m*.1, m*99), 99))
        screw, cut = shell_screw("y", face-m*.2, m, spot, long)
        post = cyl("y", 3.2 if m > 0 else 2.6, *sorted((stop+m*.05, face-m*.4)), spot)
        add(f"shin shell {label}", "shin", largest(kit.onto(whole.intersect(side), post).cut(*cut)), colour="shell", module="leg shells", material="shell", note=f"Held by one M2 x {long} screw")
        add(f"shin shell {label} screw", "shin", screw, "supplier", "metal", density=STEEL, module="leg shells", note=f"M2 x {long} self-tapping")


# --- what the pelvis holds of the right leg, seen from the roll axis ----------

EARS = 5.9, -15.                                                # y between which the tongue of the pelvis runs
YOKE_TOP = -4.6                                                 # z of the flat between the ears of the yoke


def roll_places(R):
    """y of the horn's face, of the side of the servo's tabs that it points to, and of the wall in front of its case. Its output looks backward, so the case stands right above the joint."""
    face = D["hip_roll"]["ball_y"]+D["hip_roll"]["up"]
    return face, face+R.face-R.rim, face+R.face+.2+1.


def mount(G, R):
    """Walls around the roll servo and, under it, the tongue that the yoke turns on."""
    (dx, dz), j, w = G.servo_roll, R.j, R.wide
    _, rim, end = roll_places(R)
    floor = dz-R.near-j["pocket"]-j["wall"]
    roof = dz+R.s["tab_far"]+.2
    f0, b0 = EARS[0]-.3, EARS[1]+.3
    walls = box((dx-w, rim, floor), (dx+w, end, dz+R.far+j["pocket"]+j["wall"]))
    ledge = extrude([(rim, dz+R.far), (rim, roof), (rim+8.5, roof), (rim+12, dz+R.far)], "x", dx-w, dx+w)
    neck = join(box((dx-w, rim, 3.4), (dx+w, f0, floor+.1)), box((dx-w, b0, 2.), (dx+w, rim+.1, 4.)))          # behind the tabs it has to pass under them and the horn
    tongue = join(cyl("y", G.neck, b0, f0), box((-5., b0, 0), (5., f0, 4.)))
    # The end stops: the flat top of the yoke, tilted as far as it goes, meets these two wings.
    top, deg = YOKE_TOP, ends("hip_roll")[1]
    wing = [(x, (x*s(deg)+top)/c(deg)) for x in (4.6, 6.8)]
    tongue = join(tongue, *(extrude([(m*x, v) for x, v in [*wing, (6.8, 3.9), (4.6, 3.9)]], "y", b0+.5, f0-.5) for m in (-1, 1)))
    return join(walls, ledge, neck, tongue)


def ankle(add, G, F):
    """Two cheeks on the pitch axis, a plate in front for the horn of the servo in the shoe, one behind for its bearing, and the lever of the pitch rod."""
    j, (a, b), r, z, q = F.j, G.cheek, G.round, -G.ankle_drop, D["ankle_pitch"]
    y1 = D["foot"]["front"]
    i1, i0 = y1-3., -(G.neck+.7)
    y0 = i0-j["back"]
    top = -1.
    cheeks = [join(cyl("x", r, *span(m, a, b)), box((sorted((m*a, m*b))[0], y0, -r), (sorted((m*a, m*b))[1], y1, 0 if m else 0)).intersect(box((-99, -99, -r), (99, 99, top)))) for m in (-1, 1)]
    cheeks = [join(v, box((sorted((m*a, m*b))[0], -r, top-.1), (sorted((m*a, m*b))[1], r, 0))) for v, m in zip(cheeks, (-1, 1))]
    disc = lambda y, w, rad: join(cyl("y", rad, y, w, (0, z)), box((-b, y, -r), (b, w, top))).intersect(box((-99, -99, -99), (99, 99, top)))
    front, back = disc(i1, y1, 8.9), disc(y0, i0, 7.)
    ball = (q["lever"]*c(q["lever_deg"]), q["lever"]*s(q["lever_deg"]))
    flat = q["ball_x"]-PLATE
    arm = bar("x", (0, 0), r, ball, 3.2, a, flat).cut(cyl("x", 3.9, b, 99), box((b, -4.6, -99), (99, 99, 99)))
    far = j["boss"][1]+D["foot"]["behind"]                      # the post in the shoe stands clear of the way of its servo
    # The end stops of the pitch: two posts behind that meet the slanted back of the shin, and two in front that meet its tongue.
    wide_at = q["height"]-F.s["tab_far"]-.2+G.half              # where the shin has its full depth, from the ankle
    down, lift = (-v for v in ends("ankle_pitch"))
    slant, tongue_ = swung([(-G.neck, FOOT_OF_SHIN), (-10.5, wide_at)], down), swung([(G.neck, 0), (G.neck, FOOT_OF_SHIN), (10.5, wide_at)], lift)
    along = lambda p, q, y: (y, p[1]+(q[1]-p[1])*(y-p[0])/(q[0]-p[0]))
    behind = [(y0, top-.1), along(*slant, y0), along(*slant, slant[0][0]-.15), (i0-.1, .9), (i0-.1, top-.1)]
    before = [(i1, top-.1), along(*tongue_[:2], i1), tongue_[1], along(*tongue_[1:], y1), (y1, top-.1)]
    posts = [extrude(v, "x", *span(m, 3.2, 7.2)) for v in (behind, before) for m in (-1, 1)]
    seat = i1+j["m2_head"][1]
    cuts = cheek_cuts((0, 0))+pivot_cuts("x", 1, q["ball_x"], ball, 3.6)
    across = math.hypot(*F.holes()[0])                           # the horn sits an eighth of a turn further than on other joints, and its upper hole stays empty: a screwdriver reaches the other three past the plate behind
    spots = [(across*c(k), across*s(k)+z) for k in (180, 270, 0)]
    for w in spots:
        cuts += [cyl("y", j["m2_hole"], 0, y1+1, w), cyl("y", j["m2_head"][0]+.15, 0, seat, w), cyl("y", 1.8, y0-1, i0+1, w)]
    back_pin = lambda v: forward(v, origin=(0, y0-far-F.boss_out+F.mid, z))
    rear = copy.copy(F)                                         # the same bearing on a longer screw. Its nut stays where the plate is
    rear.back_in, rear.j = F.back_in+D["foot"]["behind"], {**j, "m3_length": D["foot"]["screw"]}
    cuts += [cyl("y", j["centre_hole"], 0, y1+1, (0, z)), cyl("y", j["m3_hole"], y0-far-1, 0, (0, z)), back_pin(at(F.hexagon(j["nut_pocket"][0], rear.back_in-j["nut_pocket"][1], 8), -F.mid))]
    add("ankle", "ankle", kit.solid(join(*cheeks, front, back, arm, *posts).cut(*cuts)), module="leg frame", note="Three screws hold it to the horn of the servo in the shoe, put in on the table through the notches of the plate behind. The arm behind is the lever of the ankle")
    ring_ = cyl("y", j["boss"][0], y0-far, y0, (0, z)).cut(cyl("y", j["m3_hole"], y0-far-1, y0+1, (0, z)))
    add("ankle roll ring", "ankle", kit.solid(ring_), module="leg frame", note="Goes in last. Without it there is room behind the ankle to push it onto the shaft of the servo")
    rows = [join(cyl("y", .85, seat, seat+j["m2_length"], w), cyl("y", 1.9, seat-1.3, seat, w)) for w in spots]
    deep = y1+F.face-F.deep-F.s["boss"][1]
    add("ankle roll fork screws", "ankle", cq.Compound.makeCompound(rows), "supplier", "metal", density=STEEL, module="leg frame", note="3 x M2 x 4")
    add("ankle roll centre screw", "ankle", join(cyl("y", 1.1, y1, deep, (0, z)), cyl("y", 2.2, y1-1.6, y1, (0, z))), "supplier", "metal", density=STEEL, module="leg frame", note="M2.5 screw supplied with the servo. It is laid into the ankle before that goes onto the shaft, and turned through the hole of the bearing")
    idle(add, rear, "ankle roll", "ankle", back_pin, "leg frame")
    cheek_bearings(add, "ankle pitch", "ankle", 0)
    add("ankle pitch lever pin", "ankle", pivot("x", 1, q["ball_x"], ball, 3.6), "supplier", "metal", density=STEEL, module="leg frame", note=PIN_NOTE)


def foot(add, L, G, F):
    """The shoe. It is the one from before with its servo 8 mm further back, a lower toe, and a soft pad under it that can be changed."""
    j, y1, ground = F.j, D["foot"]["front"], -G.ankle_roll
    lie = lambda v: placed(v, (0, y1+F.face-F.mid, 0), x=(0, -1, 0), z=(-1, 0, 0))
    (xa, xb), (ya, yb) = D["foot"]["x"], D["foot"]["y"]
    cx, a, back = (xa+xb)/2, (xb-xa)/2, 1.6
    level = lambda h: ground+h
    cap_y, heel_y, heel_top = 27.5, -16.6, .5
    shoe = lambda d: loft([(level(0 if d == 0 else 2), a-.6-d, yb-.6-d, ya+.6+d), (level(6), a-d, yb+.6-d, ya+d), (level(13), a-.4-d, yb+.6-d, ya+.4+d), (level(18), a-1.8-d, yb-.8-d, ya+1.4+d), (level(21.4)-.8*d, a-5-d, yb-7-d, ya+3+d), (level(23.6)-d, a-9.5-d, yb-15-d, ya+6+d)], 4.2, x=cx)
    whole, room = shoe(0), shoe(1.4)
    soft, top = ground+D["foot"]["pad"], ground+D["foot"]["pad"]+D["foot"]["sole"]
    sole = whole.intersect(box((-99, -99, soft), (99, 99, top)))
    p0 = -(G.neck+.7)-j["back"]-j["boss"][1]-D["foot"]["behind"]-j["seat"]
    p1 = p0-j["idler_plate"]
    w = 6.4
    post = join(box((-w, p1, ground+1), (w, p0, 0)), cyl("y", w, p1, p0))
    ribs = [extrude([(p1+.5, ground+1), (p1-3.6, ground+1), (p1-3.6, ground+4), (p1+.5, 2)], "x", *sorted((m*4.2, m*w))) for m in (-1, 1)]
    under = lie(F.cradle(idler=False, back=back)).BoundingBox()
    bed = box((under.xmin+1, under.ymin, ground+1), (under.xmax-3, under.ymax, -F.half))
    rim = box((xb-4.6, -10, ground+1), (xb-2.4, 24, ground+4.5)).intersect(whole)
    # The end stops of the ankle roll. Inside, the bottom of the ankle comes down on one. Outside the servo has to slide in there, so its lever comes down on one beside the post.
    q, deg = D["ankle_pitch"], ends("ankle_roll")[1]
    lean = math.asin((G.round-3.2)/q["lever"])-math.radians(q["lever_deg"]-180)          # the lower edge of the lever, against level
    low = lambda y: G.ankle_drop-G.round/math.cos(lean)-y*math.tan(lean)
    free_ = y1+F.face-F.rim-30.1                                # how far back the way of the servo goes
    stops = [extrude([(m*x, v) for x, v in ((x0, (h-x0*s(deg))/c(deg)), (12.6, (h-12.6*s(deg))/c(deg)), (12.6, ground+1), (x0, ground+1))], "y", ya_, yb_)
             for m, x0, h, ya_, yb_ in ((-1, 9.9, G.ankle_drop-G.round, -(G.neck+.7)-j["back"], -(G.neck+.7)), (1, 9., low(free_), free_-4., free_))]              # the first stands beside the way of a screwdriver to the servo
    body = join(sole, post, *ribs, rim, bed, *stops, lie(F.cradle(idler=False, back=back)))
    cuts = [lie(v) for v in F.pocket(nut=False)]+[cyl("y", j["spacer_hole"], p1-1, p0+1)]
    spots = [(xa+3.1, cap_y+2.6), (xb-6, yb-18), (xb-9, ya+6)]
    for spot in spots:
        cuts += [cyl("z", 1.1, ground-1, ground+9, spot), cyl("z", 2.1, ground-1, ground+1.2, spot)]
    clear = box((-99, -99, top+.04), (99, 99, 99)).cut(shoe(1.65)).intersect(join(box((-99, cap_y-.3, -99), (99, 99, 99)), box((-99, -99, -99), (99, heel_y+.3, heel_top+.3))))
    add("foot", "foot", kit.solid(body.cut(*cuts, clear)), module="leg frame", note="Sole, cradle for the ankle roll servo and the post for its bearing in one print")
    out_there = ((-99, spots[0][1]), None, (spots[2][0], -99))    # two screws are so close to the edge that their hole is open to it
    ways = [box((min(q[0]-2.5, e[0]) if e[0] < q[0] else q[0]-2.5, min(q[1]-2.5, e[1]) if e[1] < q[1] else q[1]-2.5, ground-1), (q[0]+(0 if e[0] < q[0] else 2.5), q[1]+(0 if e[1] < q[1] else 2.5), soft+1)) for q, e in zip(spots, out_there) if e]
    under_it = whole.intersect(box((-99, -99, ground), (99, 99, soft))).cut(*[cyl("z", 2.5, ground-1, soft+1, q) for q in spots], *ways)
    add("sole pad", "foot", kit.solid(under_it), module="leg frame", material="soft", note="TPU 95A, 1 mm, held by double-sided tape. Pull it off when it is worn. The screws of the shoe are reached through its holes")
    add("ankle roll servo", "foot", lie(F.servo()), "supplier", "servo", mass=None, module="servos", note=F.name, servo="ankle_roll")
    add("ankle roll tab screws", "foot", lie(F.tab_screws()), "supplier", "metal", density=STEEL, module="servos", note=f"{len(F.s['holes'])} x M2 x {j['tab_screw']} self-tapping")
    add("ankle roll horn", "ankle", placed(F.horn(), (0, y1+F.face-F.mid, -G.ankle_drop), x=(0, -1, 0), z=(-1, 0, 0)).rotate(kit.V(0, 0, -G.ankle_drop), kit.V(0, 1, -G.ankle_drop), 45), "supplier", "metal", mass=F.s["horn"]["mass_g"], module="servos", note=F.s["horn"]["name"])
    shell = whole.cut(room, box((-99, -99, -99), (99, 99, top+.05)))
    cap, heel = shell.intersect(box((-99, cap_y, -99), (99, 99, 99))), shell.intersect(box((-99, -99, -99), (99, heel_y, heel_top)))
    posts = [cyl("z", 2.5, top+.05, ground+9, q) for q in spots]
    posts[1] = join(posts[1], box((spots[1][0], spots[1][1]-1.2, top+.05), (xb, spots[1][1]+1.2, ground+9)))          # it stands free of the wall, and would be lost without this web
    pilot = [cyl("z", .85, ground, ground+8.6, q) for q in spots]
    add("toe cap", "foot", largest(kit.onto(cap, *[p.intersect(whole) for p in posts[:2]]).cut(*pilot[:2])), colour="shell", module="leg shells", material="shell", note="Held by two M2 x 8 screws from below")
    add("heel cup", "foot", largest(kit.onto(heel, posts[2].intersect(whole)).cut(pilot[2])), colour="shell", module="leg shells", material="shell", note="Held by one M2 x 8 screw from below")
    add("shoe screws", "foot", cq.Compound.makeCompound([join(cyl("z", .85, ground+1.2, ground+8.4, q), cyl("z", 1.9, ground+.1, ground+1.2, q)) for q in spots]), "supplier", "metal", density=STEEL, module="leg shells", note="3 x M2 x 8 countersunk")
