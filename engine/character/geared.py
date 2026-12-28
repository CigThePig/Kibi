"""The geared arm: two servos side by side in the upper arm, a bevel gear pair in the shoulder, another in the elbow, and a wrist that turns the hand.

Everything is drawn for the right side in the frame of the link that carries it. The left arm is the mirror image. Lengths come from
design/arms/arms.json, which the joints in body.py and the study read too. a below is how far the roll gears sit in front of the pitch axis.
"""
import json
import math
from pathlib import Path

import cadquery as cq

import gears
import kit
from bay import Bay
from kit import at, box, cyl, extrude, join, placed, ring

DATA = Path(__file__).resolve().parents[2]/"design"/"arms"/"arms.json"
SPEC = json.loads(DATA.read_text(encoding="utf-8"))
G, S, U, B, W, C = (SPEC[k] for k in ("gear", "shoulder", "upper", "bearing", "wrist", "spring"))
HANDS = json.loads((DATA.parents[1]/"hands"/"hands.json").read_text(encoding="utf-8"))
I, D = HANDS["interface"], HANDS["servo"]
STEEL = 7.85
CLICK = 360/W["teeth"][1]                                       # deg between two places where a wrist without a servo stays

BEVEL = gears.Bevel(G["module"], G["teeth"], G["face"], G["pressure_deg"], G["play"])
SEAT = BEVEL.back+G["ring_base"]                                # d of the plate that the fixed ring stands on
HORN = BEVEL.back+G["pinion_base"]                              # d of the face of the servo's horn
CHEEK = 2.                                                      # thickness of the plate behind a ring
NEAR = 5.95                                                     # d where the inner ring of the near bearing begins
EAR = BEVEL.tip+.3                                              # an ear passes behind the pinion here
MOTOR = gears.Spur(W["module"], W["teeth"][0], W["pressure_deg"], W["play"])
ROTOR = gears.Spur(W["module"], W["teeth"][1], W["pressure_deg"], W["play"])
RATIO = W["teeth"][0]/W["teeth"][1]                             # the hand turns this much further than its servo
PIN = 1.5                                                       # radius of the M3 screws that the joints turn on
BENT = 118.                                                     # deg that the elbow bends in every body with these arms


WRIST_SERVO = "FS0307"
INSIDE = ("rollgear", "elbowgear", "wristgear")                # links that turn with a servo, behind guards and shells
LINKS = ("carrier", "upper", "forearm", "hand", *INSIDE)


def wrist_servo():
    """The data of the wrist servo, from the parts list of the hand, which has the same one."""
    s, w = json.loads((DATA.parents[1]/"hands"/"parts.json").read_text(encoding="utf-8"))["servos"][WRIST_SERVO], SPEC["wrist_servo"]
    low, high = s["pulse_us"]
    return dict(s, motor=dict(s["motor"], resolution_deg=round(w["dead_band_us"]*s["travel_deg"]/(high-low), 3), lash_deg=.5*w["lash_factor"], lash_factor=w["lash_factor"]))


def stage(where):
    """What a pair of gears does to the servo behind it: how far the joint turns for one turn of the servo, the play it adds in deg and the share of the torque that arrives."""
    t, k = SPEC["stage"], 1. if where != "wrist" else RATIO
    r = MOTOR.r/k if where == "wrist" else BEVEL.mean
    return dict(ratio=k, play_deg=round(math.degrees(t["play_mm"]/r), 3), efficiency=t["efficiency"])


def spring(where):
    """The torsion spring around a hinge: torque in mN.m with the joint at 0, and how much more for each deg. It pushes the joint back to 0. Then the bending stress in its wire at the end of the travel, in MPa."""
    rate = C["modulus_gpa"]*1e3*C["wire"]**4/(10.8*C["mean"]*C["turns"])/360
    zero, far = C["at_zero_mNm"][where], SPEC["limits"][{"shoulder": "shoulder_roll", "elbow": "elbow"}[where]][1]
    return dict(zero=zero, rate=round(rate, 5), stress=round(32*(zero+rate*far)/(math.pi*C["wire"]**3)))


def told(side, wrist, grams):
    """One line about an arm for the list of a body."""
    how = f"The wrist turns the hand by {-SPEC['limits']['wrist_turn'][0]} deg to both sides, with a {WRIST_SERVO} of its own" if wrist == "turn" else f"The hand is set by hand in steps of {360/W['teeth'][1]:g} deg and stands at {0 if wrist == 'fixed' else wrist:g}"
    return f"{side} arm: geared, {grams:.0f} g without the hand. {SPEC['arms']['geared']}. {how}"


class Arm:
    """Where the joints and the servos of a geared arm are, for a given servo."""

    def __init__(self, roll="STS3032", elbow="STS3032", horn_x=33.4):
        self.a, self.reach, self.long, self.apart = S["y"], S["reach"], U["long"], U["apart"]
        self.A, self.E = Bay(roll), Bay(elbow)
        self.shoulder_x = horn_x+self.reach
        self.mid = self.apart/2                                 # middle of the upper arm, and the axis of forearm and hand
        self.elbow = (self.mid, self.a, -self.long)
        self.hand = (0., -W["behind"], -(110.+I["palm_z"]-self.long))          # in the frame of the forearm
        self.tip = (0., 0., I["palm_z"])                        # middle of the palm in the frame of the hand
        self.top_a = -HORN-(self.A.face-self.A.deep)            # front of the roll servo, which looks up
        self.low_a = self.top_a-self.A.deep
        self.low_b = -self.long+HORN+(self.E.face-self.E.deep)  # front of the elbow servo, which looks down
        self.top_b = self.low_b+self.E.deep

    def roll(self, s):
        """From the frame of a bay to the roll servo: output up, long side to the back."""
        return placed(s, (0, self.a, -HORN-(self.A.face-self.A.mid)), x=(0, 0, 1), z=(0, 1, 0))

    def bend(self, s):
        """The same for the elbow servo: output down."""
        return placed(s, (self.apart, self.a, -self.long+HORN+(self.E.face-self.E.mid)), x=(0, 0, -1), z=(0, 1, 0))


def largest(shape, crumbs=1.):
    """The one piece that a part consists of. Cuts may leave crumbs behind, but a post or a stop that is not joined to the rest is a mistake in the drawing."""
    first, *others = sorted(shape.Solids(), key=lambda s: -s.Volume())
    if sum(s.Volume() for s in others) > crumbs:
        raise ValueError("a part falls into pieces. Loose: "+", ".join(f"{s.Volume():.0f} mm3 at ({', '.join(f'{v:.1f}' for v in s.Center().toTuple())})" for s in others))
    return first


def phase(contact_deg, joint):
    """Turns a pinion so that its teeth stand in the gaps of the ring, whose middle tooth is ring_at away from where they touch."""
    ring_ = {"shoulder": -1, "elbow": 1}[joint]*G["ring_at"][joint]
    return (contact_deg+ring_)*G["teeth"]/360-.5


def bare(bay):
    """A servo without its ears, which are cut off flush."""
    b, s = bay, bay.s
    r, k = s["boss"]
    q, n = s["spline"]
    shaft = cyl("x", q, b.deep+k, b.deep+k+n).cut(cyl("x", 1.1, b.deep, b.deep+k+n+1))
    return at(join(box((0, -b.half, -b.far), (b.deep, b.half, b.near)), cyl("x", r, b.deep, b.deep+k), shaft), -b.mid)


def pinion(phase_):
    """The gear on a servo. The screw of the servo goes through its middle and sits on the metal horn."""
    s = BEVEL.solid(bore=2.45, base=G["pinion_base"], rim=9.6, phase=phase_, hub=(6., 7.6))
    return s.cut(*[cyl("z", .85, -HORN-1, -HORN+3.3, p) for p in spots()])


def spots():
    return [(6*math.cos(math.radians(k)), 6*math.sin(math.radians(k))) for k in (45, 135, 225, 315)]


def horn_set(bay):
    """Horn and screws in the frame of a pinion. Four headless screws go through the threads of the horn into the gear and carry the torque. The thrust of the teeth presses the gear onto the horn."""
    turned = lambda s: placed(s, (0, 0, -HORN-(bay.face-bay.mid)), x=(0, 0, 1), z=(0, 1, 0))
    h = bay.s["horn"]
    under = -HORN-h["disc"]
    rows = [cyl("z", .85, under, under+4, p) for p in spots()]
    root = -HORN-(bay.face-bay.deep-bay.s["boss"][1])
    centre = join(cyl("z", 1.1, root, -HORN), cyl("z", 2.2, -HORN, -HORN+1.6))
    return turned(bay.horn()), cq.Compound.makeCompound([*rows, centre])


def ring_gear():
    """The gear that does not turn with a servo, less than half a circle of it. Three screws hold it from behind. A tooth stands in its middle, which is +x."""
    s = BEVEL.solid(bore=G["ring_bore"], base=G["ring_base"], rim=9.0)
    h = math.radians(G["ring_deg"]/2)
    keep = extrude([(0, 0), (99*math.cos(h), -99*math.sin(h)), (199, -99), (199, 99), (99*math.cos(h), 99*math.sin(h))], "z", -99, 9)
    notch = box((G["ring_bore"]-1, -.36, -SEAT+2.4), (C["mean"]/2+.4, .36, 0)).rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), C["notch_deg"])       # one end of the spring slips in from the open side
    return largest(s.intersect(keep).cut(notch, *[cyl("z", .85, -SEAT-1, -SEAT+3.2, p) for p in ring_spots()]))


COIL = f"1 torsion spring, {C['wire']:g} mm wire, {C['mean']+C['wire']:g} mm outside, {C['turns']:g} turns, half of them wound left"


def coil(leg, left):
    """The turns of a spring in the frame of a ring, with the joint at 0. They start at the notch of the ring and end at the angle leg."""
    r, low, high, start = C["mean"]/2, -C["to"], -C["from"], C["notch_deg"]
    turns = C["turns"]+((start-leg if left else leg-start)/360) % 1
    path = cq.Wire.makeHelix((high-low)/turns, high-low, r, lefthand=left).moved(cq.Location(kit.V(0, 0, low)))
    return cq.Workplane("XZ", origin=(r, 0, low)).circle(C["wire"]/2).sweep(cq.Workplane(obj=path), isFrenet=True).val().rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), start)


def hook():
    """The end of the spring that sits in the notch of the ring gear, in the frame of the ring. It turns with the ring, so it is a part of its own here."""
    k = math.radians(C["notch_deg"])
    return cyl("z", C["wire"]/2, -SEAT+2.7, -C["to"]-.02, (C["mean"]/2*math.cos(k), C["mean"]/2*math.sin(k)))


def ring_spots():
    r = G["screw_circle"]
    return [(r*math.cos(math.radians(k)), r*math.sin(math.radians(k))) for k in (-58, 0, 58)]


def at_shoulder(s, a):
    """From the frame of a ring to the yoke, and at_elbow() to the forearm, where X is how far the point where the axes meet lies outside the middle."""
    k = math.radians(G["ring_at"]["shoulder"])
    return placed(s, (0, a, 0), x=(math.sin(k), 0, -math.cos(k)), z=(0, -1, 0))


def at_elbow(s, X):
    k = math.radians(G["ring_at"]["elbow"])
    return placed(s, (X, 0, 0), x=(0, math.sin(k), math.cos(k)), z=(1, 0, 0))


def ring_screws():
    """M2 x 4 countersunk through the plate, and what they cut out of it."""
    z = -SEAT-CHEEK
    screws = [join(cyl("z", .85, z+.1, z+4, p), cyl("z", 1.9, z+.05, z+1.2, p)) for p in ring_spots()]
    cuts = [s for p in ring_spots() for s in (cyl("z", 1.1, z-1, -SEAT+1, p), cyl("z", 2.05, z-1, z+1.25, p))]
    return screws, cuts


def ball_bearing(axis, start, spec, centre=(0, 0)):
    return ring(axis, spec["outer"], spec["bore"], start, start+spec["wide"], centre)


# --- shoulder ------------------------------------------------------------------

def shoulder(add, A):
    """A yoke on the horn of the pitch servo. The arm hangs in it on one long screw, and a gear on its front plate makes the arm swing out."""
    a, hx = A.a, -A.reach
    P = A.A                                                     # the pitch servo is the same kind, and stays where it is in the chest
    hub = 2.6
    d = lambda v: a+v                                           # along the roll axis, from the point where the gear axes meet
    front, back = SEAT+CHEEK, -(EAR+CHEEK+.1+.3)                # outer face of the front plate, inner face of the back plate
    thick = 2.8
    plate = box((hx+1.4, d(back-thick), -7.4), (-7.5, d(front), 12.2))
    top = box((-8, d(back-thick), 10.1), (1.5, d(front), 12.2))
    roof = cq.Workplane(obj=join(plate, top)).edges("|X and >Z").fillet(3.).edges("|Y and >X and >Z").fillet(1.2).val()
    cheek_f = join(cyl("y", 9.9, d(SEAT), d(front)), box((-8, d(SEAT), -7.4), (0, d(front), 11)))
    cheek_b = join(cyl("y", 7., d(back-thick), d(back)), box((-8, d(back-thick), -7.), (0, d(back), 11)))
    soft = cq.Workplane(obj=box((-99, d(back-thick), -99), (99, d(front), 12.2))).edges("|X and >Z").fillet(3.).val()
    body = join(roof, cheek_f.intersect(soft), cheek_b.intersect(soft), cyl("x", 10.6, hx, hx+hub).intersect(box((-99, -99, -7.4), (99, 99, 99))), ring("x", 10.6, 9.4, hx-3, hx+.1),
                cyl("y", G["ring_bore"]-.1, d(NEAR+.3), d(SEAT+.1)), cyl("y", B["inner_ring"], d(NEAR), d(NEAR+.4)), cyl("y", B["inner_ring"], d(back-.1), d(back+.3)))
    # A clip for the wires on the back plate. They are pushed in from the side, and pass the axis of the roll joint close to it.
    clip = box((-8.4, -16.3, 1.6), (-3.4, d(back-thick)+.3, 6.8)).cut(cyl("z", 1.4, 0, 9, (-5.8, -13.9)), box((-9, -14.9, 0), (-5.8, -12.9, 9)))
    body = join(body, clip)
    head, nut = 9.8, back-.9                                    # d of the seat of the screw's head and of the nut
    cuts = [cyl("y", PIN+.05, -99, 99), cyl("y", 3., d(head), 99), ybore(Bay.hexagon(5.7, 0, 9), d(nut-9))]
    turned = lambda s: at_shoulder(s, a)
    screws, holes = ring_screws()
    cuts += [turned(c) for c in holes]
    # The pinion swings past the lower edge of the yoke when the arm comes in.
    sweep = join(cyl("z", BEVEL.tip+.25, -HORN-3, -BEVEL.near+.3, (0, a)), cq.Solid.makeCone(BEVEL.tip+.25, BEVEL.tip*BEVEL.k+.25, BEVEL.near-BEVEL.top, kit.V(0, a, -BEVEL.near+.29), kit.V(0, 0, 1)))
    cuts += [sweep.rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), k) for k in (0, 3, 6)]
    j = P.j
    for y, z in P.holes():
        cuts += [cyl("x", j["m2_hole"], hx-9, 0, (y, z)), cyl("x", j["m2_head"][0]+.15, hx+hub-j["m2_head"][1], 0, (y, z))]
    cuts.append(cyl("x", j["centre_hole"], hx-9, 0))
    add("shoulder yoke", "carrier", kit.solid(body.cut(*cuts)), colour="shell", module="arm frame", note="Screws onto the horn of the shoulder pitch servo. The arm hangs between its two plates. The ring gear sits on the front one")
    add("shoulder ring gear", "carrier", turned(ring_gear()), module="arm frame", material="gear", note="Stands still. The pinion of the roll servo climbs around it")
    add("shoulder spring hook", "carrier", turned(hook()), "provisional", "gear", density=STEEL, module="arm frame", note="End of the shoulder spring, in the notch of the ring gear")
    add("shoulder ring screws", "carrier", cq.Compound.makeCompound([turned(s) for s in screws]), "supplier", "metal", density=STEEL, module="arm frame", note="3 x M2 x 4 countersunk")
    add("shoulder pitch horn", "carrier", placed(P.horn(), (hx-(P.face-P.mid), 0, 0)), "supplier", "metal", mass=P.s["horn"]["mass_g"], module="servos", note=P.s["horn"]["name"])
    seat = hx+hub-j["m2_head"][1]
    rows = [join(cyl("x", .85, seat-j["m2_length"], seat, p), cyl("x", 1.9, seat, seat+1.3, p)) for p in P.holes()]
    deep = P.deep+P.s["boss"][1]-P.face+hx
    rows.append(join(cyl("x", 1.1, deep, hx), cyl("x", 2.2, hx, hx+1.6)))
    add("shoulder pitch horn screws", "carrier", cq.Compound.makeCompound(rows), "supplier", "metal", density=STEEL, module="servos", note="4 x M2 x 4 countersunk and the servo's own centre screw")
    # The screw that the arm turns on, with its nut. Both stay with the yoke.
    screw = join(cyl("y", PIN-.02, d(head-25), d(head)), cyl("y", 2.85, d(head), d(head+1.65)), ybore(Bay.hexagon(5.5, 0, 1.8), d(nut-1.8)))
    add("shoulder axle", "carrier", screw, "supplier", "metal", density=STEEL, module="arm frame", note="M3 x 25 button head and thin nut")


def ybore(s, y0):
    """A shape along +x laid along +y, starting at y0."""
    return placed(s, (0, y0, 0), x=(0, 1, 0), z=(0, 0, 1))


# --- upper arm -----------------------------------------------------------------

def upper(add, A):
    """Two half shells that clamp both servos back to back. The inner one hangs in the shoulder and holds the inner side of the elbow, the outer one the other."""
    a, m, w = A.a, A.mid, U["wall"]
    g = .15
    x0, x1 = -A.A.half-g/2, A.apart+A.E.half+g/2
    y0, y1 = a-A.A.far-g, a+A.A.near+g                          # room for the cases
    low = -A.long
    d = lambda v: a+v
    # Room for a column of servo each, and rounds around the horns.
    col_a = box((x0-w, y0-w, A.low_a-g-w), (m, y1+w, A.top_a+g+1.35))
    col_b = box((m, y0-w, A.low_b-g-1.35), (x1+w, y1+w, A.top_b+g+w))
    skirt = 9.35
    keep = box((x0-w, -99, -99), (x1+w, 99, 99))
    spine = cq.Workplane(obj=box((m-4, y0-w-.62, A.low_a+.5), (m+4, y0-w+.2, A.top_b-.5))).edges("|Z and <Y").fillet(.5).val()      # the wall behind the groove of the leads
    wide = BEVEL.tip+.25+.85
    round_a = cyl("z", wide, A.top_a, -HORN-.3, (0, a)).intersect(keep)
    round_b = cyl("z", wide, low+HORN+.3, A.low_b, (A.apart, a)).intersect(keep)
    body = cq.Workplane(obj=join(col_a, col_b)).edges("|Z").edges("<X or >X").fillet(2.4).val()
    # Ear behind the roll pinion, with a sleeve for both bearings that reaches over the pinion.
    e0, e1 = d(-EAR-CHEEK-.1), d(-EAR)
    ear = join(box((-5, e0, A.top_a), (5, e1, 0)), cyl("y", 5., e0, e1), cyl("y", 4.6, e0, d(NEAR-.05)))
    foot = extrude([(y0-w+1, A.top_a+.5), (e0+.1, A.top_a+.5), (e0+.1, -HORN+.2)], "x", -4, 4)
    # Elbow: an ear on the inner side of the ring gear, and a bracket that comes from behind and passes below the pinion.
    b0, b1 = SEAT+CHEEK+.3, SEAT+CHEEK+.3+2.7                   # inner ear, measured from the pinion towards the body
    c0, c1 = 5.5, 7.6                                           # bracket, on the other side of the pinion's axis
    X = A.apart
    inner = join(box((X-b1, a-4.8, low), (X-b0, a+4.8, A.low_a)), cyl("x", 4.8, X-b1, X-b0, (a, low)), cyl("x", B["inner_ring"], X-b0-.1, X-b0+.3, (a, low)))
    rise = a-EAR-2.3
    bracket = join(cyl("x", 4.6, X+c0, X+c1, (a, low)), box((X+c0, rise, low-4.6), (X+c1, a, low+4.6)), box((X+c0-4.5, rise, low-4.6), (X+c1, a-EAR, A.low_b)), box((X+1, rise, low+1.95), (X+4.5, a-7.8, low+4.4)), cyl("x", B["inner_ring"], X+c0-.3, X+c0+.1, (a, low)))
    # Four screws from the outer side pull the halves together.
    y_back, y_front = y0+2.3, y1+w+1.55
    bolts = [(y_back, A.top_b+3.3), (y_back, A.low_a-3.3), (y_front, -24.), (y_front, -35.)]
    posts = [cyl("x", 2.4, x0, m+3, p) for p in bolts[:2]]
    ribs = [box((x0, y-2.4, z0), (m+3, y+2.4, z1)) for (y, _), z0, z1 in ((bolts[0], A.top_a, bolts[0][1]), (bolts[1], bolts[1][1], A.low_b))]        # each post stands on the end of a servo's room, in both halves
    posts.append(cq.Workplane(obj=box((x0+1.5, y1+w-.6, -38.3), (m+3, y_front+2.4, -20.7))).edges(">Y and |X").fillet(2.3).val())
    # Guards keep fingers out of the open side of both pinions.
    shield = lambda z0, z1, c: ring("z", BEVEL.tip+1.35, BEVEL.tip+.3, z0, z1, c)
    guard_a = shield(-HORN-1.5, -8.6, (0, a)).intersect(box((3, -99, -99), (99, a+4.5, 0)))
    guard_b = shield(low+6.3, low+HORN+1.5, (X, a)).intersect(join(box((X-3, a-99, -99), (99, a, 0)), box((X, a-1, -99), (99, a+4, 0))))
    whole = join(body, spine, round_a, round_b, guard_a, guard_b, ear, foot, inner, bracket, *posts, *ribs)
    cuts = [box((x0, y0, A.low_a-g), (m+.01, y1, A.top_a+g)), box((m-.01, y0, A.low_b-g), (x1, y1, A.top_b+g)),
            cyl("z", 5.7, A.top_a-.1, A.top_a+3, (0, a)), cyl("z", skirt, A.top_a+g+1.35, 0, (0, a)).cut(box((-99, d(-EAR)-99, -99), (99, d(-EAR), 99))),
            cyl("z", 5.7, A.low_b-3, A.low_b+.1, (X, a)), cyl("z", skirt, low+HORN-2, A.low_b-g-1.35, (X, a)),
            cyl("y", 2.4, e0+.1, d(NEAR)), cyl("y", B["outer"], e0-1, e0+B["wide"]), cyl("y", B["outer"], d(NEAR-.05-B["wide"]), d(NEAR+1)),
            cyl("x", PIN+.05, X-b1-1, X-b0+1, (a, low)), cyl("x", PIN+.05, X+c0-1, X+c1+1, (a, low)), at(Bay.hexagon(5.7, -9, 0), X-b1+1.85, a, low),
            box((m-2.6, y0-.01, A.low_a-g), (m+2.6, y0+3, A.low_a+6)).intersect(box((-99, -99, -99), (m, 99, 99)))]
    # A pinion's own room has to stay free, also where the housing bulges.
    cuts += [cyl("z", BEVEL.tip+.25, -HORN-.3, -5, (0, a)).intersect(box((-99, d(-EAR), -99), (99, 99, -4.65))), cyl("z", BEVEL.tip+.25, low+5, low+HORN+.3, (X, a)).intersect(box((-99, d(-EAR), low+4.65), (99, 99, 99)))]
    # Lead: a groove behind both servos, half in each shell.
    cuts.append(box((m-2.5, y0-.95, A.low_a+1), (m+2.5, y0+.01, A.top_b-1)))
    # The other end of each spring: through the ear behind the roll pinion, and through the bracket of the elbow.
    r, wire, k = C["mean"]/2, C["wire"]/2, math.radians(C["elbow_leg_deg"])
    hooks = [("y", d(-C["from"]), e0+.6, (0, -r)), ("x", X-C["from"], X+c1-.3, (a+r*math.sin(k), low+r*math.cos(k)))]
    cuts += [cyl(axis, wire+.1, min(p, q)-(axis == "y"), max(p, q)+(axis == "x"), c) for axis, p, q, c in hooks]
    # A nick in the inner ear lets a screwdriver of 3 mm past to the last screw of the elbow ring, with the elbow bent as far as it goes.
    r, k, bend = G["screw_circle"], math.radians(G["ring_at"]["elbow"]), math.radians(BENT)
    y, z = r*math.sin(k), r*math.cos(k)                         # the middle screw of the three, seen from the elbow axis with the arm straight
    cuts.append(cyl("x", 1.7, -99, X-SEAT-CHEEK-.1, (a+y*math.cos(bend)-z*math.sin(bend), low+y*math.sin(bend)+z*math.cos(bend))))
    for y, z in bolts:
        cuts += [cyl("x", .85, m-7, m+1, (y, z)), cyl("x", 1.1, m, 99, (y, z)), cyl("x", 2.05, m+3., 99, (y, z))]
    # keep the ear and the sleeve that the rooms above would cut
    body = whole.cut(*cuts)
    left, right = (body.intersect(box((lo, -99, -99), (hi, 99, 99))) for lo, hi in ((-99, m-.02), (m+.02, 99)))
    add("upper arm inner half", "upper", largest(left), colour="shell", module="arm frame", note="Holds the shoulder roll servo and hangs in the shoulder yoke. Both servos of the upper arm lose their four ears, cut off flush with the case")
    add("upper arm outer half", "upper", largest(right), colour="shell", module="arm frame", note="Holds the elbow servo. Four screws clamp both servos between the halves")
    add("upper arm screws", "upper", cq.Compound.makeCompound([join(cyl("x", .85, m-6.8, m+3, p), cyl("x", 1.9, m+3, m+4.3, p)) for p in bolts]), "supplier", "metal", density=STEEL, module="arm frame", note="4 x M2 x 10 self-tapping")
    add("shoulder roll servo", "upper", A.roll(bare(A.A)), "supplier", "servo", module="servos", note=A.A.name, servo="shoulder_roll")
    add("elbow servo", "upper", A.bend(bare(A.E)), "supplier", "servo", module="servos", note=A.E.name, servo="elbow")
    bearings = [ball_bearing("y", e0, B, (0, 0)), ball_bearing("y", d(NEAR-B["wide"]), B, (0, 0))]
    add("shoulder bearings", "upper", cq.Compound.makeCompound(bearings), "supplier", "gear", mass=2*B["mass_g"], module="arm frame", note="2 ball bearings MR63ZZ, 3 x 6 x 2.5 mm")
    add("shoulder spacer", "upper", ring("y", 2., 1.6, e0+B["wide"], d(NEAR-B["wide"])), "supplier", "gear", density=8.5, module="arm frame", note=f"Brass tube 4 x 3.2 mm, {d(NEAR-B['wide'])-e0-B['wide']:.1f} mm long, between the inner rings")
    # Springs that keep the teeth of both gears on one side.
    legs = [cyl(axis, wire, min(p, q), max(p, q), c) for axis, p, q, c in hooks]
    coils = [at_shoulder(coil(-G["ring_at"]["shoulder"], False), a), at(at_elbow(coil(G["ring_at"]["elbow"]-C["elbow_leg_deg"], True), 0), X, a, low)]
    for name, c, leg in zip(("shoulder", "elbow"), coils, legs):
        add(f"{name} spring", "upper", cq.Compound.makeCompound([c, leg]), "supplier", "gear", density=STEEL, module="arm frame", note=f"{COIL}. Around the {name}, between the arms of the gears. It keeps their teeth on one side")
    # Axle of the elbow.
    head = X+c1+.5
    axle = join(cyl("x", PIN-.02, head-25, head, (a, low)), cyl("x", 2.85, head, head+1.65, (a, low)), ring("x", 3.4, PIN, X+c1, head, (a, low)), at(Bay.hexagon(5.5, -1.8, 0), X-b1+1.85, a, low))
    add("elbow axle", "upper", axle, "supplier", "metal", density=STEEL, module="arm frame", note="M3 x 25 button head, washer and thin nut")
    for name, link, bay, contact, joint in (("shoulder roll", "rollgear", A.A, 90, "shoulder"), ("elbow", "elbowgear", A.E, 180, "elbow")):
        turned = (lambda s: s) if link == "rollgear" else (lambda s: placed(s, z=(0, 0, -1)))
        horn, screws = horn_set(bay)
        add(f"{name} pinion", link, turned(pinion(phase(contact, joint))), module="arm frame", material="gear", note="Sits on the horn of the servo")
        add(f"{name} horn", link, turned(horn), "supplier", "metal", mass=bay.s["horn"]["mass_g"], module="servos", note=bay.s["horn"]["name"])
        add(f"{name} pinion screws", link, turned(screws), "supplier", "metal", density=STEEL, module="arm frame", note="4 x M2 x 4 headless from behind through the horn, and the servo's own centre screw")


# --- forearm -------------------------------------------------------------------

def forearm(add, A, wrist):
    """The frame of the forearm: a sleeve that turns on the elbow axle, the ring gear on its inner side, and below it the bearings and the servo of the wrist."""
    X, (hx, hy, hz) = A.apart-A.mid, A.hand
    w = lambda s: at(s, hx, hy, hz)                             # from the frame of the hand
    c = W["bearing"]
    inside, plate = X-SEAT, X-SEAT-CHEEK                        # inner side of the ring gear's plate
    end = X+5.2
    low, high = W["cup_top"]+.2, W["cup_top"]+.2+2*c["wide"]     # both bearings
    mx, my = W["motor"]
    face = W["motor_face"]
    e = D["case"]
    m0 = mx-D["shaft"]                                          # the case along x
    m1 = m0+e[1]
    zc = lambda v: v-hz                                         # height in the frame of the hand of a height below the elbow
    deck = (face+.12, high+.8)
    sleeve = join(cyl("x", 4.6, plate, end), cyl("x", 9.6, plate, inside), cyl("x", 4.6, plate, X-NEAR))
    front = box((plate, -.2, hz+deck[0]), (end, 1.5, 0))
    side_in = box((plate, my+hy-2, hz+deck[0]), (inside, 1.5, 0)).intersect(join(box((plate, -9.6, -99), (inside, 9, 9)), extrude([(-9.6, -1), (-9.6, -99), (-99, -99), (-13, hz+deck[1])], "x", plate, inside)))
    side_out = extrude([(-9.6, -5.5), (-6, -1), (1.5, 0), (1.5, hz+deck[0]), (-12, hz+deck[0]), (-12, -7.5)], "x", end-3.4, end-1.4)
    tube = w(cyl("z", c["outer"]+1.4, low-.05, high+.8))
    floor = w(barrel(m0, m1, my, -.1, *deck).intersect(box((-99, -99, 0), (99, 7.2, 99))))
    ears = D["ears"]
    ear_top = face-(e[2]-D["ear_at"]-ears[1])
    posts = [w(box((x0, my-3.6, ear_top+.05), (x1, my+3.6, deck[1]))) for x0, x1 in ((m0-ears[2]-.6, m0-.2), (m1+.2, m1+ears[2]+.2))]
    # Stops for the hand: a tooth on each side of the lug on the cup. It hangs from a web on the tube of the bearings.
    reach = math.radians(W["stop_deg"]+LUG)
    stops = []
    for s in (-1, 1):
        for r0, z0, z1 in ((W["cup"]+.35, W["cup_top"]-2.6, low+.7), (c["outer"]+.2, low+.2, low+3.6)):
            p = [(r*math.sin(s*(reach+t)), r*math.cos(reach+t)) for r, t in ((r0, 0), (W["cup"]+2.6, 0), (W["cup"]+2.6, .45), (r0, .45))]
            stops.append(w(extrude(p, "z", z0, z1)))
    lug = box((X+1., -EAR+.45, -5.2), (X+4.5, -4, 1.6))         # stops the elbow 2 deg behind straight, at a step in the bracket of the upper arm
    body = join(sleeve, front, side_in, side_out, tube, floor, *posts, *stops, lug)
    cuts = [cyl("x", 2.4, plate-1, end+1), cyl("x", B["outer"], plate-1, plate+B["wide"]), cyl("x", B["outer"], end-B["wide"], end+1),
            w(cyl("z", c["outer"], low-1, high)), w(cyl("z", 4.3, high-1, 99)).intersect(box((-99, -99, -99), (99, 99, hz+deck[1]+.01))),
            w(cyl("z", D["boss"][0]+.2, 0, 99, (mx, my))).intersect(box((-99, -99, -99), (99, 99, hz+deck[1]+.01))),
            w(box((m0-.12, my-e[0]/2-.12, 0), (m1+.12, my+e[0]/2+.12, face+.12))),
            w(cyl("z", ROTOR.tip+.3, high+.8, 40)).intersect(box((-99, -99, hz+high+.8), (99, 99, -4.65))), w(cyl("z", MOTOR.tip+.3, high+.8, 40, (mx, my))).intersect(box((-99, -99, hz+high+.8), (99, 99, -4.65)))]
    seat = lambda s: at_elbow(s, X)
    screws, holes = ring_screws()
    cuts += [seat(h) for h in holes]
    cuts.append(ring("x", C["mean"]/2+C["wire"]/2+.4, 4.6, X-C["to"]-.5, X+9))        # the spring slides onto the sleeve from the outer end
    pegs = [(m0-ears[2]/2, my), (m1+ears[2]/2, my)]
    cuts += [w(cyl("z", .85, ear_top-1, ear_top+5.6, p)) for p in pegs]
    cuts.append(w(cyl("x", .85, m0-ears[2]-3, m0-.1, SHELL_SPOT)))
    lead_ = w(box((7.8, -2.5, 9), (10.6, 2.5, 27.2)))            # way of the leads through the deck, past the gears
    frame = largest(body.cut(*cuts, lead_))
    add("forearm frame", "forearm", frame, module="arm frame", note="Turns on the elbow axle and carries the ring gear, the bearings of the wrist and its servo")
    add("elbow ring gear", "forearm", seat(ring_gear()), module="arm frame", material="gear", note="The same part as in the shoulder. The pinion of the elbow servo turns it, and the forearm with it")
    add("elbow spring hook", "forearm", seat(hook()), "provisional", "gear", density=STEEL, module="arm frame", note="End of the elbow spring, in the notch of the ring gear")
    add("elbow ring screws", "forearm", cq.Compound.makeCompound([seat(s) for s in screws]), "supplier", "metal", density=STEEL, module="arm frame", note="3 x M2 x 4 countersunk")
    add("elbow bearings", "forearm", cq.Compound.makeCompound([ball_bearing("x", plate, B), ball_bearing("x", end-B["wide"], B)]), "supplier", "gear", mass=2*B["mass_g"], module="arm frame", note="2 ball bearings MR63ZZ, 3 x 6 x 2.5 mm")
    add("elbow spacer", "forearm", ring("x", 2., 1.6, plate+B["wide"], end-B["wide"]), "supplier", "gear", density=8.5, module="arm frame", note=f"Brass tube 4 x 3.2 mm, {end-plate-2*B['wide']:.1f} mm long, between the inner rings")
    add("wrist bearings", "forearm", cq.Compound.makeCompound([w(ball_bearing("z", low+k*c["wide"], c)) for k in range(2)]), "supplier", "gear", mass=2*c["mass_g"], module="arm frame", note="2 ball bearings MR106ZZ, 6 x 10 x 3 mm")
    if wrist:
        add("wrist servo", "forearm", w(motor()), "supplier", "servo", mass=D["mass_g"], module="servos", note="Feetech FS0307, the same as in the moving hand")
        add("wrist servo screws", "forearm", cq.Compound.makeCompound([w(join(cyl("z", .85, ear_top-ears[1]-.05, ear_top+5, p), cyl("z", 1.7, ear_top-ears[1]-1.35, ear_top-ears[1]-.05, p))) for p in pegs]), "supplier", "metal", density=STEEL, module="arm frame", note="2 x M2 x 6 self-tapping")
    else:
        lock(add, w)
    cover(add, w, m0, m1, my, hy, hz)


LUG, LUG_OUT = 9., 1.15                                         # half the width in deg of the lug on the cup, and how far it stands out in mm. The lead of the hand passes just outside


def motor():
    """The wrist servo in the frame of the hand, output up."""
    e, b, s, r = D["case"], D["boss"], D["spline"], D["ears"]
    (mx, my), f = W["motor"], W["motor_face"]
    m0 = mx-D["shaft"]
    ear = f-(e[2]-D["ear_at"])
    case = box((m0, my-e[0]/2, f-e[2]), (m0+e[1], my+e[0]/2, f))
    case = case.cut(extrude([(m0+e[1]-3.5, f+1), (m0+e[1]+.01, f-2.5), (m0+e[1]+.01, f+1)], "y", -99, 99))
    ears = box((m0-r[2], my-r[0]/2, ear), (m0+e[1]+r[2], my+r[0]/2, ear+r[1])).cut(*[cyl("z", 1.05, 0, 40, (x, my)) for x in (m0-r[2]/2, m0+e[1]+r[2]/2)])
    return join(case, ears, cyl("z", b[0], f, f+b[1], (mx, my)), cyl("z", s[0], f, f+b[1]+s[1], (mx, my))).cut(cyl("z", .7, f-1, 99, (mx, my)))


SHELL_SPOT = (W["motor"][1]+2.7, 18.6)                          # y and z of the screw that holds the forearm shell
PLUG_R = 10.3                                                   # nothing that turns with the hand above it reaches further out


def barrel(m0, m1, my, g, z0, z1):
    """The outline of the forearm around the wrist servo and the plug that swings past it, g mm bigger all around."""
    r, e = PLUG_R, D["ears"][2]
    lo, hi, back = m0-e-.75, m1+e+.35, my-D["case"][0]/2-.12
    rear = cq.Workplane(obj=box((lo-g, back-g, z0), (hi+g, -2, z1))).edges("|Z").edges("<Y").fillet(1.2+g).val()
    k = math.radians(38)
    belt = extrude([(lo-g, -2.3), (hi+g, -2.3), ((r+g)*math.cos(k), (r+g)*math.sin(k)), (-(r+g)*math.cos(k), (r+g)*math.sin(k))], "z", z0, z1)
    return join(cyl("z", r+g, z0, z1), rear, belt)


def cover(add, w, m0, m1, my, hy, hz):
    """White shell of the forearm. It slides on from below before the hand, and one screw holds it."""
    t = 1.
    lo = m0-D["ears"][2]-.75
    tube = lambda g, z0, z1: barrel(m0, m1, my, g, z0, z1)
    z0, z1 = .5, W["motor_face"]+1.4
    shell = tube(t, z0, z1).cut(tube(0, z0-1, z1+1))
    shell = shell.cut(extrude([(12.5, 16.2), (99, 16.2), (99, 99), (1., 99), (1., 21.5)], "x", -99, 99), cyl("x", I["driver_hole"], -40, 0, (0, I["screw_z"])))
    x = lo+.1
    spot = SHELL_SPOT
    top = lo-t+.15
    screw = join(cyl("x", .85, top+1., top+5., spot), cyl("x", 1.9, top-.1, top+1., spot))
    shell = shell.cut(cyl("x", 1.1, -99, x+3, spot), cyl("x", 2.05, -99, top+1., spot))
    add("forearm shell", "forearm", largest(w(shell)), colour="shell", module="arm shells", material="shell", note="Slides on from below before the hand, one M2 x 4 screw. The hole on the palm side is for the screw of the hand")
    add("forearm shell screw", "forearm", w(screw), "supplier", "metal", density=STEEL, module="arm shells", note="M2 x 4 self-tapping")


# --- wrist ---------------------------------------------------------------------

def rotor(add):
    """The part that turns: the square socket that every hand plugs into, on a short shaft in two ball bearings, with a gear clamped on top."""
    c, top, r = W["bearing"], W["cup_top"], W["cup"]
    low, high = top+.2, top+.2+2*c["wide"]
    s = I["socket"]/2
    stub = join(cyl("z", c["bore"]-.01, top, high), cyl("z", 2.5, high-.1, W["gear_high"]-1.7).intersect(box((-1.9, -9, 0), (1.9, 9, 99))))
    lug = extrude([(q*math.sin(k), q*math.cos(k)) for q, k in ((r-.5, -math.radians(LUG)), (r+LUG_OUT, -math.radians(LUG)), (r+LUG_OUT, math.radians(LUG)), (r-.5, math.radians(LUG)))], "z", top-2.4, top)
    body = join(cyl("z", r, 0, top), cyl("z", c["inner_ring"], top-.1, low), stub, lug)
    deep = I["socket_deep"]
    body = body.cut(box((-s, -s, -1), (s, s, deep)), cyl("z", 1.1, 0, 99), cq.Solid.makeCone(2.05, 1.1, 1.25, kit.V(0, 0, deep-.01), kit.V(0, 0, 1)), cyl("x", 1.1, -20, 0, (0, I["screw_z"])), cyl("x", 2.05, -20, W["screw_sunk"]-I["socket_block"], (0, I["screw_z"])))
    add("wrist rotor", "hand", kit.solid(body), colour="dark", module="arm frame", note="The hand plugs into its square socket. The lug on its rim meets the stops of the forearm")
    contact = math.degrees(math.atan2(-W["motor"][1], -W["motor"][0]))
    gear = join(ROTOR.solid(W["gear_low"], W["gear_high"], phase=(contact+180)*W["teeth"][1]/360+.5), cyl("z", 3.7, high+.02, W["gear_low"]+.1))
    gear = gear.cut(cyl("z", 2.55, 0, W["gear_high"]-1.6).intersect(box((-1.95, -9, 0), (1.95, 9, 99))), cyl("z", 1.1, 0, 99), placed(Bay.hexagon(4.2, 0, 9), (0, 0, W["gear_high"]-1.6), x=(0, 0, 1), z=(1, 0, 0)))
    add("wrist gear", "hand", kit.solid(gear), colour="dark", module="arm frame", material="gear", note="12 teeth, module 0.75. Two flats turn the shaft, one screw clamps gear, bearings and socket together")
    nut = placed(Bay.hexagon(4., 0, 1.6), (0, 0, W["gear_high"]-1.6), x=(0, 0, 1), z=(1, 0, 0))
    screw = join(cyl("z", .98, deep+.05, deep+14), cq.Solid.makeCone(1.9, 1., 1.15, kit.V(0, 0, deep+.05), kit.V(0, 0, 1)), nut)
    add("wrist screw", "hand", screw, "supplier", "metal", density=STEEL, module="arm frame", note="M2 x 14 countersunk, from inside the socket, and an M2 nut")


def sunk_screw():
    """The screw of the hand, M2 x 8 as ever. Its head sits in the socket's wall, because the wrist servo stands where it would come around."""
    x, z = W["screw_sunk"]-I["socket_block"], I["screw_z"]
    return join(cyl("x", .85, x-.1, x+7.2, (0, z)), cq.Solid.makeCone(.85, .3, .6, kit.V(x+7.2, 0, z), kit.V(1, 0, 0)), cyl("x", 1.9, x-1.4, x, (0, z)))


def motor_gear(add):
    """The gear on the wrist servo, in its own frame: origin on the shaft at the height of the hand's frame. The supplied horn sits in a bed in it."""
    f = W["motor_face"]+D["boss"][1]
    hub, arm = D["horn_hub"], D["horn_arm"]
    horn0, arms = f+.05, f+hub[1]
    top = arms+arm[1]
    trim = D["horn_trim"]
    horn = join(cyl("z", hub[0], horn0, top), box((-trim, -arm[0]/2, arms), (trim, arm[0]/2, top)).intersect(cyl("z", trim, arms, top))).cut(cyl("z", D["spline"][0], 0, f+D["spline"][1]), cyl("z", .8, 0, 99))
    add("wrist horn", "wristgear", horn, "supplier", "metal", mass=.15, module="servos", note="Horn that comes with the servo, its arms cut to 3.2 mm")
    contact = math.degrees(math.atan2(-W["motor"][1], -W["motor"][0]))
    end = top+1.2
    gear = MOTOR.solid(W["gear_low"], end, phase=contact*W["teeth"][0]/360)
    bed = join(cyl("z", hub[0]+.15, 0, top+.2), box((-9, -arm[0]/2-.12, 0), (9, arm[0]/2+.12, top+.05)).intersect(cyl("z", trim+.12, 0, 99)))
    add("wrist servo gear", "wristgear", kit.solid(gear.cut(bed, cyl("z", .85, 0, 99))), colour="dark", module="arm frame", material="gear", note="18 teeth, module 0.75, screwed to the horn")
    add("wrist horn screw", "wristgear", join(cyl("z", .7, end-5, end), cyl("z", 1.5, end, end+1)), "supplier", "metal", density=STEEL, module="arm frame", note="1 x M1.4 x 5, or the servo's own horn screw if it is long enough")


def lock(add, w):
    """What takes the place of the wrist servo in an arm whose hand is turned by the fingers of a person. A springy tooth rests in the gear of the wrist, so the hand clicks from one tooth to the next and stays there."""
    (mx, my), f, e, r = W["motor"], W["motor_face"], D["case"], D["ears"]
    m0, ear = mx-D["shaft"], f-(e[2]-D["ear_at"])
    pegs = [(m0-r[2]/2, my), (m0+e[1]+r[2]/2, my)]
    top = W["gear_low"]
    block = join(box((m0, my-e[0]/2, ear), (m0+e[1], my+e[0]/2, f)), box((m0-r[2], my-r[0]/2, ear), (m0+e[1]+r[2], my+r[0]/2, ear+r[1])), cyl("z", D["boss"][0], f, top, (mx, my)))
    block = block.cut(box((mx+3.6, my-e[0]/2+1.6, ear-1), (m0+e[1]-1.6, my+e[0]/2-1.6, f-1.4)),
                      *[cyl("z", 1.05, 0, 40, p) for p in pegs], cyl("z", .85, top-8, 99, (mx, my)), box((mx-.75, my-9, top-1.2), (mx+.75, my-1.4, top+.1)))
    add("wrist block", "forearm", w(kit.solid(block)), module="arm frame", note="Fills the place of the wrist servo in an arm that has none")
    # One blunt tooth, because the tip of a real one would be a single line of the printer. It hangs on a spring that runs half around the screw.
    way = math.degrees(math.atan2(-my, -mx))
    tooth = extrude([(MOTOR.root-.5, -1.1), (MOTOR.root-.06, -.98), (MOTOR.tip-.55, -.43), (MOTOR.tip-.55, .43), (MOTOR.root-.06, .98), (MOTOR.root-.5, 1.1)], "z", top, W["gear_high"])
    arc = ring("z", 5.45, 4.55, top, W["gear_high"]).cut(extrude([(0, 0), (99, -20), (99, -99), (-99, -99), (-99, 0), (-5, .01)], "z", 0, 99))
    base = join(cyl("z", 2.9, top, W["gear_high"]), box((-5.45, -.9, top), (0, .9, W["gear_high"])), box((4.55, -1.0, top), (MOTOR.root, 1.2, W["gear_high"])))
    key = box((-.65, -2.9, top-1.1), (.65, -1.5, top+.1)).rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), -way)
    pawl = join(base, arc, tooth, key).cut(cyl("z", 1.1, 0, 99)).rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), way).moved(cq.Location(kit.V(mx, my, 0)))
    add("wrist pawl", "forearm", w(kit.solid(pawl)), module="arm frame", material="gear", note=f"Clicks every {CLICK:g} deg. Turn the hand to where it should stay")
    screw = lambda x, y, z, long, up: join(cyl("z", .85, *sorted((z, z+up*long)), (x, y)), cyl("z", 1.7, *sorted((z, z-up*1.3)), (x, y)))
    add("wrist block screws", "forearm", cq.Compound.makeCompound([*[w(screw(*p, ear-.05, 5, 1)) for p in pegs], w(screw(mx, my, W["gear_high"]+.05, 8, -1))]), "supplier", "metal", density=STEEL, module="arm frame", note="3 x M2 x 6 self-tapping")


# --- the lead of a moving hand ----------------------------------------------------

LOOP = dict(r=8.75, low=3.1, bend=3.25, fixed=0., leaves=110., most=204.)         # mm and deg around the wrist, seen from above: see lead()


def lead(turned=0.):
    """The way of the hand's lead past the turning wrist, as points in the frame of a hand that is not turned: a U that rolls along the inside of the forearm.

    One end sits on the hand and goes round with its plug, the other goes up through the deck. The bend in between moves half as far as the hand,
    so nothing is pulled or twisted, and the bend has the same radius all the time. most is where the bend has to be when the hand is turned in as far as it goes."""
    r, z0, R = LOOP["r"], LOOP["low"], LOOP["bend"]
    here = LOOP["leaves"]-turned
    far = LOOP["leaves"]+W["stop_deg"]                          # where the plug lets the lead go when it is furthest away
    bend = (LOOP["most"]*2-LOOP["fixed"]-far+LOOP["fixed"]+here)/2
    on = lambda deg, z: (r*math.cos(math.radians(deg)), r*math.sin(math.radians(deg)), z)
    steps = lambda a, b, n: [a+(b-a)*k/n for k in range(n+1)]
    low = [on(v, z0) for v in steps(here, bend, 12)]
    turn = [on(bend+math.degrees(R*math.sin(math.radians(v))/r), z0+R-R*math.cos(math.radians(v))) for v in steps(0, 180, 12)[1:]]
    quarter = math.degrees(R/r)
    high = [on(v, z0+2*R) for v in steps(bend, LOOP["fixed"]+quarter, 14)[1:]]
    up = [on(LOOP["fixed"]+quarter*(1-math.sin(math.radians(v))), z0+3*R-R*math.cos(math.radians(v))) for v in steps(0, 90, 6)[1:]]
    return low+turn+high+up+[on(LOOP["fixed"], W["motor_face"]+1.2)]


def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def limits():
    return SPEC["limits"]


def hand_lead(add):
    """Plug and lead of a moving hand on this arm. The hand is the same, only its lead takes another way: around the socket to the thumb side, where nothing is in the way of the servo that turns it."""
    add("hand plug", "hand", at(box((-3, -1.45, 0), (3, 1.45, 4.4)), *W["plug"], .9), "supplier", "white", mass=.25, module="hands", note="3-pin plug on the servo's shortened lead, JST-SH class")
    pts = lead()
    path = cq.Wire.assembleEdges([cq.Edge.makeSpline([kit.V(*p) for p in pts])])
    thin = cq.Workplane(cq.Plane(pts[0], normal=tuple(b-a for a, b in zip(pts[0], pts[1])))).circle(.75).sweep(cq.Workplane(obj=path)).val()
    add("hand lead", "hand", thin, "provisional", "cable", mass=1.3, module="hands", note="30 cm of three thin wires and a plug, from the board in the chest along the arm. Drawn is the loop that rolls when the wrist turns, the rest is an allowance")


MESH = (("shoulder roll pinion", "shoulder ring gear"), ("elbow pinion", "elbow ring gear"), ("wrist gear", "wrist servo gear"), ("wrist gear", "wrist pawl"))
BALLS = {"shoulder bearings": ("shoulder axle", "shoulder yoke"), "elbow bearings": ("elbow axle", "upper arm inner half", "upper arm outer half"), "wrist bearings": ("wrist rotor", "wrist gear")}


def meant(a, b):
    """Two parts of one arm that touch while they move because that is their job: the teeth of a pair of gears, and the inner ring of a ball bearing on what turns with it. They still must not share space."""
    (side, a), (other, b) = (n.split(" ", 1) if " " in n else (n, "") for n in (a, b))
    return side == other and ((a, b) in MESH or (b, a) in MESH or b in BALLS.get(a, ()) or a in BALLS.get(b, ()))


def draw(add, wrist, mitten, horn_x):
    """All parts of one right arm. wrist says whether a servo turns the hand. With mitten the closed hand is drawn too, as for the plain arm."""
    A = Arm(horn_x=horn_x)
    shoulder(add, A)
    upper(add, A)
    forearm(add, A, wrist)
    rotor(add)
    if wrist:
        motor_gear(add)
    if mitten:
        import limbs
        limbs.hand(lambda name, link, shape, *a, **k: add(name, "hand", sunk_screw() if name == "hand screw" else shape, *a, **k), 0.)
