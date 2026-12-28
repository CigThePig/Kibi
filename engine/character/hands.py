"""Hands for Kibi besides the mitten: four shapes without a motor, and one whose fingers a single small servo opens.

Everything is drawn for the right side in the frame of the hand: the origin is the lower end of the socket in the forearm, x points to the back of
the hand, y to the thumb and z up the forearm. Lengths come from design/hands/hands.json, which the force calculation in mechanism.py reads too.
"""
import json
import math
from pathlib import Path

import cadquery as cq

import kit
from kit import at, box, cyl, extrude, join, largest, prism, ring

DATA = Path(__file__).resolve().parents[2]/"design"/"hands"/"hands.json"
SPEC = json.loads(DATA.read_text(encoding="utf-8"))
I, P, F, S, T, K, D, E = (SPEC[k] for k in ("interface", "palm", "finger", "spring", "thumb", "heel", "servo", "spool"))
STEEL = 7.85
PASSIVE = tuple(k for k in SPEC["passive"] if k not in ("note", "back"))
KINDS = tuple(SPEC["kinds"])                                    # what a configuration can ask for on each side

# Layers across a finger, from the side wall of the palm inwards. The wire lies between the wall and the finger, where nothing can push it out.
WALL, WIRE, RUN = P["side"], F["wire_mm"], .1                   # RUN is the room beside the wire
EDGE = P["y"][1]
TONGUE = EDGE-WALL-RUN-WIRE-RUN-.1                              # the inner half of a finger starts here
SPLIT = EDGE-F["width"]                                         # between the index and the other three
SHAFT_Y = -P["y"][1]+P["wall"]                                  # back of the servo case
MOVE = .2                                                       # between printed parts that turn past each other


def hull(a, b, ra, rb, y0, y1, soft=0.):
    """Two circles in the x-z plane with a belt around them, pulled along y. a and b are (x, z)."""
    dx, dz = b[0]-a[0], b[1]-a[1]
    d = math.hypot(dx, dz)
    way, lean = math.atan2(dz, dx), math.acos((ra-rb)/d)
    corners = [(c[0]+r*math.cos(way+s*lean), c[1]+r*math.sin(way+s*lean)) for c, r, s in ((a, ra, 1), (b, rb, 1), (b, rb, -1), (a, ra, -1))]
    s = join(extrude(corners, "y", y0, y1), cyl("y", ra, y0, y1, a), cyl("y", rb, y0, y1, b))
    return cq.Workplane(obj=s).faces("<Y or >Y").edges().fillet(soft).val() if soft else s


def turn(shape, deg, pin=(0., 0.)):
    """Close a finger: turn about a pin along y, so that what points down goes towards the palm side."""
    return shape.rotate(kit.V(pin[0], 0, pin[1]), kit.V(pin[0], 1, pin[1]), deg)


def polar(p, sign=1):
    return p[0]*math.cos(math.radians(p[1])), p[0]*math.sin(math.radians(p[1]))


def spans(digit):
    """Where each finger of the index or of the block lies across the hand, and how much shorter it is than the longest."""
    if digit == "index":
        return [((SPLIT, EDGE), F["tips"][0])]
    lo, hi = P["y"][0], SPLIT-F["gap"]
    w = (hi-lo)/3
    return [((hi-(i+1)*w, hi-i*w), t) for i, t in enumerate(F["tips"][1:])]


def tip_shape(digit, soft=1.):
    """The outer half of a finger as a plain body, with grooves where the block shows three fingers."""
    r = F["radius"][1]
    rows = [hull((0, 0), (0, -F["outer"]+t), r, r, *y, soft) for y, t in spans(digit)]
    return rows


def rod(axis, r, a, b, where):
    return cyl(axis, r, a, b, where)


# --- hands without a motor ---------------------------------------------------

def peg(low):
    """The square peg, the same as that of the mitten, with the pilot for its screw."""
    h, z = I["peg"]/2, I["screw_z"]
    return box((-h, -h, low), (h, h, I["peg_long"])).cut(cyl("x", I["screw_pilot"], -9, 3, (0, z)))


def hand_screw():
    """M2 x 8, with the head against the outside of the socket."""
    z, x = I["screw_z"], -I["socket_block"]
    return join(cyl("x", .85, x-.1, x+8, (0, z)), cyl("x", 1.9, x-1.4, x, (0, z)))


def palm_block(x1, soft=2.5, back=None):
    """Outside of the palm: a narrow neck that stands inside the forearm shell and the palm below it."""
    (x0, x2), (y0, y1) = P["x"], P["y"]
    x2 = back or x2
    body = cq.Workplane(obj=box((x0, y0, P["low"]), (x2, y1, P["neck_z"]))).edges("|Z").fillet(soft).edges("<Z").fillet(.8).edges(">Z").fillet(.8).val()
    neck = cq.Workplane(obj=box((x0, -P["neck_y"], P["neck_z"]-1), (x2, P["neck_y"], P["top"]))).edges("|Z").fillet(min(soft, 1.5)).val()
    return join(body, neck).intersect(box((-99, -99, -99), (x1, 99, 99)))


def thumb_shape(tilt=0., inward=0., wide=None):
    """A thumb that leans tilt deg away from the hand and inward deg towards the palm."""
    x, y, z = T["hinge"]
    r = T["radius"]
    t = cq.Solid.revolve(cq.Wire.assembleEdges([cq.Edge.makeLine(kit.V(0, 0, 3), kit.V(0, 0, -T["long"]-r*.95)), cq.Edge.makeSpline([kit.V(0, 0, -T["long"]-r*.95), kit.V(r*.72, 0, -T["long"]-r*.55), kit.V(r*.98, 0, -T["long"]+.8)]),
                                                cq.Edge.makeLine(kit.V(r*.98, 0, -T["long"]+.8), kit.V(r*1.08, 0, 0)), cq.Edge.makeSpline([kit.V(r*1.08, 0, 0), kit.V(r*.8, 0, 2.2), kit.V(0, 0, 3)])]), [], 360, kit.V(0, 0, 0), kit.V(0, 0, 1))
    return t.rotate(kit.V(0, 0, 0), kit.V(1, 0, 0), tilt).rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), inward).moved(cq.Location(kit.V(x, y, z)))


def passive(add, name):
    """A hand that keeps one shape, printed in one piece and hollow. Its fingers have the size and the joints of those that move."""
    c, k = SPEC["passive"][name], F["knuckle"]
    back = SPEC["passive"]["back"]
    whole = palm_block(99, back=back)
    low = P["low"]
    hollow = cq.Workplane(obj=box((P["x"][0]+1.6, P["y"][0]+1.7, low+2.5), (back-1.6, P["y"][1]-1.7, -7.4))).edges("|Z").fillet(1.6).val()
    pieces, cuts = [], []
    for digit in ("index", "group"):
        a, b = c[digit]
        for (y0, y1), t in spans(digit):
            y0, y1 = y0+(.15 if y0 > P["y"][0] else 0), y1-(.15 if y1 < EDGE else 0)
            first = turn(hull((0, 0), (0, -F["inner"]), F["radius"][0], F["radius"][1], y0, y1, .8), a)
            last = turn(at(turn(hull((0, 0), (0, -F["outer"]+t), F["radius"][1], F["radius"][1], y0, y1, 1.), b), 0, 0, -F["inner"]), a)
            pieces += [at(first, k[0], 0, k[1]), at(last, k[0], 0, k[1])]
        y0, y1 = (SPLIT, EDGE) if digit == "index" else (P["y"][0], SPLIT-F["gap"])
        pieces.append(box((k[0]-2.2, y0+.6, k[1]), (k[0]+2.2, y1-.6, low+1)))          # keeps the fingers on the palm
    thumb = thumb_shape(*c["thumb"])
    body = whole.fuse(peg(P["top"]-2), thumb, *pieces).cut(hollow)
    if c.get("heel"):
        body = body.cut(*heel_seat())
        heel(add)
    add("hand", "forearm", largest(body), colour="shell", module="hands", material="shell", note=f"{name.capitalize()} hand in one piece with a square peg. One screw through the forearm holds it.")
    add("hand screw", "forearm", hand_screw(), "supplier", "metal", density=STEEL, module="hands", note="M2 x 8 self-tapping")


# --- the soft skin of the palm ------------------------------------------------

HEEL_SCREW, HEEL_PEG = (-2.05, K["at"][1]), (-10.4, K["at"][1]-3.4)       # (y, z)


def heel_seat():
    """What the skin needs in the palm: a pilot for its screw and a hole for the peg that stops it from turning."""
    x = P["x"][0]
    return [cyl("x", .85, x-1, x+4.9, HEEL_SCREW), cyl("x", 1.1, x-1, x+2.6, HEEL_PEG)]


def heel(add):
    """Soft skin on the palm with the ball of the thumb. Fingers push a rod against it. Worn skins come off with one screw."""
    x = P["x"][0]
    (hx, hz), r = K["at"], K["radius"]
    y0, y1 = P["y"][0]+1.5, P["y"][1]-1.5
    round_ = lambda c: cq.Workplane(obj=c).edges("%CIRCLE").fillet(1.8).val()
    ball = join(round_(cyl("y", r, y0, y1, (hx, hz))), round_(cyl("y", r-.4, y0, y1, (x-.6, hz-.6))))
    skin = cq.Workplane(obj=box((x-P["skin"], y0, P["low"]+.6), (x, y1, P["neck_z"]-.3))).edges("|X").fillet(1.8).val()
    body = join(ball.intersect(box((-99, -99, -99), (x, 99, P["neck_z"]-.3))), skin, cyl("x", 1.05, x-.1, x+2.3, HEEL_PEG))
    y, z = HEEL_SCREW
    body = body.cut(cyl("x", 1.15, x-20, x+1, (y, z)), cyl("x", 2.1, x-20, x-1.4, (y, z)))
    add("palm skin", "forearm", largest(body), colour="dark", module="hands", material="soft", note="TPU 95A. Ball of the thumb and palm in one piece. One M2 x 6 screw deep inside holds it")
    add("palm skin screw", "forearm", join(cyl("x", .85, x-1.4, x+4.6, (y, z)), cyl("x", 1.9, x-2.7, x-1.4, (y, z))), "supplier", "metal", density=STEEL, module="hands", note="M2 x 6 self-tapping")


# --- the hand with one servo -------------------------------------------------

def one(add):
    """Springs close every finger and one servo pulls them open, so the grip never gets stronger than the springs."""
    k, (sx, sz) = F["knuckle"], E["axis"]
    c = D["case"]
    front, top, low = SHAFT_Y+c[1], sz-D["shaft"]+c[2], sz-D["shaft"]
    pin = F["pin_mm"]/2
    x_in, x_cover = P["x"][0]+P["wall"], P["x"][1]-P["back"]

    # Palm: solid behind the springs, with a bed for the servo and room for the spool in front of it.
    outside = palm_block(x_cover)
    lugs = []
    for y0, y1 in ((P["y"][0], P["y"][0]+WALL), (EDGE-WALL, EDGE)):
        end = polar(F["wire_palm"])
        lugs += [hull((0, 0), end, 2.5, 1.6, y0, y1), box((-3.4, y0, 0), (3.6, y1, P["low"]-k[1]+1.5)), box((0, y0, -.8), (x_cover-k[0], y1, P["low"]-k[1]+1.5))]       # the last one hides the servo's ear from the side
    lugs = [at(s, k[0], 0, k[1]) for s in lugs]
    body = join(outside, *lugs, peg(P["top"]-2))
    bar_top, back = E["eye"]["index"][2], min(e[0] for e in E["eye"].values())-1.75
    bar_low = bar_top-1.4
    room = [box((sx-c[0]/2-.12, SHAFT_Y-.1, low-.12), (99, front+.1, top+.12)),                             # servo case
            box((sx-D["ears"][0]/2-.15, SHAFT_Y+D["ear_at"]-.12, low-D["ears"][2]-.3), (99, SHAFT_Y+D["ear_at"]+D["ears"][1]+.12, top+D["ears"][2]+.2)),
            box((x_in, front, bar_top), (99, EDGE-P["side"], P["neck_z"]+.3)),                                # spool, strings and lever of the thumb
            box((k[0]+3.75, P["y"][0]+WALL, -99), (99, SHAFT_Y+D["ear_at"]+2, low-.12))]
    # Below the servo the palm ends in a bar with the eyes for the pull strings.
    under = [cyl("y", F["radius"][0]+.3, P["y"][0]+WALL, EDGE-WALL, k), box((-99, P["y"][0]+WALL, -99), (back, EDGE-WALL, bar_top+1e-3)).intersect(box((-99, -99, -99), (99, 99, P["low"]+1.1)))]
    springs = []
    for name, y in spring_rows():
        springs.append(cyl("z", 1.65, -99, S["rod_z"]+1., (S["axis_x"], y)))
    hx, hy, hz = T["hinge"]
    ears = [hull_x((hy, hz), (EDGE-1.2, hz), 2.3, 2.9, x0, x1) for x0, x1 in THUMB_EARS]
    notch = box((THUMB_EARS[0][1], EDGE-WALL-.1, hz-T["radius"]-3.2), (THUMB_EARS[1][0], 99, hz+T["radius"]+.7))
    block = box((back+2.4, 7., -30.2), (x_cover, 11.6, bar_low+.1))            # takes the lower screw of the cover
    body = join(body, *ears, block, *stop())
    drills = [cyl("y", pin, -99, 99, k), cyl("y", pin, -P["neck_y"]-.1, P["neck_y"]+.1, (S["axis_x"], S["rod_z"])), cyl("x", pin, THUMB_EARS[0][0]+.8, 99, (hy, hz)),
              cyl("y", WIRE/2+.05, -99, 99, tuple(a+b for a, b in zip(k, polar(F["wire_palm"])))),
              *[cyl("z", 1., bar_low-1, bar_top+1, e[:2]) for e in E["eye"].values()], *[cyl("x", .85, x_cover-5.4, 99, q) for q in COVER_SCREWS],
              box((sx-1.5, SHAFT_Y, top-.1), (99, -7.2, top+1.5)), box((sx-1.5, -99, top), (99, -7.2, 1))]          # the lead lies in a groove that the cover closes
    body = body.cut(*room, *under, *springs, notch, *drills, *heel_seat())
    add("hand palm", "forearm", largest(body), colour="shell", module="hands", material="shell", note="Bed for the servo, channels for the springs and the square peg. Print it standing on its peg's end or flat on the palm side")

    # Back of the hand. It reaches down over the knuckles, where the servo's lower ear would show.
    plate = cq.Workplane(obj=box((x_cover, *P["y"][:1], -30.4), (P["x"][1], EDGE, P["neck_z"]))).edges("|X").fillet(2.2).edges(">X").fillet(1.).val()
    cover = join(palm_block(99).intersect(box((x_cover, -99, P["neck_z"]-3), (99, 99, 99))), plate)
    cover = cover.cut(cyl("y", RIM+.3, front+.2, EDGE-WALL, (sx, sz)))
    cover = cover.cut(*[cyl("x", 1.1, 0, 99, q) for q in COVER_SCREWS], *[cyl("x", 2.05, P["x"][1]-.8, 99, q) for q in COVER_SCREWS])
    add("hand back", "forearm", largest(cover), colour="shell", module="hands", material="shell", note="Closes the palm and holds the servo. Two of its three screws hide under the forearm shell")
    add("hand back screws", "forearm", cq.Compound.makeCompound([join(cyl("x", .85, P["x"][1]-6.8, P["x"][1]-.8, q), cyl("x", 1.9, P["x"][1]-.8, P["x"][1]+.5, q)) for q in COVER_SCREWS]), "supplier", "metal", density=STEEL, module="hands", note="3 x M2 x 6 self-tapping")
    heel(add)

    # Bought parts inside.
    add("hand servo", "forearm", servo(), "supplier", "servo", mass=D["mass_g"], module="hands", note="Feetech FS0307, 6 V, pulse signal. One ear stays unused")
    steel = lambda name, link, s, note: add(name, link, s, "supplier", "metal", density=STEEL, module="hands", note=note)
    steel("knuckle pin", "forearm", cyl("y", pin, P["y"][0]+.05, EDGE-.05, k), f"Steel rod {F['pin_mm']} mm, {EDGE-P['y'][0]-.1:.1f} mm long")
    steel("spring rod", "forearm", cyl("y", pin, -P["neck_y"]+.1, P["neck_y"]-.1, (S["axis_x"], S["rod_z"])), f"Steel rod {F['pin_mm']} mm, {2*P['neck_y']-.2:.1f} mm long")
    steel("thumb pin", "forearm", cyl("x", pin, THUMB_EARS[0][0]+.8, THUMB_EARS[1][1]-.1, (hy, hz)), f"Steel rod {F['pin_mm']} mm, {THUMB_EARS[1][1]-THUMB_EARS[0][0]-.9:.1f} mm long")
    rows = [ring("z", 1.5, 1.2, S["rod_z"]-16.1, S["rod_z"]-1.2, (S["axis_x"], y)).cut(cyl("y", pin+.05, -20, 20, (S["axis_x"], S["rod_z"]))) for _, y in spring_rows()]
    add("finger springs", "forearm", cq.Compound.makeCompound(rows), "supplier", "gear", mass=.2*len(rows), module="hands", note=f"{len(rows)} extension springs, 3 mm outside, 0.3 mm wire, 15 mm long, 0.15 N/mm")
    add("string eyes", "forearm", cq.Compound.makeCompound([ring("z", 1., .5, bar_low, bar_top, e[:2]) for e in E["eye"].values()]), "supplier", "white", density=2.2, module="hands", note="PTFE tube 1 x 2 mm, 2 pieces of 1.4 mm")
    add("hand screw", "forearm", hand_screw(), "supplier", "metal", density=STEEL, module="hands", note="M2 x 8 self-tapping")
    add("hand plug", "forearm", at(box((-2.2, -1.5, 0), (2.2, 1.5, 6)), sx+.2, -9., 1.2), "supplier", "white", mass=.25, module="hands", note="3-pin plug on the servo's shortened lead, JST-SH class")
    add("hand lead", "forearm", box((-3, -9.6, 14), (3, -7.4, 26)), "provisional", "cable", mass=1.3, module="hands", note="30 cm of three thin wires and a plug, from the board in the chest along the arm. An allowance, not a drawing")
    spool(add, front)
    for digit in ("index", "group"):
        finger(add, digit, pin)
    thumb(add, pin)


THUMB_EARS = ((T["hinge"][0]-4.2, T["hinge"][0]-2.6), (T["hinge"][0]+2.6, T["hinge"][0]+4.2))       # along x, on both sides of the thumb
COVER_SCREWS = ((-4.6, -3.), (8.2, -3.), (9.3, -28.4))                        # (y, z)
DRUM_R = E["drum"]+.45
RIM = E["crank"]+1.                                            # radius of the hub, whose edge passes close to the string eyes
SPOOL_Y = SHAFT_Y+D["case"][1]+D["boss"][1]+.25                 # the spool starts here, in front of the servo's boss


def spring_rows():
    return list(S["y"].items())


def hull_x(a, b, ra, rb, x0, x1):
    """hull() for circles in the y-z plane, pulled along x."""
    d = b[0]-a[0]
    lean = math.acos((ra-rb)/abs(d))
    way = 0 if d > 0 else math.pi
    pts = [(c[0]+r*math.cos(way+s*lean), c[1]+r*math.sin(way+s*lean)) for c, r, s in ((a, ra, 1), (b, rb, 1), (b, rb, -1), (a, ra, -1))]
    return join(extrude(pts, "x", x0, x1), cyl("x", ra, x0, x1, a), cyl("x", rb, x0, x1, b))


def servo():
    c, (sx, sz) = D["case"], E["axis"]
    low, y = sz-D["shaft"], SHAFT_Y
    case = box((sx-c[0]/2, y, low), (sx+c[0]/2, y+c[1], low+c[2]))
    case = case.cut(extrude([(y+c[1]+1, low+c[2]-3.5), (y+c[1]-2.5, low+c[2]+.01), (y+c[1]+1, low+c[2]+.01)], "x", -20, 20))
    e = D["ears"]
    ears = box((sx-e[0]/2, y+D["ear_at"], low-e[2]), (sx+e[0]/2, y+D["ear_at"]+e[1], low+c[2]+e[2]))
    face = y+c[1]
    b, s = D["boss"], D["spline"]
    lead = box((sx-1.4, y+.95, low+c[2]-.1), (sx+1.4, y+2.15, low+c[2]+1.2))
    return join(case, ears, cyl("y", b[0], face, face+b[1], (sx, sz)), cyl("y", s[0], face, face+b[1]+s[1], (sx, sz)), lead).cut(cyl("y", .7, face-1, 99, (sx, sz)))


def spool(add, front, horn_deg=0.):
    """A hub that is screwed to the servo's horn, and a drum that turns loosely on it. The hub carries the crank for the index and a dog that takes the drum along.

    A horn only fits on its shaft tooth by tooth. horn_deg turns its bed in the hub, so that one of a few hubs puts the crank where it belongs."""
    sx, sz = E["axis"]
    c = (sx, sz)
    y0 = SPOOL_Y
    horn0, arms = front+D["boss"][1]+.05, front+D["boss"][1]+D["horn_hub"][1]       # hub of the horn, then its arms
    horn_top = arms+D["horn_arm"][1]
    horn = join(cyl("y", D["horn_hub"][0], horn0, horn_top, c), box((sx-D["horn_trim"], arms, sz-D["horn_arm"][0]/2), (sx+D["horn_trim"], horn_top, sz+D["horn_arm"][0]/2)).intersect(cyl("y", D["horn_trim"], arms, horn_top, c)))
    horn = horn.cut(cyl("y", D["spline"][0], front, front+D["boss"][1]+D["spline"][1], c), cyl("y", .8, front, 99, c))
    add("spool horn", "spool", local(horn, "spool"), "supplier", "metal", mass=.15, module="hands", note="Horn that comes with the servo, its arms cut to 3.2 mm")
    # y of the drum: a flange, one groove that both strings share because they never reach each other, and a flange with a gap for the dog.
    groove, rim = (y0+.8, y0+1.5), y0+2.35
    flange, top = rim+.15, rim+1.45
    sleeve, hole = E["drum"]-.95, D["horn_hub"][0]+.15
    hub = join(ring("y", sleeve, hole, y0, flange+.1, c), cyl("y", RIM, flange, top, c))
    bed = cyl("y", D["horn_trim"]+.12, y0-1, horn_top+.25, c).intersect(box((-99, arms-.05, sz-D["horn_arm"][0]/2-.12), (99, horn_top+.25, sz+D["horn_arm"][0]/2+.12)))
    hub = hub.cut(bed.rotate(kit.V(sx, 0, sz), kit.V(sx, 1, sz), horn_deg) if horn_deg else bed, cyl("y", hole, y0-1, horn_top+.25, c), cyl("y", 1.1, 0, 99, c),
                  cyl("y", .4, 0, 99, (sx, sz-E["crank"])), cyl("y", .8, flange-1, flange+.5, (sx, sz-E["crank"])))
    hub = join(hub, sector(c, sleeve-.05, DRUM_R, DOG[0], DOG[1], groove[1]+.1, flange+.1))
    add("spool hub", "spool", local(kit.solid(hub), "spool"), colour="dark", module="hands", material="frame", note="Screwed to the horn. The string of the index ends in the hole near its rim")
    add("spool screw", "spool", local(join(cyl("y", .7, horn_top-3.4, top, c), cyl("y", 1.5, top, top+1., c)), "spool"), "supplier", "metal", density=STEEL, module="hands", note="1 x M1.4 x 5, or the servo's own horn screw if it is long enough")
    drum = cyl("y", DRUM_R, y0, rim, c).cut(ring("y", DRUM_R+1, E["drum"], *groove, c), cyl("y", sleeve+.15, y0-1, 99, c))
    drum = drum.cut(sector(c, sleeve, DRUM_R+1, DOG[0]+E["point_deg"]+E["lost_deg"]-3, DOG[1]+1.5, groove[1], rim+1), *[radial(c, sum(groove)/2, a) for a in KNOTS])
    drum = join(drum, sector(c, DRUM_R-.3, DRUM_R+.7, STOP+1, STOP+15, y0, y0+.8).rotate(kit.V(sx, 0, sz), kit.V(sx, 1, sz), -E["lost_deg"]))
    add("spool drum", "drum", local(kit.solid(drum), "drum"), colour="shell", module="hands", material="frame", note="Turns loosely on the hub and stands still while the hand points. Winds the strings of the three fingers and of the thumb")


DOG = (40., 64.)                                                # deg that the dog on the hub takes up when the hand is closed, counted like the angles of sector()
KNOTS = (-22., 192.)                                            # where the strings of the three fingers and of the thumb end on the drum
STOP = 125.                                                     # where the drum rests on the palm while the hand points, counted like the angles of sector()


def stop():
    """A tooth on the palm that the drum's nib comes to when it turns back further than closed."""
    sx, sz = E["axis"]
    a, r = math.radians(STOP), DRUM_R+.1
    x, z = sx+r*math.cos(a), sz+r*math.sin(a)
    y0, y1 = SPOOL_Y-1.3, SPOOL_Y+.75
    return [box((P["x"][0]+P["wall"]-.1, y0, z+1.9), (x+1.3, y1, z+3.3)), extrude([(x, z), (x+1.3, z+.4), (x+1.3, z+3), (x+.6, z+3), (x+.05, z+.9)], "y", y0, y1)]


def sector(c, r0, r1, a0, a1, y0, y1):
    """A piece of a ring around an axis along y, between two angles counted from +x towards +z."""
    pts = [c]+[(c[0]+40*math.cos(math.radians(a)), c[1]+40*math.sin(math.radians(a))) for a in [a0+(a1-a0)*i/4 for i in range(5)]]
    return extrude(pts, "y", y0, y1).intersect(ring("y", r1, r0, y0, y1, c))


def radial(c, y, deg):
    """The small hole through the wall of the drum where a string is knotted."""
    s = cyl("x", .4, 0, 20, (y, 0))
    return s.rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), -deg).moved(cq.Location(kit.V(c[0], 0, c[1])))


ORIGIN = {"spool": (E["axis"][0], 0., E["axis"][1]), "drum": (E["axis"][0], 0., E["axis"][1]), "thumb": tuple(T["hinge"]),
          "index1": (F["knuckle"][0], 0., F["knuckle"][1]), "fingers1": (F["knuckle"][0], 0., F["knuckle"][1]), "index2": (0., 0., -F["inner"]), "fingers2": (0., 0., -F["inner"])}          # of the frames of the links that turn


def local(shape, link):
    """From the frame of the hand to that of a link that turns in it."""
    x, y, z = ORIGIN[link]
    return at(shape, -x, -y, -z)


KNOT_Z = -2.6                                                   # where a pull string goes through the inner half, below the knuckle


def finger(add, digit, pin):
    """The index, or the other three as one block: an inner and an outer half on steel pins, and the wire that makes the outer half follow."""
    word, s = ("index", 1) if digit == "index" else ("fingers", -1)
    nice = "index" if digit == "index" else "fingers"
    side = lambda a, b: tuple(sorted((s*a, s*b)))               # layers count from the outside of the hand for both digits
    far = SPLIT if digit == "index" else -(SPLIT-F["gap"])       # the other end, counted the same way
    inner, r1, r2 = F["inner"], *F["radius"]
    # Inner half.
    y0, y1 = side(TONGUE, far)
    body = hull((0, 0), (0, -inner), r1, r2-.1, y0, y1)
    cheek = 1.2
    y2, y3 = side(far-.1, far+cheek+MOVE)
    cuts = [cyl("y", r2+MOVE+.05, y2, y3, (0, -inner)), box((-9, y2, -inner-9), (9, y3, -inner+1.6)), cyl("y", pin+.1, -99, 99), cyl("y", pin+.1, -99, 99, (0, -inner))]
    y = E["pull_y"][digit]
    a = E["pull_arm"][digit]
    cuts += [ring("y", 9, a, y-.3, y+.3).intersect(box((-1.2, -99, -2.95), (9, 99, 9))), cyl("x", .35, -9, 9, (y, KNOT_Z)), cyl("x", .5, -9, -r1+1.6, (y, KNOT_Z))]     # groove for the pull string, and a hole to its knot
    hook = S["y"][digit]
    cuts += [cyl("x", .4, -9, 9, (hook, S["hook"][1])), cyl("x", .7, r1-1.7, 9, (hook, S["hook"][1])), box((-9, hook-.3, S["hook"][1]), (-2.6, hook+.3, 9))]
    if digit == "group":
        ear = SHAFT_Y+D["ear_at"]
        cuts.append(cyl("y", 4.45, ear-.3, ear+D["ears"][1]+.3))        # the servo's lower ear reaches down to the pin
    link = f"{word}1"
    add(f"{nice} inner half", link, largest(body.cut(*cuts)), colour="shell", module="hands", material="shell", note="Turns on the knuckle pin")
    # Outer half with cheeks around the inner one, and a soft pad.
    rows = tip_shape(digit)
    tip = rows[0].fuse(*rows[1:]) if len(rows) > 1 else rows[0]
    b0, b1 = side(EDGE-WALL, far+cheek)
    slot = join(cyl("y", r2+MOVE, b0, b1), box((-9, b0, -2.1), (9, b1, 9)), box((-9, b0, -r2-.55), (0, b1, 1)))       # the inner half folds down to the palm side
    end = polar(F["wire_tip"])
    c0, c1 = side(EDGE-WALL, far-1)
    tip = tip.cut(slot, box((-9, c0, -r2-.55), (0, c1, 9)).cut(cyl("y", r2, -99, 99)), cyl("y", pin, -99, 99), cyl("y", WIRE/2+.05, -99, 99, end))
    pad_x, pad_top = -r2+1.4, -r2-1.4
    fronts = [box((-9, p0, -F["outer"]+t-1.9), (pad_x, p1, pad_top)) for (p0, p1), t in spans(digit)]
    front = fronts[0].fuse(*fronts[1:]) if len(fronts) > 1 else fronts[0]
    pad = tip.intersect(front)
    pegs = [cyl("x", 1., pad_x-.1, pad_x+2., ((p0+p1)/2, -F["outer"]+.9)) for (p0, p1), _ in spans(digit)]
    holes = [cyl("x", 1., pad_x-.1, pad_x+2.2, ((p0+p1)/2, -F["outer"]+.9)) for (p0, p1), _ in spans(digit)]
    link = f"{word}2"
    add(f"{nice} outer half", link, largest(tip.cut(front, *holes)), colour="shell", module="hands", material="shell", note="Follows the inner half through the wire")
    add(f"{nice} pad", link, kit.solid(join(pad, *pegs)), colour="dark", module="hands", material="soft", note="TPU 95A, pressed in with its pegs")
    y0, y1 = side(EDGE-.05, far+.05)
    add(f"{nice} pin", link, cyl("y", pin, y0, y1), "supplier", "metal", density=STEEL, module="hands", note=f"Steel rod {F['pin_mm']} mm, {y1-y0:.1f} mm long")
    # Wire, in the frame of its end in the palm.
    a, b = polar(F["wire_palm"]), (end[0], end[1]-inner)
    w = WIRE/2
    mid = s*(EDGE-WALL-RUN-w)
    d = (b[0]-a[0], b[1]-a[1])
    out = s*(EDGE-.15)
    long = math.hypot(*d)
    shaft = cyl("z", w, -long, 0).rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), math.degrees(math.atan2(-d[0], -d[1]))).moved(cq.Location(kit.V(0, mid, 0)))
    ends = [cyl("y", w, *sorted((mid, out)), q) for q in ((0, 0), d)]
    balls = [cq.Solid.makeSphere(w, kit.V(q[0], mid, q[1]), angleDegrees1=-90) for q in ((0, 0), d)]
    add(f"{nice} wire", f"{word}wire", join(shaft, *ends, *balls), "supplier", "metal", density=STEEL, module="hands", note=f"Steel wire {WIRE} mm, bent twice, {long:.1f} mm between the bends")


def thumb(add, pin):
    """The thumb with a lever that reaches into the palm. The drum pulls the lever down, which swings the thumb out."""
    x, y, z = T["hinge"]
    wide = THUMB_EARS[1][0]-THUMB_EARS[0][1]-2*MOVE
    r = T["radius"]
    rest = math.radians(T["rest_deg"])
    root = (y+T["aside"], z-3.2)
    a = cq.Solid.makeSphere(r, kit.V(x, *root), angleDegrees1=-90)
    end = (root[0]+(T["long"]-3.2)*math.sin(rest), root[1]-(T["long"]-3.2)*math.cos(rest))
    stem = cyl("z", r, -(T["long"]-3.2), 0).rotate(kit.V(0, 0, 0), kit.V(1, 0, 0), T["rest_deg"]).moved(cq.Location(kit.V(x, *root)))
    ball = cq.Solid.makeSphere(r, kit.V(x, *end), angleDegrees1=-90)
    hub = cyl("x", 2.9, x-wide/2, x+wide/2, (y, z))
    lift = math.radians(T["lever_closed_deg"])
    tip = (y-T["lever"]*math.cos(lift), z+T["lever"]*math.sin(lift))
    lever = hull_x2((y, z), tip, 1.7, 1.15, x-.7, x+.7)
    knee = hull_x2((y, z), root, 2.6, 2.6, x-wide/2+.3, x+wide/2-.3)
    body = join(hub, knee, a, stem, ball, lever)
    cuts = [cyl("x", pin+.1, -99, 99, (y, z)), cyl("x", .4, -99, 99, tip), cyl("x", 1.85, x+wide/2-2.4, 99, (y, z)), box((x+wide/2-2.4, y, z-.3), (99, y+4.5, z+.3))]
    add("thumb", "thumb", local(largest(body.cut(*cuts)), "thumb"), colour="shell", module="hands", material="shell", note="Swings out when the hand opens. Its lever carries the string")
    coil = ring("x", 1.6, 1.25, x+wide/2-2.2, x+wide/2-.1, (y, z))
    add("thumb spring", "thumb", local(coil, "thumb"), "supplier", "gear", mass=.06, module="hands", note="1 torsion spring, 0.3 mm wire, 3.2 mm outside, 4 turns, for a 1.5 mm pin")


def hull_x2(a, b, ra, rb, x0, x1):
    """hull() between two circles anywhere in the y-z plane, pulled along x."""
    d = math.dist(a, b)
    way, lean = math.atan2(b[1]-a[1], b[0]-a[0]), math.acos((ra-rb)/d)
    pts = [(c[0]+r*math.cos(way+s*lean), c[1]+r*math.sin(way+s*lean)) for c, r, s in ((a, ra, 1), (b, rb, 1), (b, rb, -1), (a, ra, -1))]
    return join(extrude(pts, "x", x0, x1), cyl("x", ra, x0, x1, a), cyl("x", rb, x0, x1, b))


def draw(add, kind, L, arm="fork"):
    """One right hand on a forearm of the given layout. The parts of its palm come in the frame of the forearm, those that turn in the frame of their own link.

    On a geared arm the palm hangs on the turning socket, whose frame is that of the hand. The arm has its own shell, and the lead takes a way that lets the hand turn."""
    if arm == "geared":
        import geared
        def own(name, link, shape, *a, **k):
            if name not in ("hand plug", "hand lead"):
                add(name, "hand" if link == "forearm" else link, geared.sunk_screw() if name == "hand screw" else shape, *a, **k)
        one(own) if kind == "one" else passive(own, kind)
        if kind == "one":
            geared.hand_lead(add)
        return
    from limbs import forearm_shell
    b = L.bay["elbow"]
    floor = -b.far-b.j["pocket"]-b.j["wall"]
    socket = floor-L.socket
    if abs(socket+L.fore+I["palm_z"]) > 1e-6:
        raise ValueError("The socket is not where design/hands/hands.json says it is")
    lifted = lambda name, link, shape, *a, **k: add(name, link, at(shape, 0, 0, socket) if link == "forearm" else shape, *a, **k)
    forearm_shell(add, socket, floor, I["driver_hole"])
    if kind == "one":
        one(lifted)
    elif kind in PASSIVE:
        passive(lifted, kind)
    else:
        raise ValueError(f"A hand can be {', '.join(KINDS)}, not {kind}")
