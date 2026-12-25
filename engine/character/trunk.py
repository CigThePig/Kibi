"""Torso and head of the drawn Kibi. The torso frame has its origin on the yaw axis at shoulder height, the head frame at the chin."""
import cadquery as cq
import numpy as np

import kit
from kit import at, box, cyl, extrude, join, largest, loft, mirrored, pill, placed, prism, ring
from limbs import UP, forward, idle, servo_set, shell_screw

WALL = 1.6


def torso(add, L):
    z = lambda h: h-L.shoulder
    P, R, N = L.bay["shoulder_pitch"], L.bay["hip_roll"], L.bay["neck"]
    j = P.j
    # Chest: both shoulder pitch servos back to back in one block, with a stub for the neck on top and feet below.
    out = lambda s: at(s, L.shoulder_gap/2+P.mid)
    lo, w = -P.bottom, P.wide
    top = P.near+j["pocket"]+j["wall"]+3
    rim = L.shoulder_gap/2+P.rim
    deck = z(L.deck)
    block = box((-rim, -w, lo), (rim, w, top))
    stub = cyl("z", 9.4, top-.1, z(L.neck_horn)-3.2)
    flange = box((-21.5, -19.5, deck), (21.5, 14, deck+2.6))
    legs = [box((sorted((s*14.5, s*rim))[0], -w, deck+.1), (sorted((s*14.5, s*rim))[1], w, lo+.1)) for s in (-1, 1)]
    bolts = [(s*18, y) for s in (-1, 1) for y in (-16, 10.5)]
    trays = [(s*19.2, deck+7.6) for s in (-1, 1)]
    chest = join(block, stub, flange, *legs)
    inner = [c for c in P.pocket(open_back=True)]
    cuts = [out(c) for c in inner]+[mirrored(out(c)) for c in inner]+[box((-3, -2.6, lo-1), (3, 2.6, 0))]
    cuts += [cyl("z", 1.4, deck-1, deck+4, q) for q in bolts]
    cuts += [cyl("y", .85, -99, 99, q) for q in trays]+[cyl("y", 1.05, 0, 12, (0, L.neck_screw)), cyl("y", 1.05, -12, 0, (0, L.neck_screw)), cyl("y", .85, -12, 12, (0, top-3.7)), cyl("z", 5, top+1, 99)]
    add("chest frame", "torso", kit.solid(chest.cut(*cuts)), module="torso frame", note="Holds both shoulder pitch servos. Four M2.5 screws tie it to the pelvis, so the whole upper body lifts off.")
    add("chest bolts", "torso", cq.Compound.makeCompound([join(cyl("z", 1.05, deck-5.4, deck+2.6, q), cyl("z", 2.25, deck+2.6, deck+4.2, q)) for q in bolts]), "supplier", "metal", density=7.85, module="torso frame", note="4 x M2.5 x 8 self-tapping")
    for side, move in (("right", lambda s: s), ("left", mirrored)):
        add(f"{side} shoulder pitch servo", "torso", move(out(P.servo())), "supplier", "servo", module="servos", note=P.name, servo=f"{side}_front")
        add(f"{side} shoulder pitch tab screws", "torso", move(out(P.tab_screws())), "supplier", "metal", density=7.85, module="servos", note=f"{len(P.s['holes'])} x M2 x {j['tab_screw']} self-tapping")
    # Neck: a cup that carries the horn of the neck servo and slips over the stub.
    horn = z(L.neck_horn)
    cup = cyl("z", 13.5, top+.3, horn).cut(cyl("z", 9.55, top, horn-3))
    turn = lambda s: placed(s, (0, 0, horn+N.face-N.mid), x=(0, 0, -1), z=(0, 1, 0))
    marks = [(q[1], -q[0]) for q in N.holes()]
    seat = horn-3+j["m2_head"][1]
    cup = cup.cut(cyl("z", j["centre_hole"], 0, 99), *[cyl("z", j["m2_hole"], 0, 99, q) for q in marks], *[cyl("z", 2.05, 0, seat, q) for q in marks],
                  cyl("y", 1.35, -20, 20, (0, L.neck_screw)), *[cyl("y", 2.45, *sorted((s*11.7, s*20)), (0, L.neck_screw)) for s in (-1, 1)])
    add("neck cup", "torso", kit.solid(cup), module="neck", note="Screws onto the horn of the neck servo first. Then two screws hold it on the chest, and undoing those two takes the head off.")
    add("neck horn", "torso", turn(N.horn()), "supplier", "metal", mass=N.s["horn"]["mass_g"], module="servos", note=N.s["horn"]["name"])
    root = horn+N.face-N.deep-N.s["boss"][1]
    rows = [join(cyl("z", .85, seat, seat+j["m2_length"], q), cyl("z", 1.9, seat-1.3, seat, q)) for q in marks]+[join(cyl("z", 1.1, horn, root), cyl("z", 2.2, horn-1.6, horn))]
    add("neck horn screws", "torso", cq.Compound.makeCompound(rows), "supplier", "metal", density=7.85, module="neck", note="4 x M2 x 4 countersunk and the servo's own centre screw")
    add("neck screws", "torso", cq.Compound.makeCompound([join(cyl("y", 1.05, *sorted((s*3.8, s*11.8)), (0, L.neck_screw)), cyl("y", 2.25, *sorted((s*11.8, s*13.4)), (0, L.neck_screw))) for s in (-1, 1)]), "supplier", "metal", density=7.85, module="neck", note="2 x M2.5 x 8 self-tapping")

    # Pelvis: the two hip roll servos with a battery box between them.
    hip = lambda s: at(forward(s, **UP), L.hip_x, L.leg_y, z(L.hip_roll))
    (bx, by, bz), g = L.battery, .3
    y0, y1 = L.leg_y-by/2, L.leg_y+by/2
    b1 = deck-2.5
    b0 = b1-bz-2*g
    inside = L.hip_x-R.wide                                      # inner face of a cradle
    if bx/2+g+1.6 > inside:
        raise ValueError(f"The battery is {bx:.0f} mm wide and there are {2*(inside-1.6-g):.0f} mm between the hip servos")
    shell = box((-bx/2-g-1.6, y0-g, b0-1.6), (bx/2+g+1.6, y1+g+1.6, deck))
    wide = L.hip_x+R.wide
    ya, yb = L.leg_y+R.x(R.back_out), L.leg_y+R.x(R.rim)
    plates = [box((-wide, ya, b1), (wide, yb, deck)), box((-inside-1, ya, b0-1.6), (inside+1, yb, b0+.2))]
    blocks = [box((min(s*(bx/2+g+.1), s*21.6), y-3.4, deck-9), (max(s*(bx/2+g+.1), s*21.6), y+3.4, deck)) for s in (-1, 1) for y in (-16, 10.5)]
    lug = box((-4.5, y0-.2, deck-.1), (4.5, -19.6, deck+6))
    cradles = [hip(R.cradle()), mirrored(hip(R.cradle()))]
    cradles = [c.intersect(box((-99, -99, -999), (99, 99, deck))) for c in cradles]
    pelvis = join(shell, *cradles, *plates, *blocks, lug)
    edges = [extrude([(s*(wide-1), deck+.1), (s*(wide+.1), deck+.1), (s*(wide+.1), deck-2)], "y", -99, 99) for s in (-1, 1)]     # the back shell curves in here
    pocket = [hip(c) for c in R.pocket()]
    cuts = pocket+[mirrored(c) for c in pocket]+[box((-bx/2-g, y0-9, b0), (bx/2+g, y1+g, b1)), box((-9, y1, b0+4), (9, 99, b1-4)).cut(box((-4, -99, -99), (4, 99, 99)))]
    cuts += [cyl("z", 1.05, deck-7.5, deck+1, q) for q in bolts]+[cyl("y", .85, y0-1, -19.8, (0, deck+3.2)), cyl("y", .85, y1, y1+9, (0, (b0+b1)/2))]
    add("pelvis frame", "torso", kit.solid(join(pelvis, cyl("y", 3, y1+g+.1, y1+5.5, (0, (b0+b1)/2))).cut(*cuts, *edges)), module="torso frame", note="Holds both hip roll servos. The battery slides in from the back.")
    add("battery", "torso", at(box((-bx/2, -by/2, 0), (bx/2, by/2, bz)), 0, L.leg_y, b0+.2), "supplier", "battery", mass=L.battery_g, module="battery", note="Space for a 2S pack. Size worked out from its weight at 2.2 g/cm3. No pack is chosen yet.", group="electronics")
    for side, move in (("right", lambda s: s), ("left", mirrored)):
        add(f"{side} hip roll servo", "torso", move(hip(R.servo())), "supplier", "servo", module="servos", note=R.name, servo=f"{side}_hip_roll")
        add(f"{side} hip roll tab screws", "torso", move(hip(R.tab_screws())), "supplier", "metal", density=7.85, module="servos", note=f"{len(R.s['holes'])} x M2 x {j['tab_screw']} self-tapping")
        idle(lambda n, l, s, *a, **k: add(f"{side} {n}", l, move(s), *a, **k), R, "hip roll", "torso", hip, "torso frame")
    electronics(add, L, P, deck, trays)
    if "torso shell" not in L.without:
        leotard(add, L, P, top, deck, (b0+b1)/2, y1+5.5)


def electronics(add, L, P, deck, trays):
    """Boards on two trays, one in front of the shoulder servos and one behind. Hole patterns are not known, so boards are strapped on."""
    h0, h1 = deck+5, deck+35
    for name, s in (("front", 1), ("back", -1)):
        y = s*(P.wide+.1)
        a, b = sorted((y, y+s*1.6))
        plate = box((-21.3, a, h0), (21.3, b, h1)).cut(box((-13.4, -99, h0-1), (13.4, 99, h0+1.4)))
        slots = [box((x-1.2, a-1, h), (x+1.2, b+1, h+5)) for x in (-10, 10) for h in (h0+3, h1-14)]
        holes = [cyl("y", 1.1, a-1, b+1, q) for q in trays]
        add(f"{name} board tray", "torso", kit.solid(plate.cut(*slots, *holes)), module="electronics", note="Two screws. Boards are held by cable ties through the slots.")
        add(f"{name} tray screws", "torso", cq.Compound.makeCompound([join(cyl("y", .85, *sorted((s*(P.wide-4.5), y+s*1.6)), q), cyl("y", 1.9, *sorted((y+s*1.6, y+s*2.9)), q)) for q in trays]), "supplier", "metal", density=7.85, module="electronics", note="2 x M2 x 6 self-tapping")
    f, k = P.wide+1.8, -(P.wide+1.8)
    part = lambda name, lo, hi, mass, note: add(name, "torso", box(lo, hi), "supplier", "board", mass=mass, module="electronics", note=note, group="electronics")
    part("servo bus board", (-17, f, h0+.6), (17, f+8, h0+24.6), 6., "Half-duplex buffer and connectors, 34 x 24 mm as in the 25 cm plan. The ready-made 42 x 33 mm adapter needs a wider tray.")
    part("controller", (-21, k-4.6, h0+6), (-3, k, h0+29.5), 3., "Waveshare ESP32-S3-Zero, 23.5 x 18 mm")
    part("regulator", (0, k-8.8, h0+6), (17.8, k, h0+26.3), 3.3, "6 V regulator the size of a Pololu D30V30F6. Not chosen yet.")
    part("motion sensor", (-12.8, -8.9, deck+2.8), (12.8, 8.9, deck+5.8), 1.7, "LSM6DSOX board, 25.6 x 17.8 mm, flat on the chest frame")
    add("wiring allowance", "torso", box((-8, -7, deck+6.4), (8, 7, deck+9)), "provisional", "cable", mass=18., module="electronics", note="Leads, plugs, switch and fuse. An allowance, not a drawing.")


def leotard(add, L, P, top, deck, low_screw, low_stop):
    """The black body in two halves. They also steady the shoulders: each half carries half of the ring that the shoulder block turns in."""
    z = lambda h: h-L.shoulder
    rows = [(124, 31.5, 24, -25.5, 4), (133, 37.2, 28, -31.8, 5.5), (143, 38, 29.6, -33, 6), (156, 38, 30, -33, 6), (167, 37.5, 30, -32.6, 6), (175, 34, 29.6, -31, 4), (183, 31.9, 29, -29.6, 3), (194, 31.5, 29.6, -28.6, 2.8), (204, 31.7, 28.6, -27.6, 2.8), (210, 31, 25.8, -25, 3), (213.6, 26.6, 21.6, -21, 3), (215.2, 20, 17.6, -17.6, 2.6)]
    outer = loft([(z(h), a, f, b, p) for h, a, f, b, p in rows])
    inner = loft([(z(h)-(1.6 if h > 215 else 0)-(1 if 211 < h < 215 else 0)-(9 if h < 125 else 0), a-WALL, f-WALL, b+WALL, p) for h, a, f, b, p in rows])
    skin = outer.cut(inner)
    collars = [ring("x", 13.4, 10.9, *sorted((s*27.4, s*31.7))) for s in (-1, 1)]
    side, w = L.shoulder_gap/2, P.wide+.4                        # room for the chest frame, the servos and their tabs
    room = [box((-side-x, -w, -P.bottom-.4), (side+x, w, h)) for x, h in ((P.rim+.4, top+.4), (P.s["tab_z"][1]+.4, P.s["tab_near"]+.4), (P.deep+.35, P.near+.5))]
    skin = skin.fuse(*collars).cut(*room)
    v = z(L.leg_opening)
    leg_hole = [prism([(s*4.2, z(122)), (s*13, v), (s*60, v+1.5), (s*60, z(100)), (s*4.2, z(100))], "y", -99, 99) for s in (-1, 1)]
    skin = skin.cut(cyl("x", 10.9, -60, 60), cyl("z", 14, 0, 99), *leg_hole)
    spots = {"front": ((0, low_screw), low_stop+.1, (0, top-3.7), P.wide+.1), "back": ((0, deck+3.2), -L.back_lug-.1, (0, top-3.7), -P.wide-.1)}
    for name, s in (("front", 1), ("back", -1)):
        y0, y1 = sorted((0, s*99))
        half = largest(skin.intersect(box((-99, y0, -99), (99, y1, 99))))
        for spot, stop in (spots[name][:2], spots[name][2:]):
            surface = reach_of(outer, spot, s)
            screw, cut = shell_screw("y", surface-s*.2, s, spot, 10 if abs(surface-stop) > 9 else 8)
            deep = surface-s*1.5
            half = kit.onto(half, cyl("y", 3.4, *sorted((stop, surface-s*.5)), spot)).cut(cyl("y", 1.1, *sorted((surface+s*9, stop-s*9)), spot))
            sink = max(abs(surface-stop)-3.2, 1.3)               # the head goes in deep enough for the screw to reach the frame
            half = half.cut(cyl("y", 2.1, *sorted((surface-s*sink, surface+s*9)), spot))
            t = surface-s*sink
            add(f"torso shell {name} {'lower' if spot[1] < deck+4 else 'upper'} screw", "torso", join(cyl("y", .85, *sorted((t, t-s*8)), spot), cyl("y", 1.9, *sorted((t, t+s*1.3)), spot)), "supplier", "metal", density=7.85, module="torso shell", note="M2 x 8 self-tapping")
        add(f"torso shell {name}", "torso", largest(half), colour="dark", module="torso shell", material="shell", note="Carries half of the ring that steadies each shoulder")


def reach_of(solid, spot, sign):
    """Where a straight line along Y through (x, z) leaves a solid."""
    line = cq.Edge.makeLine(kit.V(spot[0], 0, spot[1]), kit.V(spot[0], sign*200, spot[1]))
    inside = solid.intersect(line)
    b = inside.BoundingBox()
    return b.ymax if sign > 0 else b.ymin


# --- head --------------------------------------------------------------------

EYE = (28.5, 43.3)              # middle of an eye
TILT = 16.                      # an eye looks this much outward, so the flat screen follows the face
HAIR = [(-2, 46, 41, -53.5), (6, 53, 50.5, -51.8), (12, 56.5, 58, -52.6), (22, 61, 67.5, -57.5), (35, 63.8, 74, -64.4), (48, 64.5, 76.6, -68.8), (62, 64.5, 77, -70), (78, 62.3, 74.6, -67.6), (92, 56.6, 68.2, -61.2),
        (104, 47.6, 57.8, -50.8), (113, 36.9, 45.6, -38.6), (119, 25.6, 32.7, -25.7), (122.6, 13.8, 19.2, -12.2), (123.9, 4, 8, -1)]
LOW = 1.7                       # nothing of the head but its servo hangs below this, so a raised shoulder clears it
FACE = [(LOW, 35.5, 51.5, -30), (4, 42, 58, -30), (8.5, 46.4, 62.4, -30), (16, 49.3, 66, -30), (28, 50.8, 68.6, -30), (40, 51.2, 67, -30), (52, 51.2, 65.6, -30), (61, 51.2, 65.2, -30), (70, 51.2, 65, -30)]


def hair_solid(d):
    """The head inside its hair, d mm under the surface and open below."""
    rows = [(62+(h-62)*(62-d)/62 if h > 62 else h, a-d, f-d, b+d) for h, a, f, b in HAIR]
    if d:
        rows = [(-7, *rows[0][1:])]+rows[1:]
    return loft(rows, 2.15)


def face_solid(d, low=0.):
    """The shape of the face, d inside its surface. The curves run on above the rim of the mask at 66, so that its wall keeps its thickness up to there."""
    return loft([(max(h, low)+(.7*max(d, 0) if h == 4 else 0), a-d, f-d, b) for h, a, f, b in FACE], 3.1)


EAR = (-9., 42.)


def level(L):
    """Height of the plate in the head: the underside of the neck servo's cradle, where its tabs rest."""
    return L.neck_horn-L.chin+L.bay["neck"].face-L.bay["neck"].rim


def head(add, L):
    N = L.bay["neck"]
    turn = lambda s: placed(s, (0, 0, L.neck_horn-L.chin+N.face-N.mid), x=(0, 0, -1), z=(0, 1, 0))
    floor = level(L)
    ear_y, ear_z = EAR
    # Frame: cradle for the neck servo with arms to the ears, to the eyes and to the back of the hair.
    base = cq.Workplane("XY").polyline([tuple(map(float, p)) for p in kit.outline(47, 45, -45.5, 2.6, 36)]).close().extrude(2.4).val().moved(cq.Location(kit.V(0, 0, floor)))
    holes = [pill("z", (12.5, 13.5), 4, 0, 99, (sx*30, y)) for sx in (-1, 1) for y in (25,)]+[pill("z", (8, 9), 4, 0, 99, (sx*21, -30)) for sx in (-1, 1)]+[pill("z", (9.5, 7), 4, 0, 99, (0, 27))]
    arms = []
    for s in (-1, 1):
        x0, x1 = sorted((s*46.4, s*49.4))
        arms += [box((min(s*36, x1), ear_y-7, floor), (max(s*36, x0), ear_y+7, floor+2.4)), box((x0, ear_y-7, floor), (x1, ear_y+7, ear_z+6)), cyl("x", 5, *sorted((s*48, s*62)), (ear_y, ear_z)),
                 extrude([(s*46.6, floor+2), (s*36, floor+2), (s*46.6, floor+14)], "y", ear_y-1.5, ear_y+1.5)]
    posts = [cyl("z", 3.2, LOW+3.05, floor+.1, q) for s in (-1, 1) for q in ((s*28, 38), (s*13, -40))]
    eye_feet = [box((min(s*14, s*24), 41, floor+2.3), (max(s*14, s*24), 45, floor+10)) for s in (-1, 1)]
    frame = join(base.cut(*holes), turn(N.cradle(idler=False, back=1.6)), *arms, *posts, *eye_feet)
    cuts = [turn(c) for c in N.pocket(nut=False)]
    cuts += [cyl("x", 1.25, -99, 99, (ear_y, ear_z)).cut(box((-46, -99, 0), (46, 99, 99)))]
    cuts += [cyl("z", 1.05, 0, floor+2.6, (s*28, 38)) for s in (-1, 1)]+[cyl("z", 1.05, 0, floor+2.6, (s*13, -40)) for s in (-1, 1)]+[cyl("y", .85, 38, 50, (s*19, floor+7)) for s in (-1, 1)]
    ahead = box((-99, 2.7, -99), (99, 99, 99)).cut(face_solid(1.8, LOW+1.6))    # keep clear of the mask
    frame = frame.cut(*cuts, box((-99, -99, -99), (99, 99, LOW+3.04)), ahead).intersect(hair_solid(1.6))
    add("head frame", "head", kit.solid(largest(frame)), module="head frame", note="Carries the neck servo, the eyes and every shell of the head")
    servo_set(add, N, "neck", "head", None, turn, None)
    # Face.
    solid = face_solid(0)
    skin = solid.cut(face_solid(1.5, LOW+1.5)).intersect(box((-99, 3, -9), (99, 99, 66))).cut(box((-99, -9, -9), (99, 17.5, LOW+1.51)))
    skin = kit.onto(skin, *[cyl("z", 4.4, LOW+1, LOW+3, (s*28, 38)) for s in (-1, 1)])
    skin = skin.cut(*[cyl("z", 1.4, -9, 9, (s*28, 38)) for s in (-1, 1)], *[cyl("z", 2.4, -9, LOW+1.6, (s*28, 38)) for s in (-1, 1)])
    eye = lambda s, r=0.: pill("y", (12+r, 15.2+r), 9.6+r, 30, 90, (s*EYE[0], EYE[1]))
    add("face", "head", largest(skin.cut(*[eye(s, .15) for s in (-1, 1)])), colour="skin", module="face", material="shell", note="Mask with two eye openings. Two M2.5 x 8 screws from below.")
    add("face screws", "head", cq.Compound.makeCompound([join(cyl("z", 1.05, LOW+1.6, LOW+9.6, (s*28, 38)), cyl("z", 2.25, LOW, LOW+1.6, (s*28, 38))) for s in (-1, 1)]), "supplier", "metal", density=7.85, module="face", note="2 x M2.5 x 8 self-tapping")
    eyes(add, L, solid, eye, floor)
    features(add, solid)


def look(s, sign):
    """Turn something drawn facing forward at the origin into the right (sign 1) or left eye."""
    return s.rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), -sign*TILT).moved(cq.Location(kit.V(sign*EYE[0], 57.6, EYE[1])))


def eyes(add, L, solid, eye, floor):
    """Two small screens behind black rims, or two printed eyes for a cheaper head."""
    layer = face_solid(-.5).cut(face_solid(2.4))
    screens = L.eyes == "screens"
    for side, s in (("right", 1), ("left", -1)):
        rim = eye(s).intersect(layer)
        if screens:
            rim = rim.cut(look(box((-11.15, -9, -19.4), (11.15, .08, 19.4)), s))
            window = look(pill("y", (8.3, 13.4), 7.9, -20, 30), s)
            add(f"{side} eye rim", "head", largest(rim.cut(window)), colour="ink", module="eyes", material="shell", note="Black rim, glued into the face from behind")
            add(f"{side} eye screen", "head", look(box((-11, -3.4, -19.25), (11, 0, 19.25)), s), "supplier", "ink", mass=6., module="eyes", note="1.47 inch LCD module, 22 x 38.5 mm. Weight assumed, holes not known.", group="electronics")
            add(f"{side} pupil", "head", look(pill("y", (5.2, 11), 5.1, .02, .2), s), "cosmetic", "white", mass=0., module="eyes", note="Drawn on the screen, so it can look around and blink")
        else:
            pupil = pill("y", (5.2, 11), 5.1, 30, 90, (s*EYE[0], EYE[1]))
            add(f"{side} eye", "head", largest(rim.cut(pupil)), colour="ink", module="eyes", material="shell", note="Printed eye")
            add(f"{side} pupil", "head", largest(rim.intersect(pupil)), colour="white", module="eyes", material="shell", note="Printed in white and pressed in")
    if screens:
        back = []
        for s in (-1, 1):
            tray = box((-12.4, -5.2, -20.6), (12.4, -.4, 20.2)).cut(box((-11.15, -3.55, -19.4), (11.15, 3, 21)), box((-8, -9, -13), (8, 9, 14)))
            back.append(look(tray, s))
        bar = box((-24, 45.2, floor+3.4), (24, 48, floor+10))
        feet = [box((min(s*14, s*24), 45.2, floor+3.4), (max(s*14, s*24), 50.5, floor+16)) for s in (-1, 1)]
        holder = join(*back, bar, *[f.cut(look(box((-11.15, -3.55, -19.4), (11.15, 9, 21)), s)) for f, s in zip(feet, (-1, 1))])
        holder = holder.cut(*[cyl("y", 1.1, 40, 60, (s*19, floor+7)) for s in (-1, 1)], *[cyl("y", 2.1, 48, 60, (s*19, floor+7)) for s in (-1, 1)])
        add("eye holder", "head", kit.solid(largest(holder)), module="eyes", note="Both screens drop in from above. Two M2 screws to the head frame.")
        add("eye holder screws", "head", cq.Compound.makeCompound([join(cyl("y", .85, 40.2, 48, (s*19, floor+7)), cyl("y", 1.9, 48, 49.3, (s*19, floor+7))) for s in (-1, 1)]), "supplier", "metal", density=7.85, module="eyes", note="2 x M2 x 8 self-tapping")


def features(add, solid):
    """Nose, smile and freckles as thin inlays, printed in another colour or painted."""
    layer = face_solid(-.25).cut(solid)
    row = lambda name, shape, colour: add(name, "head", layer.intersect(shape), "cosmetic", colour, mass=0., module="face", note="Paint, or an inlay in a second colour")
    row("nose", cyl("y", .9, 50, 90, (0, 27.5)), "ink")
    r, c = 15., 28.6
    smile = cyl("y", r+.55, 50, 90, (0, c)).cut(cyl("y", r-.55, 49, 91, (0, c))).intersect(extrude([(0, c), (-9.3, c-16), (9.3, c-16)], "y", 50, 90))
    row("smile", smile, "ink")
    dots = [cyl("y", 1.5, 30, 90, (s*x, h)) for s in (-1, 1) for x, h in ((34.5, 22.6), (40.8, 24.2))]
    row("freckles", cq.Compound.makeCompound(dots), "blush")


def section_of(z):
    """Half width, front and back of the hair at one height."""
    h = np.array(HAIR)
    return [float(np.interp(z, h[:, 0], h[:, k])) for k in (1, 2, 3)]


def surface(x, z):
    """Y of the front of the hair."""
    a, f, b = section_of(z)
    return (f+b)/2+(f-b)/2*max(1-abs(x/a)**2.15, 0)**(1/2.15)


def polar(angle, y=5.):
    """(x, z) where a line from the middle of the head, angle from straight up, leaves the hair in the plane of the parting."""
    lo, hi = 0., 90.
    for _ in range(40):
        r = (lo+hi)/2
        x, z = r*np.sin(angle), 62+r*np.cos(angle)
        a, f, b = section_of(min(z, 123.9))
        out = z > 123.9 or abs(x/a)**2.15+abs((y-(f+b)/2)/((f-b)/2))**2.15 > 1
        lo, hi = (lo, r) if out else (r, hi)
    return lo*np.sin(angle), 62+lo*np.cos(angle)


def hair(add, L):
    outer, shell = hair_solid(0), hair_solid(1.3)
    floor, (ear_y, ear_z) = level(L), EAR
    part, seam = 60.5, 5.
    skin = outer.cut(shell)
    slot = cyl("x", 1.7, -99, 99, (ear_y, ear_z))
    # Front: fringe and side locks in one piece that stands on its parting line on the printer.
    lock = [(seam, part+.5), (seam, 30), (17, 6), (30.5, 1.3), (32, 6), (32, part+.5)]
    inner = [(seam-1, part+9), (seam-1, 31), (17.6, 5), (29.6, .9), (30.6, 5), (30.6, part+9)]
    grooves = []
    for x, lean, up in ((-38, 2.4, 4), (-19, .6, 0), (21, -.6, 0), (40, -2.4, 4)):
        y = surface(x+lean/2, part+11)                          # shallow cuts that split the fringe into strands
        grooves.append(prism([(x-.45, part-2), (x+.45, part-2), (x+.45+lean, part+20+up), (x-.45+lean, part+20+up)], "y", y-2, y+20).cut(hair_solid(.7)))
    front = skin.intersect(box((-99, seam, part), (99, 99, 199))).cut(slot, *grooves)
    for s in (-1, 1):
        column = extrude(lock, "x", *sorted((s*46.6, s*99))).intersect(outer)
        front = front.fuse(column.cut(extrude(inner, "x", *sorted((s*40, s*99))).intersect(shell)))
    under_back = hair_solid(1.65).cut(hair_solid(3.1)).fuse(hair_solid(1).cut(hair_solid(3.1)).intersect(box((-99, seam+.2, 0), (99, 99, 199))))
    # Three tongues reach under the back piece and keep the parting line closed.
    for turn in (-48, 0, 48):
        tongue = box((-6, seam-5, -9), (6, seam+7, 9))
        q = polar(np.radians(turn))
        tongue = tongue.rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), turn).moved(cq.Location(kit.V(q[0], 0, q[1])))
        front = front.fuse(tongue.intersect(under_back))
    front = front.cut(slot, face_solid(-.3))
    add("hair front", "head", largest(front), colour="hair", module="hair", material="shell", note="Fringe and side locks. Clamped by the ears and hooked under the back piece.")
    # Back: the bob with flicked ends.
    back = skin.intersect(box((-99, -99, -9), (99, seam, 199)))
    notch = [prism([(x-w, -9), (x+w, -9), (x+lean, tall)], "y", -99, -20) for x, w, lean, tall in ((-33, 5, -3, 9), (-11, 4, -2, 6.5), (14, 5, 3, 8.5), (36, 4, 2, 7))]
    sides = [prism([(y-w, -9), (y+w, -9), (y+lean, tall)], "x", *sorted((s*30, s*99))) for s in (-1, 1) for y, w, lean, tall in ((-12, 8, 8, 19), (-34, 5, 3, 9))]
    under = [prism([(-13, -9), (seam+1, -9), (seam+1, 13), (0, 5)], "x", *sorted((s*30, s*99))) for s in (-1, 1)]
    tabs = [box((min(s*8, s*18), -99, LOW), (max(s*8, s*18), -35.5, LOW+3)).intersect(outer) for s in (-1, 1)]
    short = [box((-99, -99, -9), (99, 9, LOW))]
    back = join(largest(back.cut(*notch, *sides, *under, *short)), *tabs).cut(slot, *[cyl("z", 1.4, -9, 9, (s*13, -40)) for s in (-1, 1)], *[cyl("z", 2.4, -9, LOW+1.6, (s*13, -40)) for s in (-1, 1)])
    crown = (0, -17)
    back = back.cut(cyl("z", 1.7, 90, 140, crown))
    add("hair back", "head", largest(back), colour="hair", module="hair", material="shell", note="Bob with flicked ends. Clamped by the ears, two M2.5 x 8 screws from below.")
    add("hair screws", "head", cq.Compound.makeCompound([join(cyl("z", 1.05, LOW+1.6, LOW+9.6, (s*13, -40)), cyl("z", 2.25, LOW, LOW+1.6, (s*13, -40))) for s in (-1, 1)]), "supplier", "metal", density=7.85, module="hair", note="2 x M2.5 x 8 self-tapping")
    # Ears.
    for side, s in (("right", 1), ("left", -1)):
        disc = cq.Workplane(obj=cyl("x", 24, 50, 75.4, (ear_y, ear_z))).faces(">X").edges().fillet(4.5).val()
        disc = join(disc.cut(ring("x", 15.6, 14.6, 74.6, 80, (ear_y, ear_z))))
        room = join(cyl("x", 22.5, 40, 71, (ear_y, ear_z)), cyl("x", 20.2, 70.9, 73.8, (ear_y, ear_z))).cut(cyl("x", 4.6, 40, 80, (ear_y, ear_z)))
        disc = disc.cut(outer, room, cyl("x", 1.7, 40, 99, (ear_y, ear_z)), cyl("x", 3.1, 70.4, 99, (ear_y, ear_z)))
        screw = join(cyl("x", 1.25, 52.4, 70.4, (ear_y, ear_z)), cyl("x", 2.85, 70.4, 72.1, (ear_y, ear_z)))
        plug = cyl("x", 3, 73.2, 75.4, (ear_y, ear_z))
        move = (lambda q: q) if s > 0 else mirrored
        add(f"{side} ear", "head", move(largest(disc)), colour="shell", module="ears", material="shell", note="One M3 x 18 screw through the hair into the head frame")
        add(f"{side} ear screw", "head", move(screw), "supplier", "metal", density=7.85, module="ears", note="M3 x 18 self-tapping")
        add(f"{side} ear plug", "head", move(plug), colour="shell", module="ears", material="shell", note="Covers the screw")
    bow(add, outer, crown)


def bow(add, outer, crown):
    """One printed piece that sits on the back of the crown, held by a single screw from inside the hair."""
    rows = lambda d: [(6., -18.5, 122.6, 5.-d, 5.4-d), (16, -20.5, 124.5, 6.6-d, 9.6-d), (29, -25, 126.6, 8.6-d, 15.4-d), (42, -30.5, 127.8, 9.-d, 20.8-d), (50.5, -34, 127.8, 7.2-d, 20.4-d), (53.2, -35, 127.6, 4.6-d, 16.5-d)]

    def lobe(d):
        wires = []
        for x, y, z, p, q in rows(d):
            t = (np.arange(20)+.5)*2*np.pi/20
            c, s = np.cos(t), np.sin(t)
            shear = -.32                                         # the tips sweep back
            v, h = q*np.sign(s)*np.abs(s)**.8, p*np.sign(c)*np.abs(c)**.8
            u = x if d == 0 else min(max(x, 9.), 51.9)           # closed at both ends
            wires.append(kit.ring_wire([(u, y+a+shear*b, z+b) for a, b in zip(h, v)]))
        return cq.Solid.makeLoft(wires, False)
    wing = lobe(0).cut(lobe(1.35))
    knot = cq.Workplane(obj=box((-9.5, -26, 112), (9.5, -9.5, 131.4))).edges("|Y").fillet(5).edges("|X").fillet(3).val().cut(outer)
    body = join(largest(knot), wing, mirrored(wing)).cut(hair_solid(-.12), cyl("z", 1.25, 100, 129.6, crown))
    add("bow", "head", largest(body), colour="bow", module="bow", material="shell", note="Comes off with one screw")
    add("bow screw", "head", join(cyl("z", 1.25, 119.3, 129.3, crown), cyl("z", 2.85, 117.7, 119.3, crown)), "supplier", "metal", density=7.85, module="bow", note="M3 x 10 from inside the hair")
