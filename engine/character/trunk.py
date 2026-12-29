"""Torso of the drawn Kibi, with its origin on the yaw axis at shoulder height."""
import cadquery as cq

import kit
from kit import at, box, cyl, extrude, join, largest, loft, mirrored, placed, prism, ring
from limbs import UP, forward, idle, shell_screw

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
    stand = L.legs.stand(R) if L.legs else lambda s: forward(s, **UP)         # how a hip roll servo stands, seen from the middle of its joint
    seat = lambda s: at(s, L.hip_x, L.leg_y, z(L.hip_roll))
    hip = lambda s: seat(stand(s))
    out, ya, yb = L.legs.beside(R) if L.legs else (0., R.x(R.back_out), R.x(R.rim))
    (bx, by, bz), g = L.battery, .3
    y0, y1 = L.leg_y-by/2, L.leg_y+by/2
    b1 = deck-2.5
    b0 = b1-L.bay_height-2*g
    inside = L.hip_x+out-R.wide                                  # inner face of a cradle
    if bx/2+g+1.6 > inside:
        raise ValueError(f"The battery is {bx:.0f} mm wide and there are {2*(inside-1.6-g):.0f} mm between the hip servos")
    shell = box((-bx/2-g-1.6, y0-g, b0-1.6), (bx/2+g+1.6, y1+g+1.6, deck))
    wide = L.hip_x+out+R.wide
    ya, yb = L.leg_y+ya, L.leg_y+yb
    plates = [box((-wide, ya, b1), (wide, yb, deck)), box((-inside-1, ya, b0-1.6), (inside+1, yb, b0+.2))]
    blocks = [box((min(s*(bx/2+g+.1), s*21.6), y-3.4, deck-9), (max(s*(bx/2+g+.1), s*21.6), y+3.4, deck)) for s in (-1, 1) for y in (-16, 10.5)]
    lug = box((-4.5, y0-.2, deck-.1), (4.5, -19.6, deck+6))
    cradle, room = (seat(L.legs.mount(R)), [seat(c) for c in L.legs.mount_cuts(R)]) if L.legs else (hip(R.cradle()), [hip(c) for c in R.pocket()])
    cradles = [cradle, mirrored(cradle)]
    cradles = [c.intersect(box((-99, -99, -999), (99, 99, deck))) for c in cradles]
    pelvis = join(shell, *cradles, *plates, *blocks, lug)
    edges = [extrude([(s*(wide-1), deck+.1), (s*(wide+.1), deck+.1), (s*(wide+.1), deck-2)], "y", -99, 99) for s in (-1, 1)]     # the back shell curves in here
    cuts = room+[mirrored(c) for c in room]+[box((-bx/2-g, y0-9, b0), (bx/2+g, y1+g, b1)), box((-9, y1, b0+4), (9, 99, b1-4)).cut(box((-4, -99, -99), (4, 99, 99)))]
    cuts += [cyl("z", 1.05, deck-7.5, deck+1, q) for q in bolts]+[cyl("y", .85, y0-1, -19.8, (0, deck+3.2)), cyl("y", .85, y1, y1+9, (0, (b0+b1)/2))]
    add("pelvis frame", "torso", kit.solid(join(pelvis, cyl("y", 3, y1+g+.1, y1+5.5, (0, (b0+b1)/2))).cut(*cuts, *edges)), module="torso frame", note="Holds both hip roll servos. The battery slides in from the back.")
    if L.battery_g:
        add("battery", "torso", at(box((-bx/2, -by/2, 0), (bx/2, by/2, bz)), 0, L.leg_y, b0+.2), "supplier", "battery", mass=L.battery_g, module="battery", note="Space for a 2S pack. Size worked out from its weight at 2.2 g/cm3. No pack is chosen yet.", group="electronics")
    for side, move in (("right", lambda s: s), ("left", mirrored)):
        add(f"{side} hip roll servo", "torso", move(hip(R.servo())), "supplier", "servo", module="servos", note=R.name, servo=f"{side}_hip_roll")
        add(f"{side} hip roll tab screws", "torso", move(hip(R.tab_screws())), "supplier", "metal", density=7.85, module="servos", note=f"{len(R.s['holes'])} x M2 x {j['tab_screw']} self-tapping")
        one = lambda n, l, s, *a, **k: add(f"{side} {n}", l, move(s), *a, **k)
        if L.legs:
            L.legs.hang(one, "torso", seat)
        else:
            idle(one, R, "hip roll", "torso", hip, "torso frame")
    electronics(add, L, P, deck, top, trays)
    leotard(add, L, P, top, deck, (b0+b1)/2, y1+5.5)


def electronics(add, L, P, deck, top, trays):
    """Boards on two trays, one in front of the shoulder servos and one behind. Hole patterns are not known, so boards are strapped on."""
    h0, h1 = deck+5, min(deck+35, top-7.4)                       # the posts of the shell for its upper screws are above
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
        if s < 0:
            holes = [cq.Solid.makeCylinder(1.7, 7, kit.V(*at)-kit.V(*way).normalized()*4, kit.V(*way)) for at, way in L.lead_holes]
            half = half.cut(*holes) if holes else half           # a cut with nothing gives nothing back
        add(f"torso shell {name}", "torso", largest(half), colour="dark", module="torso shell", material="shell", note="Carries half of the ring that steadies each shoulder")


def reach_of(solid, spot, sign):
    """Where a straight line along Y through (x, z) leaves a solid."""
    line = cq.Edge.makeLine(kit.V(spot[0], 0, spot[1]), kit.V(spot[0], sign*200, spot[1]))
    inside = solid.intersect(line)
    b = inside.BoundingBox()
    return b.ymax if sign > 0 else b.ymin
