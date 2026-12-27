"""Arms and legs of the drawn Kibi, drawn for the right side in the frame of the link that carries each part. The left side is a mirror image.

Black parts are the frame: cradles that hold a servo and forks that the next servo turns. White parts are shells that screw onto it.
Every shell can be left off and the robot still works.
"""
import cadquery as cq

import kit
from kit import at, box, cyl, extrude, join, largest, loft, outline, pill, placed, prism, ring

ALONG_Y = dict(x=(0, 1, 0))                                     # an output that points forward
UP = dict(z=(0, 0, -1))                                         # a servo whose long side stands up
WALL = 1.5


def forward(s, **more):
    return placed(s, **{**ALONG_Y, **more})


def servo_set(add, bay, joint, link, onto, put, driven, bearing=None):
    """The servo with its horn and screws. put places the bay in the frame of the link that holds it and driven in that of the link it turns.
    bearing names the module of the part that holds it, if a fork also turns on its other side."""
    nice = joint.replace("_", " ")
    add(f"{nice} servo", link, put(bay.servo()), "supplier", "servo", mass=None, module="servos", note=bay.name, servo=joint)
    add(f"{nice} tab screws", link, put(bay.tab_screws()), "supplier", "metal", density=7.85, module="servos", note=f"{len(bay.s['holes'])} x M2 x {bay.j['tab_screw']} self-tapping")
    if onto:
        add(f"{nice} horn", onto, driven(bay.horn()), "supplier", "metal", mass=bay.s["horn"]["mass_g"], module="servos", note=bay.s["horn"]["name"])
    if bearing:
        idle(add, bay, nice, link, put, bearing)


def idle(add, bay, name, link, put, module):
    """The bearing opposite the horn. Its screw goes into a nut behind the servo, so it stays with the servo while the fork turns on the spacer."""
    spacer, screw = bay.idler()
    add(f"{name} bearing", link, put(spacer), "supplier", "gear", density=8.5, module=module, note="Brass spacer, 3 mm bore, 5 mm across, 3 mm long")
    add(f"{name} bearing screw", link, put(screw), "supplier", "metal", density=7.85, module=module, note=f"M3 x {bay.j['m3_length']} button head, washer and thin M3 nut")


def shell_screw(axis, face, sign, spot, length=8, deep=1.3):
    """An M2 self-tapping screw through a shell. face is where the head ends. Returns the screw and what it cuts out of the shell."""
    top = face-sign*deep
    screw = join(cyl(axis, .85, *sorted((top, top-sign*length)), spot), cyl(axis, 1.9, *sorted((top, face)), spot))
    cut = [cyl(axis, 1.1, *sorted((face+sign*9, top-sign*(length+.5))), spot), cyl(axis, 2.1, *sorted((top, face+sign*9)), spot)]
    return screw, cut


def halves(add, name, link, shell, stop, spot, front, back, module, colour="shell", note=""):
    """Split a shell into a front and a back half. Each has one post that stands on the frame at |y| = stop, and one screw through it."""
    for label, sign, face in (("front", 1, front), ("back", -1, back)):
        near, far = sorted((0, sign*kit.FAR))
        side = box((-kit.FAR, near, -kit.FAR), (kit.FAR, far, kit.FAR))
        half = shell.intersect(side)
        stud = cyl("y", 3.4, *sorted((sign*stop, face-sign*.4)), spot)
        screw, cut = shell_screw("y", face-sign*.2, sign, spot)
        half = largest(kit.onto(half, stud).cut(*cut))
        add(f"{name} {label}", link, half, colour=colour, module=module, material="shell", note=note or "Held by one M2 x 8 screw")
        add(f"{name} {label} screw", link, screw, "supplier", "metal", density=7.85, module=module, note="M2 x 8 self-tapping")


# --- arm ---------------------------------------------------------------------

def arm(add, L):
    P, R, E = L.bay["shoulder_pitch"], L.bay["shoulder_roll"], L.bay["elbow"]
    j = R.j
    # Shoulder block: the cradle of the roll servo, bolted sideways to the horn of the pitch servo.
    put = forward
    hub = -(R.half+j["pocket"]+L.hub)
    block = join(put(R.cradle()), cyl("x", 10.6, hub, hub+L.hub), ring("x", 10.6, 9.4, hub-3, hub+.1), cyl("x", 3.2, R.wide-.1, R.wide+1.4, (-10.5, 2)))
    cuts = [put(c) for c in R.pocket()]
    for y, z in P.holes():
        cuts += [cyl("x", j["m2_hole"], hub-9, 0, (y, z)), cyl("x", j["m2_head"][0]+.15, hub+L.hub-j["m2_head"][1], 0, (y, z)), cyl("x", 2.2, 0, 20, (y, z))]
    cuts += [cyl("x", j["centre_hole"], hub-9, 0), cyl("x", .85, R.half, 20, (-10.5, 2))]
    add("shoulder block", "carrier", kit.solid(block.cut(*cuts)), module="arm frame", note="Holds the shoulder roll servo and screws onto the horn of the shoulder pitch servo. The four holes in the outer wall are for the screwdriver.")
    at_horn = lambda s: placed(s, (hub-(P.face-P.mid), 0, 0))
    servo_set(add, R, "shoulder_roll", "carrier", "upper", put, put, "arm frame")
    add("shoulder pitch horn", "carrier", at_horn(P.horn()), "supplier", "metal", mass=P.s["horn"]["mass_g"], module="servos", note=P.s["horn"]["name"])
    seat = hub+L.hub-j["m2_head"][1]
    rows = [join(cyl("x", .85, seat-j["m2_length"], seat, p), cyl("x", 1.9, seat, seat+1.3, p)) for p in P.holes()]
    top = P.deep+P.s["boss"][1]-P.face+hub
    rows.append(join(cyl("x", 1.1, top, hub), cyl("x", 2.2, hub, hub+1.6)))
    add("shoulder pitch horn screws", "carrier", cq.Compound.makeCompound(rows), "supplier", "metal", density=7.85, module="servos", note="4 x M2 x 4 countersunk and the servo's own centre screw")
    # White cap over the block.
    y0, y1, r = R.x(R.back_out)+.3, R.x(R.deep)+2.6, 15.4
    room = box((-3.4, -99, -9.5), (99, 99, 99))
    drum = cq.Workplane(obj=cyl("y", r, y0, y1)).edges().fillet(1.6).val()
    cap = drum.cut(cyl("y", r-WALL, y0-1, y1-WALL), cyl("y", R.s["horn"]["disc_radius"]+.7, y0, y1+1)).intersect(room)
    cap = kit.onto(cap, cyl("x", 3.2, R.wide+1.5, r-1.2, (-10.5, 2)))
    screw, cut = shell_screw("x", r-.6, 1, (-10.5, 2), 6)
    add("shoulder cap", "carrier", largest(cap.cut(*cut)), colour="shell", module="arm shells", material="shell", note="Held by one M2 x 6 screw")
    add("shoulder cap screw", "carrier", screw, "supplier", "metal", density=7.85, module="arm shells", note="M2 x 6 self-tapping")

    # Upper arm: a fork for the shoulder and a fork for the elbow, turned a quarter against each other.
    a, out = L.arm, L.elbow_out
    down = lambda s: forward(s, **UP)
    elbow = lambda s: at(s, out, 0, -a)
    top, low = -(R.web_far+j["web"]), -a+E.web_near+j["web"]
    if low > top-4:
        raise ValueError(f"The upper arm is too short for {R.name} at the shoulder and {E.name} at the elbow. arm_mm has to be at least {2*(a+low-top+4):.0f}")
    upper = join(down(R.cheeks(R.web_far)), elbow(E.cheeks(E.web_near, half=4.6, shift=-E.wide+4.6)), box((-9, -E.wide, low-1), (out+9, 4.5, top+1)))
    inner = out+E.idler_out-E.mid                               # this corner comes closest to the torso when the arm hangs
    corner = extrude([(inner-.1, low+.1), (inner+2, low+.1), (inner-.1, low-2)], "y", -99, 99)
    upper = upper.cut(corner, *[down(c) for c in R.fork_cuts()], *[elbow(c) for c in E.fork_cuts()], cyl("y", .85, -3, 9, (0, (top+low)/2)))
    add("upper arm", "upper", kit.solid(upper), module="arm frame", note="Fork over the shoulder roll servo and fork for the elbow servo in one print")
    for bay, name, move in ((R, "shoulder roll", down), (E, "elbow", elbow)):
        fasten(add, bay, name, "upper", move, "arm frame")
    mid = (top+low)/2
    skin = loft([(low+.3, 15.9, 13.6, -13.6), (mid, 16.4, 14.2, -14.2), (top-.4, 15.7, 13.6, -13.6)], 3, x=out-1.4)
    band = skin.cut(loft([(low-1, 14.5, 12.2, -12.2), (mid, 14.9, 12.7, -12.7), (top+1, 14.3, 12.2, -12.2)], 3, x=out-1.4), box((-9.4, -99, min(-99, low-1)), (out+9.4, 3, 99)))
    band = kit.onto(band, cyl("y", 3.2, 4.6, 13.2, (0, mid)))
    screw, cut = shell_screw("y", 14, 1, (0, mid))
    add("upper arm band", "upper", largest(band.cut(*cut)), colour="shell", module="arm shells", material="shell", note="Clips on from the front, one M2 x 8 screw")
    add("upper arm band screw", "upper", screw, "supplier", "metal", density=7.85, module="arm shells", note="M2 x 8 self-tapping")

    # Forearm: the elbow servo on top and a square socket for the hand below.
    here = lambda s: at(s, out)
    floor = -E.far-j["pocket"]-j["wall"]
    s0, s1 = floor-L.socket, floor+.5
    fore = join(here(E.cradle()), box((-6.6, -6.6, s0), (6.6, 6.6, s1)))
    fore = fore.cut(*[here(c) for c in E.pocket()], box((-4.1, -4.1, s0-1), (4.1, 4.1, s0+12)), cyl("x", 1.1, -9, 0, (0, s0+5)), cyl("y", .85, -9, -4.9, (-3.4, s0+9)))
    add("forearm", "forearm", kit.solid(fore), colour="shell", module="arm frame", note="Holds the elbow servo. Print it in white. The hand plugs into the square socket.")
    servo_set(add, E, "elbow", "forearm", "upper", here, elbow, "arm frame")
    forearm_shell(add, s0, floor)
    hand(add, s0)


def forearm_shell(add, s0, floor, driver=None):
    """White tube over the elbow servo and the socket. driver is the radius of a hole on the palm side, through which the screw of a hand can be reached."""
    z0, z1 = s0-5, floor-3.6
    rows = [(z0, 16.4, 13, -13), ((z0+z1)/2, 17.4, 13.8, -13.8), (z1, 16.8, 13.2, -13.2)]
    barrel = loft(rows, 3).cut(loft([(z0-1, 14.9, 11.5, -11.5), rows[1][:1]+(15.9, 12.3, -12.3), (z1+1, 15.3, 11.7, -11.7)], 3))
    ringed = loft([(z0+5, 19, 16, -16), (z0+5.8, 19, 16, -16)], 3).cut(loft([(z0+4, 16.55, 13.05, -13.05), (z0+7, 16.75, 13.25, -13.25)], 3))
    barrel = kit.onto(barrel.cut(ringed), cyl("y", 3.2, -12.4, -6.7, (-3.4, s0+9)))
    screw, cut = shell_screw("y", -12.9, -1, (-3.4, s0+9), 6)
    cut = [*cut, *([cyl("x", driver, -30, 0, (0, s0+5))] if driver else [])]
    add("forearm shell", "forearm", largest(barrel.cut(*cut)), colour="shell", module="arm shells", material="shell", note="Slides on from below before the hand, one M2 x 6 screw"+". The hole on the palm side is for the screw of the hand"*bool(driver))
    add("forearm shell screw", "forearm", screw, "supplier", "metal", density=7.85, module="arm shells", note="M2 x 6 self-tapping")


def hand(add, socket):
    """A closed mitten with a thumb. The square peg makes hands easy to swap."""
    z = socket-6.5
    out = loft([(z, 7.5, 9, -9), (z-5, 9.6, 12.4, -12.2), (z-15, 9.8, 13.2, -12.8), (z-23, 8.6, 11.8, -11.4), (z-27, 5.6, 8, -7.6)], 2.8)
    hollow = loft([(z-4, 6.5, 8.6, -8.4), (z-9, 8.2, 11.4, -11), (z-15, 8.3, 11.6, -11.2), (z-22, 7.2, 10.2, -9.8), (z-25.4, 4.6, 6.6, -6.2)], 2.8)
    lines = [box((8.7, y-.35, z-30), (12, y+.35, z-13)) for y in (-6.4, 0, 6.4)]+[box((8.7, -14, z-13.4), (12, 14, z-12.7))]
    thumb = join(kit.sd.capsule(4.1, 0, -9)).rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), 28).moved(cq.Location(kit.V(-7.4, 6.8, z-6.5)))
    peg = box((-3.95, -3.95, z-1), (3.95, 3.95, socket+11.8)).cut(cyl("x", .85, -9, 3, (0, socket+5)))
    body = join(out, thumb).cut(hollow, *lines)
    add("hand", "forearm", largest(join(body, peg)), colour="shell", module="hands", material="shell", note="Mitten with a square peg. One screw through the forearm holds it.")
    add("hand screw", "forearm", join(cyl("x", .85, -8.7, -.7, (0, socket+5)), cyl("x", 1.9, -8.7, -7.4+.7, (0, socket+5))), "supplier", "metal", density=7.85, module="hands", note="M2 x 8 self-tapping")


def fasten(add, bay, name, link, move, module):
    """The screws that tie a fork to the horn of the servo inside it."""
    n = bay.s["horn"]["screws"]
    add(f"{name} fork screws", link, move(bay.horn_screws()), "supplier", "metal", density=7.85, module=module, note=f"{n} x M2 x {bay.j['m2_length']} and the servo's own centre screw")


# --- leg ---------------------------------------------------------------------

def leg(add, L):
    R, H, K, A, F = (L.bay[k] for k in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"))
    j, half = R.j, L.half
    up = lambda s: forward(s, **UP)
    # Hip: two forks that share one web, one over the servo in the pelvis and one over the servo in the thigh.
    drop = lambda s: at(s, 0, 0, -L.hip_drop)
    web = -R.web_near-j["web"]
    hip = join(up(R.cheeks(R.web_near)), drop(H.cheeks(H.web_near)), cyl("z", 12.5, web, web+j["web"]))
    corner = [extrude([(s*H.x(H.horn_out), web+j["web"]+.1), (s*H.x(H.horn_out), web-1), (s*(H.x(H.horn_out)-4), web+j["web"]+.1)], "y", -99, 99) for s in (-1, 1)]
    corner += [extrude([(R.wide-1, s*(R.horn_out-R.mid+.1)), (R.wide+.1, s*(R.horn_out-R.mid+.1)), (R.wide+.1, s*(R.horn_out-R.mid-4.5))], "z", -8, 8) for s in (-1, 1)]       # to swing inside the torso shell
    add("hip fork", "hip", kit.solid(hip.cut(*corner, *[up(c) for c in R.fork_cuts()], *[drop(c) for c in H.fork_cuts()])), module="leg frame", note="Joins the hip roll servo in the pelvis to the hip pitch servo in the thigh")
    fasten(add, R, "hip roll", "hip", up, "leg frame")
    fasten(add, H, "hip pitch", "hip", drop, "leg frame")
    # Thigh: two servos end to end.
    stand = lambda s, z=-half: placed(s, (0, 0, z), z=(0, 0, -1))
    same = lambda s: s
    ends = (-H.far-j["pocket"]-j["wall"], -half+K.far+j["pocket"]+j["wall"])
    if -H.bottom < -half+K.bottom:
        raise ValueError(f"The thigh is {half:.0f} mm long and the {H.name} and {K.name} in it need {H.bottom+K.bottom:.0f} mm")
    x0, x1 = max(H.x(H.back_out), K.x(K.back_out)), min(H.x(H.rim), K.x(K.rim))
    mid = sum(ends)/2
    thigh = join(H.cradle(), stand(K.cradle()), box((x0, -H.wide, ends[1]-.3), (x1, H.wide, ends[0]+.3)))
    thigh = thigh.cut(*H.pocket(), *[stand(c) for c in K.pocket()], box((x0+3, -99, mid-3), (x1-9, 99, mid+3)), cyl("y", .85, -9, 9, (x1-4.2, mid)))
    add("thigh", "thigh", kit.solid(thigh), module="leg frame", note="Two servo cradles in one print. Both servos slide in from the outside of the leg.")
    servo_set(add, H, "hip_pitch", "thigh", "hip", same, drop, "leg frame")
    servo_set(add, K, "knee", "thigh", "shin", stand, same, "leg frame")
    cover(add, "thigh shell", "thigh", H, (-10.8, -half+10.8), (19, 13.5), (19, 13.5), -1.7, (x1-4.2, mid), keep=(-H.web_near-6, -half+K.web_near+6))
    # Shin: fork for the knee above, cradle of the ankle servo below.
    top = -half+A.far+j["pocket"]+j["wall"]
    low = -K.web_near-j["web"]
    if top > low-4 or -half+A.bottom > low:
        raise ValueError(f"The shin is {half:.0f} mm long, too short for {A.name} at the ankle")
    mid = (top+low)/2
    knee = lambda s: placed(s, z=(0, 0, -1))
    x0, x1 = A.x(A.back_out), A.x(A.rim)
    shin = join(knee(K.cheeks(K.web_near)), stand(A.cradle()), box((x0, -A.wide, top-.3), (x1, A.wide, low+.3)), box((x0, -A.wide, low-4), (12, A.wide, low+.3)))
    shin = shin.cut(*[knee(c) for c in K.fork_cuts()], *[stand(c) for c in A.pocket()], box((x0+3, -99, mid-4.2), (x1-9, 99, mid+4.2)), cyl("y", .85, -9, 9, (x1-4.2, mid)))
    add("shin", "shin", kit.solid(shin), module="leg frame", note="Fork over the knee servo and cradle for the ankle servo in one print")
    fasten(add, K, "knee", "shin", knee, "leg frame")
    ankle_ring = lambda s: s
    servo_set(add, A, "ankle_pitch", "shin", "ankle", stand, ankle_ring, "leg frame")
    bell(add, "shin shell", A, low, -half, (x1-4.2, mid))
    ankle(add, L, A, F)
    foot(add, L, A, F)


def cover(add, name, link, bay, span, low, high, x, spot, keep):
    """Barrel around a limb. Beside the forks it only keeps its front and back, so the forks can swing."""
    z1, z0 = span
    grow = lambda d: loft([(z0-(5 if d else 0), low[0]-d, low[1]-d, -low[1]+d), ((z0+z1)/2, max(low[0], high[0])+.3-d, max(low[1], high[1])+.5-d, -max(low[1], high[1])-.5+d), (z1+(5 if d else 0), high[0]-d, high[1]-d, -high[1]+d)], 4, x=x)
    shell = grow(0).cut(grow(WALL))
    hi, lo = keep
    side = bay.x(bay.back_out)-.15
    shell = shell.cut(box((-99, -99, hi), (side, 99, 99)), box((-99, -99, -99), (side, 99, lo)))
    y = (span[0]+span[1])/2
    halves(add, name, link, shell, bay.wide+.1, spot, low[1]+.3, -low[1]-.3, "leg shells")


def bell(add, name, bay, low, floor, spot):
    """Shin shell, wider at the ankle, with an arch in front where the foot comes up."""
    z1, z0 = low-1.6, floor+9.8
    rows = lambda d: [(z0-(4 if d else 0), 21.8-d, 14.6-d, -14.2+d), ((z0+z1)/2, 20.8-d, 14.2-d, -14+d), (z1+(4 if d else 0), 19.4-d, 13.2-d, -13.2+d)]
    shell = loft(rows(0), 3.6, x=-.6).cut(loft(rows(WALL), 3.6, x=-.6))
    arch = prism([(-12.5, z0-9), (12.5, z0-9), (9.5, z0+5.5), (-9.5, z0+5.5)], "y", 0, 99, 2)
    room = box((bay.x(bay.back_out)-.25, -bay.wide-.05, -99), (bay.x(bay.rim)+.25, bay.wide+.05, 0))          # for the corners of the cradle
    halves(add, name, "shin", shell.cut(arch, room), bay.wide+.1, spot, 13.7, -13.7, "leg shells")


def ankle(add, L, A, F):
    """A ring around the ankle servo. Its sides turn on the pitch axis and its front and back on the roll axis below."""
    j, z = A.j, -L.ankle_drop
    y1, y0 = A.web_near+j["web"], -(A.web_near+.4+j["back"])
    top, skirt = -.5, z-3                                       # low enough for the bearing, and clear of the shoe when it tips sideways
    rise = z-min(F.wide, 7.)
    x = (A.x(A.idler_out), A.x(A.idler_in), A.x(A.horn_in), A.x(A.horn_out))
    side = [(y0, skirt), (y1, skirt), (y1, top), (A.wide, 0), (-A.wide, 0), (y0, top)]
    walls = [join(extrude(side, "x", a, b), at(A.end(a+A.mid, b+A.mid), -A.mid)) for a, b in ((x[0], x[1]), (x[2], x[3]))]
    face = [(x[0], skirt), (-7.5, rise), (7.5, rise), (x[3], skirt), (x[3], top), (x[0], top)]
    ring_ = join(*walls, extrude(face, "y", y1-j["web"], y1), extrude(face, "y", y0, y0+j["back"]), cyl("y", j["boss"][0], y0-j["boss"][1], y0+.1, (0, z)))
    seat = y1-j["web"]+j["m2_head"][1]
    cuts = list(A.fork_cuts())
    for p in F.holes():
        q = (p[0], p[1]+z)
        cuts += [cyl("y", j["m2_hole"], 0, y1+1, q), cyl("y", j["m2_head"][0]+.15, 0, seat, q)]
    pivot = lambda s: placed(s, (0, y0-j["boss"][1]-A.boss_out+A.mid, z), **ALONG_Y)
    cuts += [cyl("y", j["centre_hole"], 0, y1+1, (0, z)), cyl("y", j["m3_hole"], y0-2, 0, (0, z)), pivot(at(A.hexagon(j["nut_pocket"][0], A.back_in-j["nut_pocket"][1], 8), -A.mid))]
    add("ankle ring", "ankle", kit.solid(ring_.cut(*cuts)), module="leg frame", note="The ankle servo drops in from above. Four screws from inside hold it to the horn of the roll servo in the shoe.")
    fasten(add, A, "ankle pitch", "ankle", lambda s: s, "leg frame")
    rows = [join(cyl("y", .85, seat, seat+j["m2_length"], (p[0], p[1]+z)), cyl("y", 1.9, seat-1.3, seat, (p[0], p[1]+z))) for p in F.holes()]
    deep = y1+F.face-F.deep-F.s["boss"][1]
    rows.append(join(cyl("y", 1.1, y1, deep, (0, z)), cyl("y", 2.2, y1-1.6, y1, (0, z))))
    add("ankle roll fork screws", "ankle", cq.Compound.makeCompound(rows), "supplier", "metal", density=7.85, module="leg frame", note="4 x M2 x 4 and the servo's own centre screw, put in before the ankle servo")
    idle(add, A, "ankle roll", "ankle", pivot, "leg frame")


def foot(add, L, A, F):
    j = A.j
    y1 = A.web_near+j["web"]
    lie = lambda s: placed(s, (0, y1+F.face-F.mid, 0), x=(0, -1, 0), z=(-1, 0, 0))
    ground = -L.ankle_roll
    (xa, xb), (ya, yb) = L.foot_x, L.foot_y
    cx, a = (xa+xb)/2, (xb-xa)/2
    back = 1.6
    toe = y1+F.face-F.back_in+back
    if toe > yb-1.4:
        raise ValueError(f"{F.name} in the shoe reaches {toe:.0f} mm forward, so foot_y has to go to {toe+1.5:.0f}")
    level = lambda z: ground+z
    shoe = lambda d: loft([(level(0 if d == 0 else 2), a-.6-d, yb-.6-d, ya+.6+d), (level(6), a-d, yb+.6-d, ya+d), (level(14), a-.4-d, yb+.6-d, ya+.4+d), (level(20.5), a-1.6-d, yb-.4-d, ya+1.4+d), (level(25)-.8*d, a-4-d, yb-6-d, ya+3+d), (level(28)-d, a-8.5-d, yb-16-d, ya+6+d)], 4.2, x=cx)
    whole, room = shoe(0), shoe(1.4)
    sole = whole.intersect(box((-99, -99, ground), (99, 99, ground+2)))
    p0, p1 = -(A.web_near+.4+j["back"]+j["boss"][1]+j["seat"]), -(A.web_near+.4+j["back"]+j["boss"][1]+j["seat"]+j["idler_plate"])
    post = join(box((-A.wide, p1, ground+1), (A.wide, p0, 0)), cyl("y", A.wide, p1, p0))
    ribs = [extrude([(p1+.5, ground+1), (p1-3.6, ground+1), (p1-3.6, ground+4), (p1+.5, 4)], "x", *sorted((s*5.6, s*A.wide))) for s in (-1, 1)]
    rim = box((xb-4.6, -10, ground+1), (xb-2.4, 22, ground+4.5)).intersect(whole)
    under = lie(F.cradle(idler=False, back=back)).BoundingBox()
    pad = box((under.xmin+1, under.ymin, ground+1), (under.xmax-3, under.ymax, -F.half))
    body = join(sole, post, *ribs, rim, pad, lie(F.cradle(idler=False, back=back)))
    cuts = [lie(c) for c in F.pocket(nut=False)]+[cyl("y", j["spacer_hole"], p1-1, p0+1)]
    spots = [(xa+4.2, 25.8), (xb-6, yb-18), (xb-9, ya+6)]
    for q in spots:
        cuts += [cyl("z", 1.1, ground-1, ground+9, q), cyl("z", 2.1, ground-1, ground+1.2, q)]
    clear = box((-99, -99, ground+2.04), (99, 99, 99)).cut(shoe(1.65)).intersect(join(box((-99, 23.3, -99), (99, 99, 99)), box((-99, -99, -99), (99, -16.3, 8.3))))
    body = body.cut(*cuts, clear)                                # inside the caps nothing may touch them
    add("foot", "foot", kit.solid(body), module="leg frame", note="Sole, cradle for the ankle roll servo and the post for its bearing in one print. Glue a thin rubber sheet under it.")
    servo_set(add, F, "ankle_roll", "foot", "ankle", lie, lambda s: placed(s, (0, y1+F.face-F.mid, -L.ankle_drop), x=(0, -1, 0), z=(-1, 0, 0)))
    shell = whole.cut(room, box((-99, -99, -99), (99, 99, ground+2.05)))
    cap = shell.intersect(box((-99, 23.6, -99), (99, 99, 99)))
    heel = shell.intersect(box((-99, -99, -99), (99, -16.6, 8)))
    posts = [cyl("z", 2.5, ground+2.05, ground+9, q) for q in spots]
    pilot = [cyl("z", .85, ground, ground+8.6, q) for q in spots]
    add("toe cap", "foot", largest(kit.onto(cap, *[p.intersect(whole) for p in posts[:2]]).cut(*pilot[:2])), colour="shell", module="leg shells", material="shell", note="Held by two M2 x 8 screws from below")
    add("heel cup", "foot", largest(kit.onto(heel, posts[2].intersect(whole)).cut(pilot[2])), colour="shell", module="leg shells", material="shell", note="Held by one M2 x 8 screw from below")
    add("shoe screws", "foot", cq.Compound.makeCompound([join(cyl("z", .85, ground+1.2, ground+8.4, q), cyl("z", 1.9, ground+.1, ground+1.2, q)) for q in spots]), "supplier", "metal", density=7.85, module="leg shells", note="3 x M2 x 8 countersunk")
