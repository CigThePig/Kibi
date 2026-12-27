"""The head: a frame around the neck servo, a face mask, eyes, hair in two pieces, ears and a bow, all taken from the views in design/concept-head.jpg.

The frame of reference starts at the chin: x to Kibi's right, y forward, z up. The numbers were read off the picture at 0.437 mm for each of its pixels.
"""
import cadquery as cq
import numpy as np

import kit
from kit import box, cyl, extrude, join, largest, mirrored, pill, placed
from limbs import servo_set
from smooth import Shape, curves, rounded

LOW = 1.7                       # the frame ends here, so a raised shoulder clears it
JAW = .2                        # the face goes a little lower, in front of the shoulders
EYE = (28., 43.5)               # middle of an eye
TILT = 16.                      # an eye looks this much outward, so the flat screen follows the face
EAR = (-8., 43.5)
MASK = (16.5, 33.)              # the two screws that hold the mask
FRINGE = 62.4                   # lower edge of the fringe
SEAM = 5.                       # the two pieces of hair meet in this plane
WALL = 1.5

# --- the face ----------------------------------------------------------------

# height, half width, front, boxiness
FACE = curves([(-1, 20, 45, 2.2), (JAW, 25.5, 48.5, 2.25), (1.4, 30.5, 52, 2.3), (3.2, 34.6, 55.4, 2.4), (5.6, 38.2, 58.4, 2.5), (9, 41.6, 61.4, 2.7), (14, 44.8, 64.4, 2.9), (20, 47, 66, 3.), (28, 48.6, 66.4, 3.1), (36, 49.4, 65.8, 3.1), (46, 49.8, 65.3, 3.1), (70, 50, 65.2, 3.1)])
# height, how far the nose and mouth stand out, half width of that
NOSE = curves([(-1, 0, 26), (1.7, .5, 26), (6, 1.3, 26), (12, 2.4, 24), (18, 3.7, 20), (24, 5.1, 16.5), (28, 5.8, 14.5), (30.4, 5.7, 13.5), (32.6, 4.3, 13), (34.6, 2.7, 13.4), (37, 1.4, 14), (40, .5, 14.6), (43.5, .1, 15), (47, 0, 15), (70, 0, 15)])


def face_line(z, t):
    a, front, power = FACE(z)
    p = rounded(a, front, -30, power, t)
    out, wide = NOSE(z)
    return np.stack([p[:, 0], p[:, 1]+np.where(p[:, 1] > 18, out*np.exp(-np.abs(p[:, 0]/wide)**2.3), 0)], 1)


face = Shape(face_line, [JAW, 1.4, 3.2, 6, 10, 15, 20, 24.5, 28, 30.6, 32.8, 35, 37.4, 40, 43.4, 47.6, 53, 59, 64.6, 70], 52)

# --- the hair ----------------------------------------------------------------

# height, half width, front, back
CROWN = [(62, 64.5, 75.8, -70), (72, 63.8, 75.6, -68.3), (81, 61.9, 74, -64.6), (91, 58.3, 70.4, -58.8), (100, 52.6, 65, -51.8), (107, 46.4, 58.4, -44.6), (113.4, 38.4, 49.2, -36), (118.9, 28.4, 37.6, -26), (122.3, 17.6, 24.6, -14.6), (123.9, 6, 9.5, -2.5)]
CAP = curves([(-9, 42, 36, -40), (-4, 47, 42, -45), (1, 51.8, 48, -50), (7, 56, 55, -53), (13, 59, 61, -56), (19, 60.9, 66, -59), (28, 62.7, 71, -63), (38, 63.9, 74, -67), (50, 64.4, 75.4, -69.6), *CROWN])
STEP = 1.1                      # the hair in front of the parting lies this much higher
BOB = curves([(-10, 45, 30, -42), (-3.5, 47.4, 36, -45), (1, 48.8, 42, -46), (5, 49.6, 45.6, -46.6), (9, 50.4, 49, -47.6), (13, 51.5, 52.4, -49.2), (17, 53.4, 56, -51.8), (22, 55.8, 60.6, -54.8), (28, 59.4, 66, -58.6), (37, 62.4, 71, -64.6), (48, 63.8, 74, -68.4),
              *[(z, a-STEP*min(1, a/20), f-STEP*min(1, a/20), b) for z, a, f, b in CROWN[:-1]], (123.9, 6, 9.5, -2.5)])
FLICK = curves([(-10, 9.6), (2, 10), (5.6, 9.8), (8.4, 7.8), (11, 4.4), (13.4, 1.6), (16, .2), (19, 0), (124, 0)])   # how far the tips at the back turn out, most at the corners
LIFT = curves([(60, 2.2), (68, 2.1), (78, 1.6), (88, 1), (94, .5), (98.5, -.2), (102, -1.1), (106, -2.4)])   # how far the fringe stands off the rest
ROUND = 2.15


def bob_line(z, t):
    a, f, b = BOB(z)
    p = rounded(a, f, b, ROUND, t)
    corner = np.degrees(np.arctan2(np.abs(p[:, 0]), -(p[:, 1]-4)))
    share = np.where(corner < 44, .42, 0)+np.where(corner < 44, .58, 1)*np.exp(-((corner-44)/14)**2)
    return p+(FLICK(z)[0]*share)[:, None]*np.stack([np.cos(t), np.sin(t)], 1)


def fringe_line(z, t):
    a, f, b = CAP(z)
    d = LIFT(z)[0]
    return rounded(a+d, f+d, b-d, ROUND, t)


TOP = [70, 78, 86, 93, 99.5, 105.5, 111, 115.8, 119.6, 122.2]
cap = Shape(lambda z, t: rounded(*CAP(z), ROUND, t), [-6, -2, 3, 9, 16, 25, 36, 48, 60, *TOP, 123.9], 28)
bob = Shape(bob_line, [-6, -1.5, 2.5, 5.5, 8, 10.4, 12.8, 15.4, 18.6, 23, 29.5, 38, 49, 60, *TOP, 123.9])
fringe = Shape(fringe_line, [60, 66, 74, 82, 90, 96, 101, 106], 28)

# The parting in the side view, from the crown down to the ear. In front of it lies the raised hair.
PARTING = [(34, 125), (30.5, 119.6), (25.4, 114.8), (18.6, 108.4), (13, 100), (9.2, 90), (7, 80), (5.8, 70), (5.2, 60)]
# The edge of the fringe in the front view: half width at each height.
SIDE = [(36, 106), (44, 101), (49.6, 96), (54.2, 90), (57.2, 82), (58.9, 75), (59.6, 69), (58.7, 65.2), (56.8, 63.2), (53.4, FRINGE)]
# A side lock in the side view: its front edge is straight, its rear edge swings forward to a tip.
LOCK = [(33.4, 70), (33.6, 1), (33, -2), (31, -2.6), (28.8, -1), (25.8, 2.4), (21.8, 6.8), (17.6, 12), (13.6, 17.8), (10.6, 23.6), (SEAM, 34), (SEAM, 70)]
# Shallow cuts between strands: points from the hem to where a cut fades out, and its width at the hem. First over the fringe in the front view,
STRANDS = [([(20, 60), (20.4, 70), (20.4, 79), (18.6, 91)], 1.9), ([(40, 60), (40.6, 70), (39.8, 80), (36.6, 94)], 1.9)]
# then at the back, seen from behind, and at the sides, seen from the side.
BACK = [([(13, -4), (15.4, 3.2), (18.6, 8.6), (20.8, 15.6)], 2.2), ([(37.8, 2), (35.4, 6.6), (33.2, 11), (32.2, 17)], 2.2)]
FLANK = [([(-24.6, -2), (-22.1, 3.8), (-19.2, 8), (-17.2, 13.4)], 2.2), ([(-38, 2), (-35, 7), (-30.4, 12), (-26.8, 18)], 2.2)]
# The hem: arcs from notch to notch. At the back x and z, at the side y and z.
HEM_BACK = [(-99, 6), (-52, 6), (-46, 4.6), (-39, 4), (-35.4, 6.8), (-32.6, 2.8), (-26, .9), (-19.6, 1), (-15.4, 3.6), (-11.4, .6), (0, -.3)]
HEM_SIDE = [(-99, 7), (-56, 6.4), (-50, 4.8), (-43, 4), (-38, 4.8), (-35, 7.4), (-31.6, 3.2), (-27.6, 1.8), (-24.8, 2), (-22, 4.4), (-18.6, 2), (-12, 2.2), (-7, 4.6), (-3, 8), (0, 12.4), (2.4, 18), (SEAM+1, 26)]


def flow(axis, a, b, *pieces):
    """Pull a closed outline along an axis. A list of points in pieces becomes one smooth curve, a single point is joined by straight lines."""
    place = {"x": lambda p: (0, *p), "y": lambda p: (p[0], 0, p[1])}[axis]
    pieces = [[q] if np.ndim(q) == 1 else list(q) for q in pieces]
    edges = []
    for piece, after in zip(pieces, pieces[1:]+pieces[:1]):
        v = [kit.V(*map(float, place(q))) for q in piece]
        if len(v) == 2:
            edges.append(cq.Edge.makeLine(*v))
        elif len(v) > 2:
            edges.append(cq.Edge.makeSpline(v))
        end = kit.V(*map(float, place(after[0])))
        if (end-v[-1]).Length > 1e-6:
            edges.append(cq.Edge.makeLine(v[-1], end))
    way = {"x": (1, 0, 0), "y": (0, 1, 0)}[axis]
    face_ = cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))
    return cq.Solid.extrudeLinear(face_, kit.V(*way)*(b-a)).moved(cq.Location(kit.V(*way)*a))


def smoothed(points, count=9):
    """A few evenly spread points of a flowing line."""
    p = np.asarray(points, float)
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    f = curves(np.column_stack([s, p]))
    return [tuple(f(v)) for v in np.linspace(0, s[-1], count)]


def cut_along(points, wide, axis, a, b):
    """A cut that follows a line and narrows to nothing, pulled along an axis."""
    p = np.array(smoothed(points, 7))
    way = np.gradient(p, axis=0)
    side = np.stack([-way[:, 1], way[:, 0]], 1)/np.linalg.norm(way, axis=1, keepdims=True)
    w = (wide/2*np.linspace(1, .12, len(p)))[:, None]
    return flow(axis, a, b, list(p+side*w), list((p-side*w)[::-1]))


def level(L):
    """Height of the plate in the head: the underside of the neck servo's cradle, where its tabs rest."""
    return L.neck_horn-L.chin+L.bay["neck"].face-L.bay["neck"].rim


# --- frame, face and eyes ----------------------------------------------------

def head(add, L):
    N = L.bay["neck"]
    turn = lambda s: placed(s, (0, 0, L.neck_horn-L.chin+N.face-N.mid), x=(0, 0, -1), z=(0, 1, 0))
    floor = level(L)
    ear_y, ear_z = EAR
    # Frame: cradle for the neck servo with arms to the ears, to the eyes and to the back of the hair.
    base = cq.Workplane("XY").polyline([tuple(map(float, p)) for p in kit.outline(47, 45, -45.5, 2.6, 36)]).close().extrude(2.4).val().moved(cq.Location(kit.V(0, 0, floor)))
    holes = [pill("z", (8, 13.5), 4, 0, 99, (sx*31, y)) for sx in (-1, 1) for y in (23,)]+[pill("z", (8, 9), 4, 0, 99, (sx*21, -30)) for sx in (-1, 1)]+[pill("z", (8, 7), 4, 0, 99, (0, 25))]
    arms = []
    for s in (-1, 1):
        x0, x1 = sorted((s*46.4, s*49.4))
        arms += [box((min(s*36, x1), ear_y-7, floor), (max(s*36, x0), ear_y+7, floor+2.4)), box((x0, ear_y-7, floor), (x1, ear_y+7, ear_z+6)), cyl("x", 5, *sorted((s*48, s*62)), (ear_y, ear_z)),
                 extrude([(s*46.6, floor+2), (s*36, floor+2), (s*46.6, floor+14)], "y", ear_y-1.5, ear_y+1.5)]
    mx, my = MASK
    posts = [cyl("z", 3.2, LOW+3.05, floor+.1, q) for s in (-1, 1) for q in ((s*mx, my), (s*13, -40))]
    eye_feet = [box((min(s*14, s*24), 41, floor+2.3), (max(s*14, s*24), 45, floor+10)) for s in (-1, 1)]
    frame = join(base.cut(*holes), turn(N.cradle(idler=False, back=1.6)), *arms, *posts, *eye_feet)
    cuts = [turn(c) for c in N.pocket(nut=False)]
    cuts += [cyl("x", 1.25, -99, 99, (ear_y, ear_z)).cut(box((-46, -99, 0), (46, 99, 99)))]
    cuts += [cyl("z", 1.05, 0, floor+2.6, (s*mx, my)) for s in (-1, 1)]+[cyl("z", 1.05, 0, floor+2.6, (s*13, -40)) for s in (-1, 1)]+[cyl("y", .85, 38, 50, (s*19, floor+7)) for s in (-1, 1)]
    ahead = box((-99, -1.9, -99), (99, 99, 99)).cut(face.solid(1.8, JAW+1.6))   # keep clear of the mask
    frame = frame.cut(*cuts, box((-99, -99, -99), (99, 99, LOW+3.04)), ahead).intersect(bob.solid(1.8))
    frame = frame.cut(box((-99, -99, 0), (99, 99, 18.6)).cut(bob.solid(WALL+.8)))    # the hair is thicker along its hem
    add("head frame", "head", kit.solid(largest(frame)), module="head frame", note="Carries the neck servo, the eyes and every shell of the head")
    servo_set(add, N, "neck", "head", None, turn, None)
    # Face.
    solid = face.solid()
    # Below the plate of the frame the mask runs on as a jaw on both sides of the neck.
    skin = solid.cut(face.solid(WALL, JAW+WALL)).intersect(box((-99, -1.5, -9), (99, 99, 66)).fuse(box((-99, -21, LOW), (99, -1, floor-.5))))
    skin = skin.cut(box((-18, -30, -9), (18, 17.5, floor-.4)), box((-99, -30, -9), (99, 4, LOW)))
    skin = kit.onto(skin, *[cyl("z", 4.4, JAW+1, LOW+3, (s*mx, my)) for s in (-1, 1)])
    skin = skin.cut(*[cyl("z", 1.4, -9, 9, (s*mx, my)) for s in (-1, 1)], *[cyl("z", 2.4, -9, LOW+1.6, (s*mx, my)) for s in (-1, 1)])
    eye = lambda s, r=0.: pill("y", (12+r, 15.2+r), 9.8+r, 30, 90, (s*EYE[0], EYE[1]))
    add("face", "head", largest(skin.cut(*[eye(s, .15) for s in (-1, 1)], *[look(box((-11.2, -3.6, -19.45), (11.2, 0, 19.45)), s) for s in (-1, 1)]*(L.eyes == "screens"))), colour="skin", module="face", material="shell", note="Mask with two eye openings. Two M2.5 x 8 screws from below.")
    add("face screws", "head", cq.Compound.makeCompound([join(cyl("z", 1.05, LOW+1.6, LOW+9.6, (s*mx, my)), cyl("z", 2.25, LOW, LOW+1.6, (s*mx, my))) for s in (-1, 1)]), "supplier", "metal", density=7.85, module="face", note="2 x M2.5 x 8 self-tapping")
    eyes(add, L, eye, floor)
    features(add, solid)


def look(s, sign):
    """Turn something drawn facing forward at the origin into the right (sign 1) or left eye."""
    return s.rotate(kit.V(0, 0, 0), kit.V(0, 0, 1), -sign*TILT).moved(cq.Location(kit.V(sign*EYE[0], 57.4, EYE[1])))


def eyes(add, L, eye, floor):
    """Two small screens behind black rims, or two printed eyes for a cheaper head."""
    layer = face.solid(-.5).cut(face.solid(2.4))
    screens = L.eyes == "screens"
    for side, s in (("right", 1), ("left", -1)):
        rim = eye(s).intersect(layer)
        if screens:
            rim = rim.cut(look(box((-11.15, -9, -19.4), (11.15, .08, 19.4)), s))
            window = look(pill("y", (8.3, 13.4), 7.9, -20, 30), s)
            add(f"{side} eye rim", "head", largest(rim.cut(window)), colour="ink", module="eyes", material="shell", note="Black rim, glued into the face from behind")
            add(f"{side} eye screen", "head", look(box((-11, -3.4, -19.25), (11, 0, 19.25)), s), "supplier", "ink", mass=6., module="eyes", note="1.47 inch LCD module, 22 x 38.5 mm. Weight assumed, holes not known.", group="electronics")
            add(f"{side} pupil", "head", look(pill("y", (5.1, 11.3), 5., .02, .2), s), "cosmetic", "white", mass=0., module="eyes", note="Drawn on the screen, so it can look around and blink")
        else:
            pupil = pill("y", (5.1, 11.3), 5., 30, 90, (s*EYE[0], EYE[1]))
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
        holder = holder.cut(*[cyl("y", 1.1, 40, 60, (s*19, floor+7)) for s in (-1, 1)], *[cyl("y", 2.1, 48, 60, (s*19, floor+7)) for s in (-1, 1)]).intersect(face.solid(1.8))
        add("eye holder", "head", kit.solid(largest(holder)), module="eyes", note="Both screens drop in from above. Two M2 screws to the head frame.")
        add("eye holder screws", "head", cq.Compound.makeCompound([join(cyl("y", .85, 40.2, 48, (s*19, floor+7)), cyl("y", 1.9, 48, 49.3, (s*19, floor+7))) for s in (-1, 1)]), "supplier", "metal", density=7.85, module="eyes", note="2 x M2 x 8 self-tapping")


def features(add, solid):
    """Nose, smile and freckles as thin inlays, printed in another colour or painted."""
    row = lambda name, shape, colour: add(name, "head", shape.intersect(face.solid(-.25)).cut(solid), "cosmetic", colour, mass=0., module="face", note="Paint, or an inlay in a second colour")
    row("nose", cyl("y", .9, 50, 90, (0, 27)), "ink")
    r, c = 17.6, 30.6
    smile = cyl("y", r+.55, 50, 90, (0, c)).cut(cyl("y", r-.55, 49, 91, (0, c))).intersect(extrude([(0, c), (-11.6, c-19), (11.6, c-19)], "y", 50, 90))
    row("smile", smile, "ink")
    oval = lambda x, z, lean: extrude([(x+1.6*np.cos(v)*np.cos(lean)-2.2*np.sin(v)*np.sin(lean), z+1.6*np.cos(v)*np.sin(lean)+2.2*np.sin(v)*np.cos(lean)) for v in np.arange(24)*np.pi/12], "y", 30, 90)
    row("freckles", cq.Compound.makeCompound([oval(s*x, z, s*lean) for s in (-1, 1) for x, z, lean in ((34.4, 22.3, -.3), (40.8, 23.8, -.1))]), "blush")


# --- hair, ears and bow --------------------------------------------------------

def hair(add, L):
    """Everything behind and on top of the fringe. The fringe itself is front_piece(), drawn in a process of its own."""
    crown = (0, -17)
    back_piece(add, crown)
    ears(add)
    bow(add, crown)


def front_piece(add):
    """The raised hair in front of the parting, the fringe on top of it and the two side locks, in one piece."""
    parting = lambda d: flow("x", -99, 99, [(y+d, z) for y, z in PARTING], (99, 60), (99, 199))
    here = box((-99, SEAM, FRINGE), (99, 99, 199))
    ahead, inside = parting(0), parting(1.8).intersect(here)
    apron = lambda d, top=199: flow("y", 12, 99, [(x-d, z) for x, z in SIDE], [(d-x, z) for x, z in SIDE[::-1]]).intersect(box((-99, 0, 0), (99, 99, top)))
    # Side locks: hollow above the jaw, solid in the tip.
    core = [(31.9, 70), (31.9, 3.4), (29.2, 3.6), (26.6, 6.2), (23, 10), (19, 15), (15.2, 20.4), (12.4, 25.4), (SEAM-1, 40), (SEAM-1, 70)]
    below = box((-99, -99, -9), (99, 99, FRINGE+3))
    locks = [flow("x", *sorted((s*40.6, s*99)), LOCK[:2], *LOCK[2:4], LOCK[4:-1], LOCK[-1]).intersect(below) for s in (-1, 1)]
    cores = [extrude(core, "x", *sorted((s*30, s*99))) for s in (-1, 1)]
    # Regions are joined first and then cut out of a surface once, because crossing two equal or almost equal surfaces takes minutes.
    region = ahead.intersect(here).fuse(*locks)
    fore = cap.solid().intersect(region)
    fore = fore.cut(cap.solid(WALL).intersect(kit.onto(inside, *cores)), cap.solid(WALL+STEP+.5).intersect(kit.onto(here, *cores)))
    rear = bob.solid().intersect(here).cut(ahead, bob.solid(WALL))
    raised = fringe.solid().intersect(apron(0)).intersect(here)
    strands = [cut_along([(s*x, z) for x, z in line], w, "y", 25, 99) for line, w in STRANDS for s in (-1, 1)]
    raised = raised.cut(cap.solid(.8), cq.Compound.makeCompound(strands).cut(fringe.solid(1.05)))
    # A lip closes the gap between the fringe and the forehead.
    lip = box((-56, 31.8, FRINGE), (56, 99, FRINGE+1.5)).intersect(fringe.solid(.4)).cut(face.solid(-.35))
    front = fore.fuse(raised)
    front = front.cut(fringe.solid(1.9).intersect(apron(1.6, 88)))
    front = front.fuse(lip)
    front = front.fuse(rear)
    front = front.cut(face.solid(-.35), hidden(), cyl("x", 1.7, -99, 99, EAR))
    add("hair front", "head", largest(front), colour="hair", module="hair", material="shell", note="Fringe and side locks. Hooks over three tongues of the back piece, and the ears clamp it.")
    painted(add, "fringe lines", cq.Compound.makeCompound(strands).intersect(fringe.solid(.75)).intersect(here).cut(fringe.solid(1.03)))
    painted(add, "parting line", parting(-1).cut(parting(0)).intersect(here).intersect(bob.solid(-.15)).cut(bob.solid(.02)))


def hidden():
    """Space inside the head that the frame's arms need."""
    y, z = EAR
    return join(*[box((min(s*44, s*50.4), y-8, 5), (max(s*44, s*50.4), y+8, z+7)) for s in (-1, 1)])


def tongue(turn, wide, back, front):
    """A block just under the hair where the two pieces meet, turned to the side by an angle."""
    way = np.radians(turn)
    q = bob.leaves((0, SEAM, 62), (np.sin(way), 0, np.cos(way)))
    return box((-wide, back, -WALL-2), (wide, front, 9)).rotate(kit.V(0, 0, 0), kit.V(0, 1, 0), turn).moved(cq.Location(kit.V(q[0], 0, q[2])))


def back_piece(add, crown):
    """The bob with its scalloped hem and flicked corners."""
    # Three tongues start as thicker spots and reach 5 mm under the front piece. They keep the seam closed.
    spots = [tongue(t, 6.5, SEAM-7, SEAM+1) for t in (-48, 0, 48)]
    tongues = [tongue(t, 6, SEAM-1.5, SEAM+5).intersect(bob.solid(WALL+.2)) for t in (-48, 0, 48)]
    # The wall is thicker along the hem, where the cuts between the locks are.
    skin = bob.solid().intersect(box((-99, -99, -9), (99, SEAM, 199))).cut(bob.solid(WALL).intersect(box((-99, -99, 18), (99, 99, 199))).cut(*spots), bob.solid(WALL+.5).intersect(box((-99, -99, -20), (99, 99, 18.5))))
    half = arcs(HEM_BACK)
    hem = flow("y", -99, -36, *half[:-1], half[-1]+[(-x, z) for x, z in half[-1][-2::-1]], *[[(-x, z) for x, z in a[::-1]] for a in half[-2::-1]], (99, -20), (-99, -20))
    sides = flow("x", -99, 99, *arcs(HEM_SIDE), (SEAM+1, -20), (-99, -20)).intersect(box((-99, -99, -20), (99, 99, 60))).cut(box((-38, -99, -20), (38, -30, 60)))
    depth = bob.solid(1.1)
    grooves = [cut_along([(s*x, z) for x, z in line], w, "y", -99, -30) for line, w in BACK for s in (-1, 1)]
    grooves += [cut_along(line, w, "x", *sorted((s*30, s*99))) for line, w in FLANK for s in (-1, 1)]
    lines = [g.cut(bob.solid(1.08)) for g in grooves]
    grooves = [g.cut(depth) for g in grooves]
    tabs = [box((min(s*8, s*18), -99, LOW), (max(s*8, s*18), -35.5, LOW+3)).intersect(bob.solid(.4)) for s in (-1, 1)]
    back = kit.onto(largest(skin.cut(hem, sides, *grooves)), *tabs, *tongues)
    back = back.cut(cyl("x", 1.7, -99, 99, EAR), *[cyl("z", 1.4, -9, 9, (s*13, -40)) for s in (-1, 1)], *[cyl("z", 2.4, -9, LOW+1.6, (s*13, -40)) for s in (-1, 1)], cyl("z", 1.7, 90, 140, crown))
    add("hair back", "head", largest(back), colour="hair", module="hair", material="shell", note="Bob with flicked ends. Clamped by the ears, two M2.5 x 8 screws from below.")
    add("hair screws", "head", cq.Compound.makeCompound([join(cyl("z", 1.05, LOW+1.6, LOW+9.6, (s*13, -40)), cyl("z", 2.25, LOW, LOW+1.6, (s*13, -40))) for s in (-1, 1)]), "supplier", "metal", density=7.85, module="hair", note="2 x M2.5 x 8 self-tapping")
    painted(add, "hem lines", *[g.intersect(bob.solid(.8)).cut(hem, sides) for g in lines])


def painted(add, name, *shapes):
    add(name, "head", cq.Compound.makeCompound([q for s in shapes for q in s.Solids()]), "cosmetic", "ink", mass=0., module="hair", note="The bottom of the grooves, painted dark. Leave it out if you like")


def arcs(points):
    """Split a hem at its notches, so that each lock gets its own smooth curve."""
    p = [tuple(map(float, q)) for q in points]
    notch = [0]+[i for i in range(1, len(p)-1) if p[i][1] > p[i-1][1]+.4 and p[i][1] > p[i+1][1]+.4]+[len(p)-1]
    return [p[a:b+1] if b-a < 3 else smoothed(p[a:b+1], 7) for a, b in zip(notch, notch[1:])]


def dome(d=0.):
    """An ear as a cushion, d inside its surface: (x, radius) turned around the axis of the ear."""
    line = [(76.6, 0), (76.35, 6), (75.6, 12), (74.1, 17), (71.8, 20.9), (68.6, 23.6), (64.8, 25), (60.4, 25.4), (48, 25.4)]
    p = np.array(line, float)
    way = np.gradient(p, axis=0)
    n = np.stack([way[:, 1], -way[:, 0]], 1)/np.linalg.norm(way, axis=1, keepdims=True)
    p = p-d*n
    p[0, 1] = 0
    curve = cq.Workplane("XY").moveTo(*p[0]).spline([tuple(q) for q in p[1:-1]], tangents=[(0, 1), (-1, 0)], includeCurrent=True).lineTo(*p[-1]).lineTo(p[-1][0], 0).close()
    return curve.revolve(360, (0, 0, 0), (1, 0, 0)).val().moved(cq.Location(kit.V(0, *EAR)))


def ears(add):
    ahead = box((40, SEAM, 0), (99, 99, 99))
    behind = box((40, -99, 0), (99, SEAM, 99))
    for side, s in (("right", 1), ("left", -1)):
        whole = dome()
        room = dome(1.6).intersect(cyl("x", 40, 40, 71.7, EAR)).cut(cyl("x", 4.6, 40, 80, EAR))
        disc = whole.cut(bob.solid(-.05).intersect(behind)).cut(cap.solid(-.05).intersect(ahead)).cut(room, cyl("x", 17.6, 73.2, 80, EAR), cyl("x", 1.7, 40, 99, EAR), cyl("x", 3.1, 70.4, 99, EAR))
        screw = join(cyl("x", 1.25, 52.4, 70.4, EAR), cyl("x", 2.85, 70.4, 72.1, EAR))
        line = cyl("x", 17.55, 73.25, 80, EAR).cut(cyl("x", 17.05, 73, 81, EAR)).intersect(dome(.25))
        lid = join(whole.intersect(cyl("x", 17., 73.22, 80, EAR)), cyl("x", 3, 72.3, 73.4, EAR))
        move = (lambda q: q) if s > 0 else mirrored
        add(f"{side} ear", "head", move(largest(disc)), colour="shell", module="ears", material="shell", note="One M3 x 18 screw through the hair into the head frame")
        add(f"{side} ear screw", "head", move(screw), "supplier", "metal", density=7.85, module="ears", note="M3 x 18 self-tapping")
        add(f"{side} ear cap", "head", move(largest(lid)), colour="shell", module="ears", material="shell", note="Presses in over the screw")
        add(f"{side} ear ring", "head", move(largest(line)), "cosmetic", "ink", mass=0., module="ears", note="The groove around the cap, painted dark")


# x, y of the middle, lower and upper edge, half thickness: one wing of the bow from the knot outward.
WING = [(7, -15.6, 118.6, 129.4, 5), (12, -17, 117.4, 132.4, 8), (19, -19.4, 114.6, 137.8, 12), (27, -21.8, 110.4, 143.4, 15), (35, -23.6, 105.4, 148, 16.6), (42, -24.6, 100.8, 150.9, 16.8), (47.4, -25.2, 98.4, 151.8, 15.4), (51.2, -25.6, 99.6, 150.2, 12.8), (53.6, -26, 104.4, 146.2, 9.4), (54.9, -26.2, 112, 140, 5.8), (55.5, -26.4, 119.4, 133.4, 3), (55.7, -26.4, 124, 129.4, 1.2)]


def bow(add, crown):
    """One printed piece that sits on the back of the crown, held by a single screw from inside the hair."""
    def wing(d):
        wires, form = [], curves(WING)
        first, last = WING[0][0]+1.3*d, WING[-1][0]-1.9*d
        for row in WING:
            x = first+(row[0]-WING[0][0])*(last-first)/(WING[-1][0]-WING[0][0])
            y, lo, hi, p = form(x)
            t = (np.arange(24)+.5)*2*np.pi/24
            c, s = np.cos(t), np.sin(t)
            e = d*(1+1.1*((x-first)/(last-first))**6)           # the wall stays thick around the blunt end
            q, p = max((hi-lo)/2-e, .4), max(p-e, .3)
            h = np.sign(c)*np.abs(c)**.86
            v = np.sign(s)*np.abs(s)**.86*(1-.4*min(1, (x-7)/24)*h)     # seen from the side a wing narrows to the front
            h, v = p*h, v*q/np.abs(v).max()
            wires.append(kit.ring_wire([(x, y+a-.16*b, (lo+hi)/2+b) for a, b in zip(h, v)]))
        return cq.Solid.makeLoft(wires, False)
    whole = wing(0)
    # A short crease on either side runs out of the knot.
    crease = cut_along([(8, 122.6), (13, 124), (19, 125), (26, 125.4)], 1.4, "y", -60, 20).cut(wing(.4))
    shell = whole.cut(wing(1.25), crease)
    knot = cq.Workplane(obj=box((-10.2, -25.6, 112), (10.2, -8.8, 132.4))).edges("|Y").fillet(5).edges("|X").fillet(3).val()
    body = kit.onto(knot, shell, mirrored(shell)).cut(bob.solid(-.12)).cut(cyl("z", 1.25, 100, 129.6, crown))
    add("bow", "head", largest(body), colour="bow", module="bow", material="shell", note="Comes off with one screw")
    add("bow screw", "head", join(cyl("z", 1.25, 119.3, 129.3, crown), cyl("z", 2.85, 117.7, 119.3, crown)), "supplier", "metal", density=7.85, module="bow", note="M3 x 10 from inside the hair")
