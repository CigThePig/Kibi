"""What turns in a hand: its joints, how they follow the one servo, and the room its digits need. The body, the fit check, the page and the simulator files all ask here.

    joints(kind)        everything that turns in a right hand. mirrored() makes it a left one
    angles(turn)        every joint for an angle of the spool, while nothing is in the way
    everywhere(word)    the poses that a digit can be in, for an outline around all of them

The fingers are closed during the trials of the whole body and count there as bolted on. The outlines hold every other pose of theirs too, so
a hand may open, close or point at any moment of a trial without coming nearer to the body than the trial says.
"""
import functools

import numpy as np

from hands import E, F, ORIGIN, PASSIVE, SPEC, T, polar
from mechanism import Hand

DIGITS = {"index": ("index1", "index2", "indexwire"), "fingers": ("fingers1", "fingers2", "fingerswire"), "thumb": ("thumb",)}
INSIDE = ("spool", "drum")                                      # turn inside the palm and never come out
LINKS = (*INSIDE, *(n for v in DIGITS.values() for n in v))
CLOSED, OPEN, POINT = 0., float(E["open_deg"]), float(E["point_deg"])      # deg of the spool
STEP = 5.                                                       # deg between two poses of an outline. Between them a fingertip bulges out by 0.02 mm


@functools.lru_cache(maxsize=1)
def model():
    return Hand()


def moves(kind):
    """Does this kind of hand have fingers that move?"""
    return kind not in ("mitten", *PASSIVE)


def angles(turn, **stuck):
    """{joint: deg} for one angle of the spool. stuck=dict(index=20) says that something keeps the index at 20 deg."""
    return {k: float(v) for k, v in model().angles(float(turn), **stuck).items()}


@functools.lru_cache(maxsize=1)
def _joints():
    h, back, y = model(), (0., -1., 0.), (0., 1., 0.)
    top, w, k = h.close, polar(F["wire_palm"]), F["knuckle"]
    far = [float(np.degrees(np.asarray(v).max())) for v in (h.q, h.p, h.fold(h.q))]
    rest, turn, out = angles(CLOSED), (POINT, OPEN), []
    for word in ("index", "fingers"):
        out += [(f"{word}_knuckle", "forearm", f"{word}1", ORIGIN[f"{word}1"], y, (0., far[0])), (f"{word}_middle", f"{word}1", f"{word}2", ORIGIN[f"{word}2"], y, (0., far[1])),
                (f"{word}_wire", "forearm", f"{word}wire", (k[0]+w[0], 0., k[1]+w[1]), y, (0., far[2]))]
    out += [("thumb", "forearm", "thumb", ORIGIN["thumb"], (1., 0., 0.), (0., float(T["open_deg"]))), ("spool", "forearm", "spool", ORIGIN["spool"], back, turn), ("drum", "spool", "drum", (0., 0., 0.), back, (0., -POINT-float(E["lost_deg"])))]
    return tuple((*r, rest[r[0]]) for r in out)


def joints(kind):
    """(name, parent, child, place in the frame of the parent, axis, limits in deg, angle while closed) of everything that turns in a right hand. The palm is part of the forearm, or of the hand where the arm has a wrist."""
    return list(_joints()) if moves(kind) else []


def mirrored(at, axis):
    """Place and axis of a joint on the left side. A turn that opens the right hand opens the left one too."""
    return (-at[0], at[1], at[2]), (axis[0], -axis[1], -axis[2])


def carrier(link):
    """The link of the arm that a link belongs to: the forearm for everything that turns in a hand, and for the whole hand where a wrist turns it. The gears of an arm belong to what holds their servo."""
    side, _, piece = link.rpartition("_")
    return f"{side}_forearm" if piece in (*LINKS, "hand", "wristgear") else f"{side}_upper" if piece in ("rollgear", "elbowgear") else link


def everywhere(word):
    """Angles of the joints of a digit, or of nothing for what stays inside the palm, in steps over all it can do."""
    h = model()
    if word == "thumb":
        return [dict(thumb=float(t)) for t in np.append(np.arange(0, T["open_deg"], STEP), T["open_deg"])]
    if word in DIGITS:
        q = np.append(np.arange(0, F["close_deg"], STEP), F["close_deg"])
        return [{f"{word}_knuckle": float(a), f"{word}_middle": float(b), f"{word}_wire": float(c)} for a, b, c in zip(q, np.degrees(h.outer(np.radians(q))), np.degrees(h.fold(np.radians(q))))]
    return [{}]


def currents():
    """What one hand servo takes in A: off without pulses, holding the hand open, moving it, and blocked. From the maker's figures and the torque worked out in mechanism.py, on a straight line between no load and stall."""
    h = model()
    m, stall = h.servo["motor"], h.servo["stall"]
    at = lambda torque: m["idle_a"]+m["no_load_a"]+(m["stall_a"]-m["no_load_a"])*min(torque/stall, 1.)
    return dict(off=m["idle_a"], holding=round(at(h.share(0)*h.servo["rated"])-m["no_load_a"], 3), moving=round(at(h.share(1)*h.servo["rated"]), 3), jammed=m["stall_a"])


GESTURES = {k: v for k, v in SPEC["gestures"].items() if k != "note"}
