"""Shapes that the drawn body is made of: smooth shells, plates and a way to put them somewhere. Lengths in mm."""
import math
from pathlib import Path
import sys

import cadquery as cq
import numpy as np

WHOLE = Path(__file__).resolve().parents[1]/"whole-body"
if str(WHOLE) not in sys.path:
    sys.path.append(str(WHOLE))
from cad import sd          # noqa: E402  the drawing helpers of the other bodies

V = cq.Vector
box, cyl, ring, extrude, join, cone = sd.box, sd.cyl, sd.ring, sd.extrude, sd.join, sd.cone
FAR = 400.


def at(shape, x=0., y=0., z=0.):
    return shape.moved(cq.Location(V(float(x), float(y), float(z))))


def placed(shape, origin=(0, 0, 0), x=(1, 0, 0), z=(0, 0, 1)):
    """A shape whose own X and Z axes point along x and z."""
    return shape.moved(cq.Location(cq.Plane(V(*map(float, origin)), V(*map(float, x)), V(*map(float, z)))))


def mirrored(shape):
    """The left version of a right part."""
    return shape.mirror("YZ")


def both(shape):
    return [shape, mirrored(shape)]


def outline(a, front, back, power=2.4, count=28):
    """Points of a rounded section: a is half the width, front and back are Y. power 2 is an ellipse, more is boxier."""
    mid, b = (front+back)/2, (front-back)/2
    t = (np.arange(count)+.5)*2*math.pi/count
    c, s = np.cos(t), np.sin(t)
    return np.stack([a*np.sign(c)*np.abs(c)**(2/power), mid+b*np.sign(s)*np.abs(s)**(2/power)], 1)


def ring_wire(points):
    """A smooth closed curve through 3D points. Every curve gets the same even parameters, or a loft through many of them turns into a huge surface."""
    n = len(points)
    return cq.Wire.assembleEdges([cq.Edge.makeSpline([V(*map(float, p)) for p in points], periodic=True, parameters=[i/n for i in range(n+1)])])


def loft(rows, power=2.4, count=20, x=0.):
    """Smooth solid through sections (z, half width, front, back) or (z, half width, front, back, power)."""
    wires = []
    for z, a, front, back, *own in rows:
        wires.append(ring_wire([(q[0]+x, q[1], z) for q in outline(a, front, back, own[0] if own else power, count)]))
    return cq.Solid.makeLoft(wires, False)


def prism(points, axis, a, b, r=0.):
    """A polygon pulled along an axis, with its long edges rounded."""
    s = extrude(points, axis, a, b)
    return cq.Workplane(obj=s).edges(f"|{axis.upper()}").fillet(r).val() if r else s


def onto(shell, *more):
    """Join parts to a smooth shell without the clean-up that join() does. Drilling a cleaned smooth shell takes the CAD kernel a hundred times longer."""
    return shell.fuse(*more)


def pill(axis, half, r, a, b, centre=(0., 0.)):
    """A rounded rectangle pulled along an axis. half gives the two half sizes in the order of the other two axes."""
    (p, q), (u, v) = half, centre
    return prism([(u-p, v-q), (u+p, v-q), (u+p, v+q), (u-p, v+q)], axis, a, b, min(r, p-.01, q-.01))


def head_of(kind, axis, top, sign, at_=(0, 0)):
    """The head of a screw that sits on a face at top and sticks out along sign."""
    r, h = kind
    return cyl(axis, r, *sorted((top, top+sign*h)), at_)


def solid(shape):
    """One valid solid, or a clear complaint."""
    parts = shape.Solids()
    if len(parts) != 1 or not parts[0].isValid():
        raise ValueError(f"Expected one sound solid and got {len(parts)}")
    return parts[0]


def largest(shape):
    """The biggest piece, for cuts that leave crumbs behind."""
    return max(shape.Solids(), key=lambda s: s.Volume())


FINE, TURN = .03, .15                                           # mm and rad between a mesh and the drawn surface


def mesh(shape):
    """(points, triangles) of a CAD shape with the points of neighbouring faces merged, so every solid is one closed surface."""
    points, faces, n = [], [], 0
    for s in shape.Solids():
        p, f = s.tessellate(FINE, TURN)
        p, f = np.array([q.toTuple() for q in p]), np.array(f)
        _, first, same = np.unique(np.round(p, 5), axis=0, return_index=True, return_inverse=True)
        f = same.ravel()[f]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
        points.append(p[first])
        faces.append(f+n)
        n += len(first)
    return np.concatenate(points), np.concatenate(faces)
