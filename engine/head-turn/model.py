"""Kibi head, arm, shoulder cover and placeholder keep-outs. Shoulder frame, mm and degrees.

The head is a convex prism. Its cross-section is the original box with the two lower side
edges chamfered. Every distance is measured between centrelines in the head frame, so the
cut turns with the head and round parts only subtract their radius afterwards.
"""
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

PAIRS = ("head-arm", "head-cover", "ear-arm", "ear-cover", "cable-arm", "cable-cover")
BARE = PAIRS[:2]


@dataclass(frozen=True)
class Head:
    size: tuple                 # width x, depth y, height z
    relief: float = 0.          # vertical depth of the cut at the side face
    width_per_depth: float = 2.

    def __post_init__(self):
        w, _, h = self.size
        if not 0 <= self.relief < h/2 or not 0 <= self.cut_width < w/2:
            raise ValueError("Cut must stay within its own quarter of the head")

    @property
    def cut_width(self):
        return self.relief*self.width_per_depth

    @property
    def section(self):
        """Counterclockwise (x, z) corners about the head centre."""
        x, z, r, c = self.size[0]/2, self.size[2]/2, self.relief, self.cut_width
        if not r:
            return ((-x, -z), (x, -z), (x, z), (-x, z))
        return ((-x+c, -z), (x-c, -z), (x, -z+r), (x, z), (-x, z), (-x, -z+r))

    @property
    def vertices(self):
        y = self.size[1]/2
        return np.array([(x, s*y, z) for s in (-1, 1) for x, z in self.section])

    @property
    def edges(self):
        v, n = self.vertices, len(self.section)
        i = np.arange(n)
        start = np.concatenate([i, i+n, i])
        end = np.concatenate([(i+1) % n, (i+1) % n+n, i+n])
        return v[start], v[end]

    @property
    def planes(self):
        """Outward normals and offsets. Inside is normal @ p <= offset."""
        s = np.array(self.section)
        d = np.roll(s, -1, 0)-s
        n = np.stack([d[:, 1], 0*d[:, 0], -d[:, 0]], 1)/np.hypot(*d.T)[:, None]
        offset = n[:, 0]*s[:, 0]+n[:, 2]*s[:, 1]
        y = self.size[1]/2
        return np.vstack([n, [0, 1, 0], [0, -1, 0]]), np.append(offset, [y, y])

    @property
    def removed_mm3(self):
        return self.relief*self.cut_width/2*self.size[1]*2


@dataclass(frozen=True)
class Shape:
    """One rigid geometry. Edge and overhang locate the head relative to the shoulder pivot."""
    head: Head
    edge: float
    overhang: float
    length: float
    forward: float = 0.     # head axis ahead of the arm plane. The study assumes zero.

    @property
    def center(self):
        return np.array([self.overhang-self.head.size[0]/2, self.forward, self.edge+self.head.size[2]/2])


@dataclass(frozen=True)
class Radii:
    arm: float
    cover: float
    ear: float
    cable: float

    def of(self, pair):
        return sum(getattr(self, p) for p in pair.split("-") if p != "head")


def segments(a, b, c, d):
    """Closest points between segments ab and cd. Broadcasts and handles zero lengths."""
    u, v, w = b-a, d-c, a-c
    uu, vv, uv = (u*u).sum(-1), (v*v).sum(-1), (u*v).sum(-1)
    uw, vw = (u*w).sum(-1), (v*w).sum(-1)
    safe_uu, safe_vv = np.where(uu > 0, uu, 1.), np.where(vv > 0, vv, 1.)
    det = uu*vv-uv*uv
    parallel = det <= 1e-12*uu*vv
    s = np.where(parallel, 0., np.clip((uv*vw-vv*uw)/np.where(parallel, 1., det), 0, 1))
    t = np.where(vv > 0, np.clip((uv*s+vw)/safe_vv, 0, 1), 0.)
    # Clamping t can move the best s.
    s = np.where(uu > 0, np.clip((uv*t-uw)/safe_uu, 0, 1), 0.)
    p, q = a+s[..., None]*u, c+t[..., None]*v
    return np.sqrt(((p-q)**2).sum(-1)), p, q


def point_head(head, p):
    """Distance and nearest point. The prism separates into a polygon distance and a slab."""
    corners = np.array(head.section)
    x = p[..., [0, 2]]
    best, near = np.full(p.shape[:-1], np.inf), np.zeros(x.shape)
    inside = np.ones(p.shape[:-1], bool)
    for a, b in zip(corners, np.roll(corners, -1, 0)):
        d = b-a
        t = np.clip(((x-a)@d)/(d@d), 0, 1)
        q = a+t[..., None]*d
        r = ((x-q)**2).sum(-1)
        near = np.where((r < best)[..., None], q, near)
        best = np.minimum(best, r)
        inside &= d[0]*(x[..., 1]-a[1])-d[1]*(x[..., 0]-a[0]) >= 0
    near = np.where(inside[..., None], x, near)
    y = np.clip(p[..., 1], -head.size[1]/2, head.size[1]/2)
    q = np.stack([near[..., 0], y, near[..., 1]], -1)
    return np.sqrt(((p-q)**2).sum(-1)), q


def segment_head(head, a, b):
    """Centreline distance to the solid head. Zero when the segment enters it."""
    d0, q0 = point_head(head, a)
    d1, q1 = point_head(head, b)
    first = d0 <= d1
    best, p, q = np.where(first, d0, d1), np.where(first[..., None], a, b), np.where(first[..., None], q0, q1)
    for c, d in zip(*head.edges):
        dist, pp, qq = segments(a, b, c, d)
        closer = dist < best
        best = np.where(closer, dist, best)
        p, q = (np.where(closer[..., None], i, j) for i, j in ((pp, p), (qq, q)))
    # Slab clipping finds the only remaining case, a segment passing through a face.
    normal, offset = head.planes
    into, height = (b-a)@normal.T, a@normal.T-offset
    with np.errstate(divide="ignore", invalid="ignore"):
        at = np.where(into != 0, -height/into, 0.)
    enter = np.where(into < 0, at, 0.).max(-1)
    leave = np.where(into > 0, at, 1.).min(-1)
    crosses = (np.maximum(enter, 0) < np.minimum(leave, 1)) & ~((into == 0) & (height > 0)).any(-1)
    mid = a+((np.maximum(enter, 0)+np.minimum(leave, 1))/2)[..., None]*(b-a)
    best = np.where(crosses, 0., best)
    return best, np.where(crosses[..., None], mid, p), np.where(crosses[..., None], mid, q)


@dataclass(frozen=True)
class Keepouts:
    """Placeholder centrelines. The cable's torso anchor is fixed to the body."""
    ear: tuple = None           # two points in the head frame, z from the lower edge
    cable_head: tuple = None    # head frame, z from the lower edge
    cable_torso: tuple = None   # body frame, x from the yaw axis, z from the pivot


@lru_cache(None)
def keepouts(spec_text, head_width):
    import json
    spec = json.loads(spec_text)
    e, c = spec["ear"], spec["cable"]
    x = head_width/2+e["outside_side_face_mm"]
    return Keepouts(tuple((x, e["forward_mm"], e[k]) for k in ("axis_from_mm", "axis_to_mm")),
                    tuple(c["head_anchor_mm"]), tuple(c["torso_anchor_mm"]))


def lines(shape, arm, yaw, keep=None):
    """Every moving centreline in head coordinates."""
    a, y = np.radians(arm), np.radians(yaw)
    c, s = np.cos(y), np.sin(y)
    x, f, z = shape.center
    start = np.stack([-x*c-f*s, x*s-f*c, np.full_like(c, -z)], -1)
    reach = shape.length*np.sin(a)
    end = start+np.stack([reach*c, -reach*s, -shape.length*np.cos(a)], -1)
    result = {"arm": (start, end), "cover": (start, start)}
    if keep:
        low = shape.head.size[2]/2
        result["ear"] = tuple(np.array(p)-(0, 0, low) for p in keep.ear)
        tx, ty, tz = keep.cable_torso
        torso = np.stack([tx*c+ty*s, ty*c-tx*s, np.full_like(c, tz-z)], -1)
        result["cable"] = (np.array(keep.cable_head)-(0, 0, low), torso)
    return result


def measure(shape, pair, arm, yaw, keep=None):
    """Centreline distance and both closest points in head coordinates."""
    arm, yaw = np.broadcast_arrays(np.asarray(arm, float), np.asarray(yaw, float))
    line = lines(shape, arm, yaw, keep if not pair.startswith("head") else None)
    one, two = pair.split("-")
    if one == "head":
        if two == "cover":
            d, q = point_head(shape.head, line["cover"][0])
            return d, line["cover"][0], q
        return segment_head(shape.head, *line["arm"])
    d, p, q = segments(*line[two], *line[one])
    return d, p, q


def to_shoulder(shape, yaw, points):
    y = np.radians(yaw)
    c, s = np.cos(y), np.sin(y)
    x, yy, z = points[..., 0], points[..., 1], points[..., 2]
    return np.stack([c*x-s*yy, s*x+c*yy, z+0*c], -1)+shape.center


def travel_rates(shape, pair, keep=None):
    """Largest possible centreline speed in mm per radian of arm lift and head yaw.

    Head features use their actual furthest corner from the yaw axis. The torso end of a
    cable is fixed, so no point on the cable outruns its head anchor.
    """
    one, two = pair.split("-")
    lift = shape.length if two == "arm" else 0.
    if one == "head":
        turn = np.hypot(*shape.head.vertices[:, :2].T).max()
    elif one == "ear":
        turn = max(np.hypot(*p[:2]) for p in keep.ear)
    else:
        turn = np.hypot(*keep.cable_head[:2])
    return float(lift), float(turn)


def landmarks(shape, transform=lines):
    """Independent trigonometry for axis signs. Call before trusting a kernel."""
    arm, yaw = np.array([0., 90, 120, 120]), np.array([0., 0, 0, 26])
    start, end = transform(shape, arm, yaw)["arm"]
    tip = to_shoulder(shape, yaw, end)
    want = [(0, 0, -shape.length), (shape.length, 0, 0)]
    want += [(shape.length*np.sqrt(3)/2, 0, shape.length/2)]*2
    rim = to_shoulder(shape, np.array([26.]), np.array([[shape.head.size[0]/2, 0, 0.]]))[0]
    x = shape.center[0]+shape.head.size[0]/2*np.cos(np.radians(26))
    if (np.abs(tip-want).max() > 1e-9 or abs(to_shoulder(shape, yaw, start)).max() > 1e-9
            or abs(rim[0]-x) > 1e-9 or not rim[1] > 0):
        raise ValueError("Axis landmark mismatch. A joint is reversed or mislabelled")


def body_frame(size, edge, overhang, length, radius, target, reference):
    """What moving the pivot and the head costs in the body frame."""
    half = size[0]/2-overhang
    ref = size[0]/2-reference["overhang_mm"]
    return dict(pivot_from_centre_mm=half, shoulder_span_mm=2*half, span_change_mm=2*(half-ref),
                side_reach_from_centre_mm=half+length+radius,
                peak_reach_from_centre_mm=half+length*np.sin(np.radians(target))+radius,
                height_change_mm=edge-reference["edge_mm"])
