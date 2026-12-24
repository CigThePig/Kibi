"""Signed distance between rounded convex parts, and its lower bound between samples. Lengths in mm.

A part is a convex polyhedron, a segment or a point, inflated by a radius. Separated cores are measured
exactly from vertex-face and edge-edge pairs. Overlapping cores return minus the smallest separating move.
"""
from dataclasses import dataclass, field
import numpy as np

ROUNDING = 1e-9


@dataclass
class Shape:
    """Vertices, edges and outward planes in the frame of the link that carries it."""
    v: np.ndarray
    e: np.ndarray            # index pairs
    n: np.ndarray            # plane normals, may be empty
    o: np.ndarray            # plane offsets
    r: float = 0.
    centre: np.ndarray = field(init=False)
    reach: float = field(init=False)

    def __post_init__(self):
        self.centre = (self.v.min(0)+self.v.max(0))/2
        self.reach = float(np.linalg.norm(self.v-self.centre, axis=1).max())+self.r

    def mirrored(self):
        flip = np.array([-1., 1., 1.])
        return Shape(self.v*flip, self.e, self.n*flip if len(self.n) else self.n, self.o, self.r)

    def moved(self, by):
        by = np.asarray(by, float)
        return Shape(self.v+by, self.e, self.n, self.o+self.n@by if len(self.n) else self.o, self.r)


def loft(low, high, r=0.):
    """Convex solid between two matching counterclockwise-or-clockwise polygons given as 3D points."""
    low, high = np.asarray(low, float), np.asarray(high, float)
    k = len(low)
    v = np.vstack([low, high])
    i = np.arange(k)
    j = (i+1) % k
    e = np.concatenate([np.stack([i, j], 1), np.stack([i+k, j+k], 1), np.stack([i, i+k], 1)])
    middle = v.mean(0)
    faces = [low[:3], high[:3]]+[np.array([low[a], low[b], high[a]]) for a, b in zip(i, j)]
    n, o = [], []
    for f in faces:
        d = np.cross(f[1]-f[0], f[2]-f[0])
        d = d/np.linalg.norm(d)
        c = d@f[0]
        if d@middle > c:
            d, c = -d, -c
        n.append(d), o.append(c)
    n, o = np.array(n), np.array(o)
    if (v@n.T-o).max() > 1e-9:
        raise ValueError("The solid is not convex")
    return Shape(v, e, n, o, r)


def prism(polygon, axis, a, b, r=0.):
    """Extrude a 2D polygon along x, y or z. Coordinates keep their right-handed order."""
    k = "xyz".index(axis)
    rest = [i for i in range(3) if i != k]
    def place(h):
        p = np.zeros((len(polygon), 3))
        p[:, rest], p[:, k] = polygon, h
        return p
    return loft(place(a), place(b), r)


def box(lo, hi, r=0.):
    lo, hi = np.asarray(lo, float)+r, np.asarray(hi, float)-r
    if (hi <= lo).any():
        raise ValueError(f"Empty box {lo} {hi}")
    return prism([(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])], "z", lo[2], hi[2], r)


def capsule(a, b, r):
    return Shape(np.array([a, b], float), np.array([[0, 1]]), np.zeros((0, 3)), np.zeros(0), r)


def ball(a, r):
    return Shape(np.array([a], float), np.zeros((0, 2), int), np.zeros((0, 3)), np.zeros(0), r)


def disc(radius, sides=12, centre=(0, 0), keep=None):
    """A polygon that encloses a circle, optionally clipped to keep(point) >= 0 along one axis.

    keep is (axis, limit, sign). The polygon overstates the radius by at most 1/cos(pi/sides)-1.
    """
    t = (np.arange(sides)+.5)*2*np.pi/sides
    p = np.stack([np.cos(t), np.sin(t)], 1)*radius/np.cos(np.pi/sides)+centre
    if keep:
        axis, limit, sign = keep
        out = []
        for a, b in zip(p, np.roll(p, -1, 0)):
            ia, ib = sign*(a[axis]-limit) >= 0, sign*(b[axis]-limit) >= 0
            if ia:
                out.append(a)
            if ia != ib:
                s = (limit-a[axis])/(b[axis]-a[axis])
                out.append(a+s*(b-a))
        p = np.array(out)
    return p


def _segments(a, b, c, d):
    u, v, w = b-a, d-c, a-c
    uu, vv, uv = (u*u).sum(-1), (v*v).sum(-1), (u*v).sum(-1)
    uw, vw = (u*w).sum(-1), (v*w).sum(-1)
    det = uu*vv-uv*uv
    flat = det <= 1e-12*uu*vv
    s = np.where(flat, 0., np.clip((uv*vw-vv*uw)/np.where(flat, 1., det), 0, 1))
    t = np.clip((uv*s+vw)/vv, 0, 1)
    s = np.clip((uv*t-uw)/uu, 0, 1)
    p, q = a+s[..., None]*u, c+t[..., None]*v
    return ((p-q)**2).sum(-1), p, q


def _points_faces(points, shape):
    """Distance from points to faces they project onto. Infinite elsewhere."""
    h = points@shape.n.T-shape.o                                # T, points, faces
    foot = points[..., None, :]-h[..., None]*shape.n            # T, points, faces, 3
    inside = (foot@shape.n.T <= shape.o+1e-9).all(-1)
    return np.where(inside & (h >= 0), h, np.inf), foot


def floor(a, b, ra, pa, rb, pb):
    """A quick lower bound on the gap, from the faces of both parts used as separating planes."""
    r = np.einsum("tji,tjk->tik", ra, rb)
    p = np.einsum("tji,tj->ti", ra, pb-pa)
    low = np.linalg.norm(np.einsum("tij,j->ti", r, b.centre)+p-a.centre, axis=1)-a.reach-b.reach+a.r+b.r
    if len(a.n):
        # Lowest point of b along each normal of a.
        low = np.maximum(low, (np.einsum("fi,tij,kj->tfk", a.n, r, b.v).min(2)+p@a.n.T-a.o).max(1))
    if len(b.n):
        local = np.einsum("tji,kj->tki", r, a.v)-np.einsum("tji,tj->ti", r, p)[:, None]
        low = np.maximum(low, ((local@b.n.T).min(1)-b.o).max(1))
    return low-a.r-b.r


def measure(a, b, ra, pa, rb, pb, witness=False, below=None):
    """Gap for each pose. Rotations are (T, 3, 3) and positions (T, 3), link to body.

    With below, a pose already proven at least that far apart returns its lower bound instead of the exact gap.
    """
    if below is not None and len(ra):
        low = floor(a, b, ra, pa, rb, pb)
        k = np.flatnonzero(low < below)
        if len(k):
            low[k] = measure(a, b, ra[k], pa[k], rb[k], pb[k])
        return low
    # Work in the frame of a.
    r = np.einsum("tji,tjk->tik", ra, rb)
    p = np.einsum("tji,tj->ti", ra, pb-pa)
    vb = np.einsum("tij,kj->tki", r, b.v)+p[:, None]
    va = np.broadcast_to(a.v, (len(vb),)+a.v.shape)
    count = len(vb)
    best = np.full(count, np.inf)
    one, two = np.zeros((count, 3)), np.zeros((count, 3))
    rows = np.arange(count)

    def offer(d2, x, y):
        nonlocal best, one, two
        k = d2.reshape(count, -1).argmin(1)
        d = d2.reshape(count, -1)[rows, k]
        better = d < best
        best = np.where(better, d, best)
        if witness:
            x = np.broadcast_to(x, d2.shape+(3,)).reshape(count, -1, 3)[rows, k]
            y = np.broadcast_to(y, d2.shape+(3,)).reshape(count, -1, 3)[rows, k]
            one, two = np.where(better[:, None], x, one), np.where(better[:, None], y, two)

    if len(a.n):
        h, foot = _points_faces(vb, a)
        offer(h**2, foot, vb[:, :, None])
    if len(b.n):
        local = np.einsum("tji,tkj->tki", r, va-p[:, None])
        h, foot = _points_faces(local, b)
        if witness:
            foot = np.einsum("tij,tkfj->tkfi", r, foot)+p[:, None, None]
        offer(h**2, va[:, :, None], foot)
    if len(a.e) and len(b.e):
        d2, x, y = _segments(a.v[a.e[:, 0]][None, :, None], a.v[a.e[:, 1]][None, :, None],
                             vb[:, b.e[:, 0]][:, None], vb[:, b.e[:, 1]][:, None])
        offer(d2, x, y)
    elif len(a.e) or len(b.e):
        lines, dots = (a.v[a.e][None], vb) if len(a.e) else (vb[:, b.e], va)
        c, d = lines[..., 0, :][:, :, None], lines[..., 1, :][:, :, None]
        w = dots[:, None]
        s = np.clip(((w-c)*(d-c)).sum(-1)/((d-c)**2).sum(-1), 0, 1)
        q = c+s[..., None]*(d-c)
        offer(((q-w)**2).sum(-1), *((q, w) if len(a.e) else (w, q)))
    else:
        offer(((va[:, :, None]-vb[:, None])**2).sum(-1), va[:, :, None], vb[:, None])
    gap = np.sqrt(best)

    # Any separating direction proves the cores apart. Only undecided poses need the edge pairs.
    if len(a.n) or len(b.n):
        apart = np.full(count, -np.inf)
        if len(a.n):
            apart = np.maximum(apart, ((vb@a.n.T).min(1)-a.o).max(1))
        if len(b.n):
            nb = np.einsum("tij,kj->tki", r, b.n)
            low = np.einsum("vj,tkj->tkv", a.v, nb).min(2)
            apart = np.maximum(apart, (low-b.o-np.einsum("tkj,tj->tk", nb, p)).max(1))
        open_ = np.flatnonzero(apart <= 0)
        if len(open_) and len(a.e) and len(b.e):
            ea = np.unique(np.round(_directions(a), 9), axis=0)
            eb = np.einsum("tij,kj->tki", r[open_], np.unique(np.round(_directions(b), 9), axis=0))
            axis = np.cross(ea[None, :, None], eb[:, None]).reshape(len(open_), -1, 3)
            size = np.linalg.norm(axis, axis=-1, keepdims=True)
            axis = np.divide(axis, size, out=np.zeros_like(axis), where=size > 1e-9)
            sa, sb = np.einsum("vj,tkj->tkv", a.v, axis), np.einsum("tvj,tkj->tkv", vb[open_], axis)
            gapped = np.maximum(sb.min(2)-sa.max(2), sa.min(2)-sb.max(2))
            gapped = np.where(size[..., 0] > 1e-9, gapped, -np.inf)
            apart[open_] = np.maximum(apart[open_], gapped.max(1))
        gap = np.where(apart <= 0, apart, gap)
    gap = gap-a.r-b.r
    if not witness:
        return gap
    # Move the witnesses from the cores to the surfaces, then into the body frame.
    d = two-one
    size = np.linalg.norm(d, axis=1, keepdims=True)
    d = np.divide(d, size, out=np.zeros_like(d), where=size > 1e-12)
    back = lambda x: np.einsum("tij,tj->ti", ra, x)+pa
    return gap, back(one+a.r*d), back(two-b.r*d)


def _directions(shape):
    d = shape.v[shape.e[:, 1]]-shape.v[shape.e[:, 0]]
    d = d/np.linalg.norm(d, axis=1, keepdims=True)
    lead = np.argmax(abs(d) > 1e-9, axis=1)
    return d*np.sign(d[np.arange(len(d)), lead])[:, None]
