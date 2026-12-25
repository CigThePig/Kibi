"""Smooth closed shapes described by one outline for each height, with true offsets, so a shell keeps its thickness all around. Lengths in mm."""
import cadquery as cq
import numpy as np
from scipy.interpolate import PchipInterpolator

import kit

AROUND = 240                                                    # points around an outline while calculating


class Shape:
    """outline(z, t) gives points (x, y) of the surface at height z, with t in radians around it. sections are the heights the CAD surface runs through."""

    def __init__(self, outline, sections, points=44):
        self.outline, self.sections, self.points = outline, np.asarray(sections, float), points
        lo, hi = self.sections[0], self.sections[-1]
        t = np.arange(AROUND)*2*np.pi/AROUND-np.pi/2            # starts in the middle of the back, so both halves get mirrored points
        z = np.unique(np.concatenate([np.linspace(lo-6, hi, 260), hi-np.geomspace(.01, 6, 60)]))
        self.z = z
        self.grid = np.stack([np.column_stack([outline(min(h, hi), t), np.full(AROUND, h)]) for h in z])
        up = np.gradient(self.grid, z, axis=0)
        along = (np.roll(self.grid, -1, 1)-np.roll(self.grid, 1, 1))/2
        n = np.cross(along, up)
        self.normal = n/np.linalg.norm(n, axis=2, keepdims=True)
        self.cache = {}

    def at(self, z, d=0.):
        """The outline at height z of the surface d mm further in, with evenly spaced points."""
        p = self.grid-d*self.normal
        q = np.empty((AROUND, 2))
        for i in range(AROUND):
            h = np.maximum.accumulate(p[:, i, 2]+np.arange(len(self.z))*1e-9)
            q[i] = [np.interp(z, h, p[:, i, k]) for k in (0, 1)]
        q = np.concatenate([q, q[:1]])
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))])
        even = np.linspace(0, s[-1], self.points+1)[:-1]
        return np.stack([np.interp(even, s, q[:, k]) for k in (0, 1)], 1)

    def solid(self, d=0., low=None, high=None):
        """The body inside the surface, d mm further in. low and high move its flat ends."""
        key = (d, low, high)
        if key not in self.cache:
            lo, hi = self.sections[0], self.sections[-1]
            a, b = lo if low is None else low, hi-(d if high is None else 0) if high is None else high
            z = self.sections if low is None and high is None and not d else a+(self.sections-lo)*(b-a)/(hi-lo) if high is None and low is None else np.unique([a, *[h for h in self.sections if a+.8 < h < b-.8], b])
            self.cache[key] = cq.Solid.makeLoft([kit.ring_wire([(x, y, h) for x, y in self.at(h, d)]) for h in z], False)
        return self.cache[key]

    def section(self, z):
        """Half width, front and back at one height."""
        p = self.outline(z, np.arange(AROUND)*2*np.pi/AROUND)
        return p[:, 0].max(), p[:, 1].max(), p[:, 1].min()

    def front(self, x, z):
        """Y of the front of the surface."""
        p = self.outline(z, np.linspace(0, np.pi, 721))
        k = np.argsort(p[:, 0])
        return float(np.interp(x, p[k, 0], p[k, 1]))

    def leaves(self, start, way):
        """Where a line from a point inside leaves the surface."""
        lo, hi = 0., 120.
        for _ in range(40):
            r = (lo+hi)/2
            x, y, z = np.asarray(start)+r*np.asarray(way)
            inside = z <= self.sections[-1]
            if inside:
                p = self.outline(max(z, self.sections[0]), np.arange(AROUND)*2*np.pi/AROUND)
                mid = p.mean(0)
                a = np.arctan2(p[:, 1]-mid[1], p[:, 0]-mid[0])
                k = np.argsort(a)
                edge = np.interp(np.arctan2(y-mid[1], x-mid[0]), a[k], np.hypot(*(p-mid).T)[k], period=2*np.pi)
                inside = np.hypot(x-mid[0], y-mid[1]) < edge
            lo, hi = (r, hi) if inside else (lo, r)
        return np.asarray(start)+lo*np.asarray(way)


def curves(rows):
    """Smooth curves through a table whose first column is the height. They never swing past the numbers in it. Returns one function for all columns."""
    rows = np.asarray(rows, float)
    f = PchipInterpolator(rows[:, 0], rows[:, 1:], extrapolate=False)
    return lambda z: f(np.clip(z, rows[0, 0], rows[-1, 0]))


def rounded(a, front, back, power, t):
    """Points of a rounded section. power 2 is an ellipse, more is boxier."""
    mid, b = (front+back)/2, (front-back)/2
    c, s = np.cos(t), np.sin(t)
    r = (np.abs(c/a)**power+np.abs(s/b)**power)**(-1/power)
    return np.stack([r*c, mid+r*s], 1)
