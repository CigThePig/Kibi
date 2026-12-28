"""Gear teeth for the drawn arms: straight bevel gears that turn an axis by a right angle, and small spur gears.

A bevel tooth is the flank of a round gear on the unrolled back cone (Tredgold's approximation). Every line of it runs to the point where both
axes meet, so any cut across the axis is the same picture at another size. That is why a tooth here is one outline, drawn twice and joined by
straight lines. Lengths in mm, angles in rad unless a name says deg. All gears are drawn around +z.
"""
import math

import cadquery as cq
import numpy as np

import kit


def involute(a):
    return math.tan(a)-a


def flank(r, base, half):
    """Half of the angle that a tooth takes up at radius r, for a base circle and half the angle that it takes up at the base circle."""
    return half-(involute(math.acos(base/r)) if r > base else 0.)


def outline(teeth, module, pressure_deg, play, add, ded, real=None, count=7):
    """One tooth as (radius, half angle) from root to tip on a round gear with so many teeth, which need not be a whole number.

    play is how much thinner than the gap a tooth is along the pitch circle, for both gears of a pair together. real is the number of teeth all around."""
    a, r = math.radians(pressure_deg), module*teeth/2
    base = r*math.cos(a)
    half = (math.pi*module/2-play/2)/2/r+involute(a)
    root, tip = r-ded, r+add
    rows = [(q, flank(max(q, base), base, half)) for q in np.linspace(root, tip, count)]
    if rows[-1][1] <= .12*module/tip:
        raise ValueError(f"{teeth:.1f} teeth of module {module} come to a point before their tip")
    pitch = math.pi/teeth
    if rows[0][1] >= pitch:
        raise ValueError("The teeth meet at the root")
    k = teeth/(real or teeth)                                   # angles shrink when the back cone is rolled up again
    return [(q, w*k) for q, w in rows]


def wheel(rows, teeth, phase=0.):
    """All corners of a gear from the rows of one tooth. phase turns it, as a share of one tooth."""
    pts = []
    for i in range(teeth):
        c = 2*math.pi*(i+phase)/teeth
        for q, w in rows:
            pts.append((q*math.cos(c-w), q*math.sin(c-w)))
        for q, w in reversed(rows):
            pts.append((q*math.cos(c+w), q*math.sin(c+w)))
    return pts


def wire(pts, z, scale=1.):
    return cq.Wire.makePolygon([kit.V(x*scale, y*scale, z) for x, y in pts], close=True)


class Bevel:
    """One of two equal bevel gears whose axes meet at a right angle. The meeting point is the origin and the gear sits at negative z."""

    def __init__(self, module, teeth, face, pressure_deg=20., play=.1, add=1., ded=1.25):
        self.m, self.z, self.face, self.a, self.play = module, teeth, face, pressure_deg, play
        self.r = module*teeth/2
        self.cone = self.r*math.sqrt(2)                         # from the meeting point to the back end of a tooth
        self.k = (self.cone-face)/self.cone                     # size of the inner end
        self.s = math.sqrt(.5)
        self.add, self.ded = add*module, ded*module
        self.tip = self.r+self.add*self.s                       # largest radius
        self.near = self.r-self.add*self.s                      # depth of the tip at the back end
        self.back = self.r+self.ded*self.s                      # depth of the root at the back end
        self.root = self.r-self.ded*self.s
        self.top = self.near*self.k                             # the shallowest point of the teeth
        self.mean = self.r*(1+self.k)/2                         # radius where the force acts
        virtual = teeth/self.s
        self.rows = outline(virtual, module, pressure_deg, play, self.add, self.ded, real=teeth)

    def section(self):
        """Corner points in the plane at depth r. A point of the back cone h outside the pitch line lies on a line through the meeting point."""
        rv = self.m*self.z/self.s/2
        flat = [((self.r+(q-rv)*self.s)*self.r/(self.r-(q-rv)*self.s), w) for q, w in self.rows]
        return flat

    def solid(self, bore=0., base=0., rim=None, phase=0., hub=None):
        """Teeth on a body that ends base below the roots. bore goes right through. hub=(radius, depth) fills the middle up to a depth."""
        flat = wheel(self.section(), self.z, phase)
        deep, high = self.back*1.02, self.top*.98
        teeth = cq.Solid.makeLoft([wire(flat, -deep, deep/self.r), wire(flat, -high, high/self.r)], True)
        # The back cone and the inner cone cut the teeth square to their own direction.
        far, close = 2*self.r, 2*self.r*self.k                   # depth where each of the two cones reaches the axis
        outer = cq.Solid.makeCone(0, far, far, kit.V(0, 0, -far), kit.V(0, 0, 1))
        inner = cq.Solid.makeCone(0, close, close, kit.V(0, 0, -close), kit.V(0, 0, 1))
        body = teeth.intersect(outer).cut(inner)
        end = self.back+base
        core = rim or self.root
        parts = [body, kit.cyl("z", core, -end, -self.back+.02)]
        root_k = self.root/self.back                             # slope of the root cone
        parts.append(cq.Solid.makeCone(self.root, .1, self.root/root_k-.1/root_k, kit.V(0, 0, -self.back), kit.V(0, 0, 1)).intersect(kit.box((-99, -99, -self.back-.01), (99, 99, -self.back*self.k))))
        if hub:
            parts.append(kit.cyl("z", hub[0], -end, -hub[1]))
        whole = kit.join(*parts)
        if bore:
            whole = whole.cut(kit.cyl("z", bore, -end-1, 1))
        return kit.largest(whole)


class Spur:
    """A plain round gear around z."""

    def __init__(self, module, teeth, pressure_deg=25., play=.1, add=1., ded=1.25):
        self.m, self.z, self.a, self.play = module, teeth, pressure_deg, play
        self.r = module*teeth/2
        self.add, self.ded = add*module, ded*module
        self.tip, self.root = self.r+self.add, self.r-self.ded
        self.rows = outline(teeth, module, pressure_deg, play, self.add, self.ded)

    def solid(self, z0, z1, bore=0., phase=0.):
        body = cq.Solid.extrudeLinear(wire(wheel(self.rows, self.z, phase), z0), [], kit.V(0, 0, z1-z0))
        return body.cut(kit.cyl("z", bore, z0-1, z1+1)) if bore else body


def least_teeth(pressure_deg, add=1.):
    """Fewer teeth than this are cut away at the root by their partner."""
    return 2*add/math.sin(math.radians(pressure_deg))**2


def contact_ratio(z1, z2, pressure_deg, add=1.):
    """How many pairs of teeth carry on average. Above 1.2 the next pair is there before the last one leaves."""
    a = math.radians(pressure_deg)
    out = 0.
    for z in (z1, z2):
        r, b = z/2, z/2*math.cos(a)
        out += math.sqrt((r+add)**2-b*b)-r*math.sin(a)
    return out/(math.pi*math.cos(a))
