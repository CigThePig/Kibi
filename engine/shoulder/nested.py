"""Short check of the earlier nested frameless concept. Can a supported straight link leave the ring over the whole raise?

Dimensions come from the first nested-motor study. The ring turns about the front axis. The inner motor sits inside it
and turns the arm about the side axis, so the arm has to pass through the ring's bore or beside its rim.
"""
import math

import cadquery as cq
import numpy as np

import solids as sd

RING = dict(outer=25., inner=15., width=16.4)
CORE = dict(radius=12.5, bore=5.8, length=10.8)


def reach(link, room=0.):
    """Largest angle between a link and the front axis, in degrees, before the link's side meets the ring's rim."""
    x, z = RING["width"]/2, RING["inner"]-room
    low, high = 0., 89.9
    for _ in range(60):
        a = math.radians((low+high)/2)
        ok = x*math.tan(a)+link/math.cos(a) <= z
        low, high = ((low+high)/2, high) if ok else (low, (low+high)/2)
    return low


def overlap(angle, link=3.):
    """Volume shared by the ring and a straight round link at one angle from the front axis, from CAD."""
    ring = sd.ring("x", RING["outer"], RING["inner"], -RING["width"]/2, RING["width"]/2)
    a = math.radians(angle)
    d = cq.Vector(math.cos(a), 0, -math.sin(a))
    return ring.intersect(cq.Solid.makeCylinder(link, 60, cq.Vector(0, 0, 0), d)).Volume()


def check(spec, exp, link=3.):
    """The raise needs a range. A crank can shift where it starts but not how much fits through the rim."""
    peak = max(p[1] for p in exp["gestures"]["greeting"]["right_side"])
    need = peak+exp["uncertainty"]["assembly"]["side_zero_deg"]
    limit, bare = reach(link), reach(0.)
    straight = overlap(90, link)
    h = spec["head"]
    return dict(needed_range_deg=need, link_diameter_mm=2*link, available_range_deg=round(2*limit, 1),
                straight_link_clears_from_deg=round(90-limit, 1), zero_thickness_range_deg=round(2*bare, 1),
                range_with_1mm_room_deg=round(2*reach(link, 1.), 1), missing_deg=round(need-2*limit, 1),
                overlap_when_hanging_mm3=round(straight, 1), overlap_just_inside_mm3=round(overlap(limit-.2, link), 4),
                overlap_just_outside_mm3=round(overlap(limit+.5, link), 4),
                ring_to_head_edge_mm=round(h["edge"]-RING["outer"], 2),
                fits=2*limit >= need and h["edge"]-RING["outer"] >= 1,
                conclusion="Not expanded into a third candidate. The link has to cross the ring for part of every raise.")


def section(path, spec, exp, link=3.):
    """Section through both axes at the pose where a hanging arm would have to cross the ring."""
    limit = reach(link)
    s, w, r0, r1 = 5., RING["width"]/2, RING["inner"], RING["outer"]
    ox, oy = 190, 170
    X, Z = (lambda x: ox+s*x), (lambda z: oy-s*z)
    def arm(angle, colour, dash=""):
        a = math.radians(angle)
        d, n = np.array([math.cos(a), -math.sin(a)]), np.array([math.sin(a), math.cos(a)])*link
        p = [n, d*45+n, d*45-n, -n]
        return f'<polygon points="{" ".join(f"{X(x):.1f},{Z(z):.1f}" for x, z in p)}" fill="{colour}" fill-opacity=".35" stroke="{colour}" stroke-width="1.5" {dash}/>'
    ring = "".join(f'<rect x="{X(-w):.1f}" y="{Z(top):.1f}" width="{2*w*s:.1f}" height="{(r1-r0)*s:.1f}" fill="#8b939c" stroke="#2b2f36"/>' for top in (r1, -r0))
    hit = f'<rect x="{X(-link):.1f}" y="{Z(-r0):.1f}" width="{2*link*s:.1f}" height="{(r1-r0)*s:.1f}" fill="#c0392b"/>'
    text = lambda x, y, t, a="start", c="#22262c", size=13: f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{a}" fill="{c}">{t}</text>'
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 740 400" font-family="system-ui,sans-serif"><rect width="740" height="400" fill="#fff"/>',
           f'<line x1="{X(-34)}" x2="{X(40)}" y1="{Z(0)}" y2="{Z(0)}" stroke="#777" stroke-dasharray="9 4 2 4"/>',
           arm(90, "#c0392b"), arm(limit, "#2f7d55"), arm(-limit, "#2f7d55"), ring, hit,
           f'<circle cx="{X(0)}" cy="{Z(0)}" r="{CORE["radius"]*s}" fill="#c9d6ea" stroke="#2b2f36" fill-opacity=".85"/>',
           f'<circle cx="{X(0)}" cy="{Z(0)}" r="{CORE["bore"]*s}" fill="#fff" stroke="#2b2f36"/>',
           text(X(0), Z(0)+4, "inner", "middle", size=11), text(X(0), Z(-9.6), "motor", "middle", size=11), text(X(-9), Z(19), "ring motor", "end"),
           text(395, 40, "Nested frameless shoulder, section", size=16), text(395, 66, f"Green: a {2*link:g} mm link clears the ring only"),
           text(395, 84, f"within {limit:.0f}° of the front axis, {2*limit:.0f}° in all."), text(395, 112, "Red: a hanging arm runs through the ring."),
           text(395, 140, f"The greeting needs {max(p[1] for p in exp['gestures']['greeting']['right_side']):g}° plus a zero error."),
           text(395, 158, "A bent link moves the window. It does not widen it."), text(395, 186, "Ring 50 mm outside, 30 mm bore, 16.4 mm wide."), "</svg>"]
    path.write_text("\n".join(out), encoding="utf-8")
