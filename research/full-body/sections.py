"""Cuts through both lower bodies at their tightest poses, sliced from the same solids the physics weighs.

    python sections.py OUT.svg
"""
import sys

import numpy as np

import cad
import clearances
import host
import mass
import robot as rb

CUT_COLOURS = {"servo": "#4a6fa5", "printed": "#e8b44c", "printed2": "#d98f4a", "metal": "#8d8f98", "ink": "#23211f", "shoe": "#d67476", "cable": "#c0392b", "board": "#3f9161", "battery": "#5f9e6e", "frame": "#8aa39b"}
SCALE = 5.2


def slices(shape, axis, at):
    """Closed outlines where a plane cuts a solid. axis is the normal's index."""
    v, t = shape.tessellate(.03, .2)
    p = np.array([q.toTuple() for q in v])[np.array(t)]
    d = p[:, :, axis]-at-1.7e-5                         # never exactly through a vertex
    hit = (d.min(1) < 0) & (d.max(1) > 0)
    segments = []
    for tri, h in zip(p[hit], d[hit]):
        ends = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if (h[i] < 0) != (h[j] < 0):
                u = h[i]/(h[i]-h[j])
                ends.append(tri[i]+u*(tri[j]-tri[i]))
        segments.append(ends)
    keep = [k for k in range(3) if k != axis]
    links = {}
    for a, b in segments:
        a, b = (tuple(np.round(q[keep], 3)) for q in (a, b))
        if a != b:
            links.setdefault(a, []).append(b)
            links.setdefault(b, []).append(a)
    loops = []
    while links:
        start = next(iter(links))
        loop, here = [start], start
        while links.get(here):
            there = links[here].pop()
            links[there].remove(here)
            for q in (here, there):
                if q in links and not links[q]:
                    del links[q]
            if there == start:
                break
            loop.append(there)
            here = there
        if len(loop) > 2:
            loops.append(loop)
    return loops


def view(robot, angles, axis, at, title, note, box):
    """One cut as an SVG group. box is (left, right, low, high) in mm above the floor."""
    rows = cad.everything(robot)
    r, p = rb.frames(robot, rb.complete(robot, angles))["right_foot"]
    level = clearances.location((r.T, -r.T@p+[robot.dims["leg_x"], 0, 0]))       # as seen by someone standing on the floor, not by the torso
    low = robot.dims["sole_z"]
    body = []
    x0, x1, z0, z1 = box
    for row, s in zip(rows, clearances.posed(robot, rows, angles)):
        s = s.moved(level)
        b = s.BoundingBox()
        lo, hi = (b.xmin, b.ymin)[axis], (b.xmax, b.ymax)[axis]
        if not lo < at < hi or b.zmin-low > z1:
            continue
        loops = slices(s, axis, at)
        if not loops:
            continue
        d = "".join("M"+"L".join(f"{(q[0]-x0)*SCALE:.1f} {(z1-(q[1]-low))*SCALE:.1f}" for q in loop)+"Z" for loop in loops)
        body.append(f'<path d="{d}" fill="{CUT_COLOURS.get(row.colour, "#cfc8bb")}"><title>{row.name}</title></path>')
    w, h = (x1-x0)*SCALE, (z1-z0)*SCALE
    clip = f"c{abs(hash((title, robot.id)))%10**8}"
    floor = (z1)*SCALE
    return (f'<text x="0" y="-26" font-size="16" font-weight="600">{title}</text><text x="0" y="-8" font-size="12.5" fill="#6b655d">{note}</text>'
            f'<clipPath id="{clip}"><rect width="{w:.0f}" height="{h:.0f}"/></clipPath><rect width="{w:.0f}" height="{h:.0f}" fill="#f4f1ea"/>'
            f'<g clip-path="url(#{clip})" stroke="#23211f" stroke-width=".7" fill-rule="evenodd">{"".join(body)}<path d="M0 {floor:.1f}H{w:.0f}" stroke-width="1.5"/></g>'
            f'<path d="M{w-10*SCALE-12:.1f} {h-12:.1f}h{10*SCALE:.1f}" stroke="#23211f" stroke-width="3"/><text x="{w-5*SCALE-12:.1f}" y="{h-18:.1f}" font-size="12" text-anchor="middle">10 mm</text>'), w, h


def sheet():
    """Four cuts: across the hips and down one leg for both lower bodies."""
    two, ten = rb.build("L2"), rb.build("L10")
    pose = lambda robot, **k: {**rb.rest(robot), **{n: float(v) for n, v in rb.leg_pose(robot, **k).items()}}
    lean = host.sway_for_share(two, mass.table(two), .75)
    views = [view(two, pose(two, sway=0, depth=0), 1, .01, "Two servos, cut across the hips", "Standing. Horn at the right, idler pin at the left.", (-32, 32, -2, 92)),
             view(two, pose(two, sway=0, depth=10.7), 0, two.dims["leg_x"], "Two servos, cut down the right leg", "Bent 10.7 mm. The gears stay in mesh and the foot stays level.", (-44, 40, -2, 92)),
             view(two, pose(two, sway=lean, depth=0), 0, .01, "Two servos, cut through the waist", f"Leaning {lean:.1f}°. Horn at the front, pin at the back.", (-44, 40, -2, 92)),
             view(ten, pose(ten, sway=0, depth=10.7), 0, ten.dims["leg_x"], "Ten servos, cut down the right leg", "Bent 10.7 mm. The hip servo passes 0.54 mm under the pelvis cap.", (-44, 44, -2, 92))]
    out, x, top = [], 24., 60.
    for g, w, h in views:
        out.append(f'<g transform="translate({x:.0f} {top:.0f})">{g}</g>')
        x += w+28
    height = max(h for *_, h in views)+top+20
    return f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {x:.0f} {height:.0f}" font-family="system-ui,sans-serif" fill="#23211f"><rect width="{x:.0f}" height="{height:.0f}" fill="#fffdf8"/>{"".join(out)}</svg>\n'


if __name__ == "__main__":
    with open(sys.argv[1], "w", encoding="utf-8") as f:
        f.write(sheet())
