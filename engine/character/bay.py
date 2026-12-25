"""The one joint that every limb of the drawn Kibi uses, worked out from a servo's own drawing.

Its frame has the output axis along +X, the middle of the whole stack at the origin and the servo's long side hanging down.
u counts along the output from the back of the servo case. Changing the servo changes every number here, and so the printed parts.
"""
import json
import math
from pathlib import Path

import cadquery as cq

from kit import V, at, box, cyl, extrude, join, ring

DATA = Path(__file__).resolve().parents[2]/"design"/"character.json"
SPEC = json.loads(DATA.read_text(encoding="utf-8"))
STEEL, BRASS = 7.85, 8.5


def drawing(name):
    record = SPEC["servos"].get(name)
    if not isinstance(record, dict):
        raise ValueError(f"{name} has no drawing yet. Add its case, tabs and horn to design/character.json, or use one of {', '.join(k for k, v in SPEC['servos'].items() if isinstance(v, dict))}")
    return record


class Bay:
    def __init__(self, name, spec=SPEC):
        self.name, self.s, self.j = name, drawing(name), spec["joint"]
        s, j = self.s, self.j
        self.half, self.long, self.deep = s["case"][0]/2, s["case"][1], s["case"][2]
        self.near, self.far = s["near"], s["case"][1]-s["near"]
        self.wide = self.half+j["pocket"]+j["wall"]             # half width of cradle and fork, so both lie flat on the printer
        self.face = s["horn"]["face"]
        self.back_in = -.2
        self.back_out = self.back_in-j["back"]
        self.boss_out = self.back_out-j["boss"][1]
        self.idler_in = self.boss_out-j["seat"]
        self.idler_out = self.idler_in-j["idler_plate"]
        self.spacer_out = self.boss_out-j["spacer"][1]
        self.head_out = self.spacer_out-j["washer"][1]-j["m3_head"][1]
        self.horn_in = self.face
        self.horn_out = self.face+j["horn_plate"]
        self.mid = (self.idler_out+self.horn_out)/2
        self.rim = s["tab_z"][0]
        self.swing = math.hypot(s["tab_near"], self.half)+.35   # nothing of the near end is further from the axis
        self.reach = math.hypot(s["tab_far"]+.2, self.wide)     # and nothing of the far end
        self.web_near, self.web_far = self.swing+j["swing"], self.reach+j["swing"]
        self.bottom = s["tab_far"]+.2

    def x(self, u):
        return u-self.mid

    # --- bought parts
    def servo(self):
        s, h = self.s, self.half
        t0, t1 = s["tab_z"]
        case = box((0, -h, -self.far), (self.deep, h, self.near))
        tabs = box((t0, -h, -s["tab_far"]), (t1, h, s["tab_near"])).cut(*[cyl("x", s["hole_radius"], t0-1, t1+1, (y, z)) for z, y in s["holes"]])
        r, k = s["boss"]
        q, n = s["spline"]
        shaft = cyl("x", q, self.deep+k, self.deep+k+n).cut(cyl("x", 1.1, self.deep, self.deep+k+n+1))
        return at(join(case, tabs, cyl("x", r, self.deep, self.deep+k), shaft), -self.mid)

    def holes(self):
        """(y, z) of the screws that hold the next part to the horn."""
        h = self.s["horn"]
        return [(h["circle"]*math.cos(a), h["circle"]*math.sin(a)) for a in (math.radians(h["first_deg"]+k*360/h["screws"]) for k in range(h["screws"]))]

    def horn(self):
        h, s = self.s["horn"], self.s
        body = join(cyl("x", h["hub_radius"], h["hub_from"], h["face"]-h["disc"]/2), cyl("x", h["disc_radius"], h["face"]-h["disc"], h["face"]))
        top = self.deep+s["boss"][1]+s["spline"][1]
        body = body.cut(cyl("x", s["spline"][0], h["hub_from"]-1, top), cyl("x", 1.15, h["hub_from"], h["face"]+1), *[cyl("x", self.j["m2_pilot"], h["hub_from"], h["face"]+1, p) for p in self.holes()])
        return at(body, -self.mid)

    def tab_screws(self):
        j, t = self.j, self.s["tab_z"]
        rows = [join(cyl("x", j["m2_pilot"], t[1]-j["tab_screw"], t[1], (y, z)), cyl("x", j["m2_head"][0], t[1], t[1]+j["m2_head"][1], (y, z))) for z, y in self.s["holes"]]
        return at(cq.Compound.makeCompound(rows), -self.mid)

    def horn_screws(self, centre=True, sunk=True):
        """Four M2 screws through the driven part into the horn, and the servo's own centre screw."""
        j = self.j
        seat = self.horn_out-(j["m2_head"][1] if sunk else 0)
        rows = [join(cyl("x", j["m2_pilot"], seat-j["m2_length"], seat, p), cyl("x", j["m2_head"][0], seat, seat+j["m2_head"][1], p)) for p in self.holes()]
        if centre:
            root = self.deep+self.s["boss"][1]                  # the thread ends where the hole in the shaft does
            rows.append(join(cyl("x", 1.1, root, self.face), cyl("x", 2.2, self.face, self.face+1.6)))
        return at(cq.Compound.makeCompound(rows), -self.mid)

    def idler(self):
        """What the other side of the fork turns on: spacer, and then screw, washer and nut in one."""
        j = self.j
        r, t = j["spacer"]
        spacer = ring("x", r, 1.55, self.spacer_out, self.boss_out)
        w = self.spacer_out-j["washer"][1]
        nut0 = self.back_in-.05-j["nut"][1]
        screw = join(cyl("x", 1.5, w, w+j["m3_length"]), cyl("x", j["m3_head"][0], w-j["m3_head"][1], w), ring("x", j["washer"][0], 1.4, w, self.spacer_out), self.hexagon(j["nut"][0], nut0, nut0+j["nut"][1]))
        return at(spacer, -self.mid), at(screw, -self.mid)

    @staticmethod
    def hexagon(across, a, b):
        r = across/math.sqrt(3)
        return extrude([(r*math.cos(math.radians(60*k)), r*math.sin(math.radians(60*k))) for k in range(6)], "x", a, b)

    # --- printed parts
    def pocket(self, open_back=False, nut=True):
        """Everything that has to be free inside a cradle. Cut it last, after the walls are joined to the rest of the part."""
        j, g = self.j, self.j["pocket"]
        lo, hi, h = -self.far-g, self.near+g, self.half+g
        cuts = [box((-99 if open_back else self.back_in, -h, lo), (self.rim+30, h, hi)),
                box((self.back_in, -2.6, lo-4.6), (self.back_in+5.4, 2.6, lo+1))]                # way out for the lead
        cuts += [cyl("x", j["m2_pilot"], self.rim-7., self.rim+1, (y, z)) for z, y in self.s["holes"]]
        if nut and not open_back:
            cuts += [cyl("x", j["m3_hole"], self.boss_out-1, 1), self.hexagon(j["nut_pocket"][0], self.back_in-j["nut_pocket"][1], 1)]
        return [at(c, -self.mid) for c in cuts]

    def cradle(self, idler=True, back=None, first=None):
        """Walls around the servo up to its tabs. first cuts the back off at a given u."""
        s, w = self.s, self.wide
        lo, hi = -self.far-self.j["pocket"]-self.j["wall"], self.swing
        start = self.back_out if back is None else self.back_in-back
        body = box((start, -w, lo), (self.rim, w, hi))
        body = body.intersect(join(cyl("x", self.swing, start, self.rim), box((start, -w, lo), (self.rim, w, 0))))
        # The far tab rests on a wedge that starts at the wall, so nothing hangs in the air on the printer.
        z = -s["tab_far"]-.2
        wedge = extrude([(self.rim, z), (self.rim-7.5, z), (self.rim-7.5-(lo-z), lo+.01), (self.rim-7.5-(lo-z), lo+1), (self.rim, lo+1)], "y", -w, w) if z < lo else None
        parts = [body]+([wedge] if wedge else [])
        if idler:
            parts.append(cyl("x", self.j["boss"][0], self.boss_out, start+.1))
        return at(join(*parts), -self.mid)

    def end(self, a, b):
        """Rounded end of a fork plate. Its edge stays 1.2 mm outside the screw heads, and its flat sides let the part lie on the printer."""
        r = self.s["horn"]["circle"]+self.j["m2_head"][0]+1.35
        return cyl("x", r, a, b).intersect(box((a-1, -self.wide, -99), (b+1, self.wide, 99)))

    def cheeks(self, web, thick=None, half=None, shift=0.):
        """Fork plates from the axis up to a web that starts at height web. half and shift set the width of the web across the axis."""
        w, t = half or self.wide, thick or self.j["web"]
        top = web+t
        round_ = lambda a, b: join(self.end(a, b), box((a, -self.wide, 0), (b, self.wide, top)))
        bar = box((self.idler_out, shift-w, web), (self.horn_out, shift+w, top))
        return at(join(round_(self.idler_out, self.idler_in), round_(self.horn_in, self.horn_out), bar), -self.mid)

    def fork_cuts(self, centre=True):
        """Screw holes with sunk heads on the horn side, a hole for the servo's centre screw and the bearing hole on the other."""
        j = self.j
        seat = self.horn_out-j["m2_head"][1]
        out = [cyl("x", j["spacer_hole"], self.idler_out-1, self.idler_in+.2)]
        for p in self.holes():
            out += [cyl("x", j["m2_hole"], self.horn_in-1, self.horn_out+1, p), cyl("x", j["m2_head"][0]+.15, seat, self.horn_out+1, p)]
        if centre:
            out.append(cyl("x", j["centre_hole"], self.horn_in-.5, self.horn_out+1))
        return [at(c, -self.mid) for c in out]
