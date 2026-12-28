"""The working parts of the one-servo hand as pieces of a MuJoCo model: strings that can only pull, springs, bent wires and stops.

Two models are built from these pieces: the bench on which a single hand has to hold things (hand_bench.py), and the simulator file of the whole
body (files.py). Nothing here comes from the sums in mechanism.py. MuJoCo finds every lever arm itself from where a string runs, so the two can be
compared. What is simplified:

    a string stretches a little and has no weight. Its rubbing in the eye is a constant drag
    the string of the thumb pulls with one lever arm, which is right to within 0.02 mm of string
    the strings of the three fingers and of the thumb leave the drum without bending
"""
import math

import numpy as np

import digits
from hands import E, F, P, S, T, polar
from mechanism import PARTS, Hand

MM = 1e-3
LIGHT = 2e-8                                                    # kg.m2 added to a finger joint of the bench. The export takes more, to stay calm at its longer step
STRING = 'solreflimit="0.0015 1" solimplimit="0.98 0.999 0.0002"'
STOP = 'solreflimit="0.003 1" solimplimit="0.95 0.999 0.001"'


def fmt(v, k=1.):
    return " ".join(f"{float(x)*k:.7g}" for x in np.atleast_1d(v))


class Rig:
    """The pieces for one hand. side is right or left, frame the height of the socket's lower end in the frame of the link that carries the palm, in mm."""

    def __init__(self, side="right", frame=0., added=LIGHT, broken=(), servo="FS0307", **assumed):
        self.side, self.frame, self.added, self.broken = side, frame, added, set(broken)
        self.h = Hand(servo=servo, **assumed)                   # only for the shape of a digit and for the figures of springs and servo
        self.s = 1 if side == "right" else -1
        self.servo = PARTS["servos"][servo]
        wrong = self.broken-{"index string", "group string", "thumb string", "index spring", "group spring", "thumb spring", "index wire", "fingers wire"}
        if wrong:
            raise ValueError(f"Nothing called {', '.join(sorted(wrong))} can break here")

    def name(self, what):
        return f"{self.side}_{what}"

    def at(self, p, palm=False):
        return self.s*p[0], p[1], p[2]+(self.frame if palm else 0.)

    def axis(self, a):
        return a if self.s > 0 else (a[0], -a[1], -a[2])

    def joint(self, name, axis, limits):
        """The attributes of one joint of the hand."""
        a, mu = self.h.a, self.h.a["hinge_friction"]
        pin = F["pin_mm"]/2*MM
        more = ""
        added, rub, damp = self.added, 2e-6, 2e-7
        if name.endswith("_knuckle"):
            digit = "index" if name.startswith("index") else "group"
            rub = mu*pin*2*float(self.h.tension(self.h.close/2))*S["count"][digit]
            damp = 1.5e-6
        elif name == "thumb":
            k = self.h.a["spring_rate"]*T["rate"]*1e-3
            rub = mu*pin*.3
            damp = 1.5e-6
            if "thumb spring" not in self.broken:
                more = f' stiffness="{k:.6g}" springref="{-T["torque_closed"]/T["rate"]:.6g}"'
        elif name == "spool":
            m = self.servo["motor"]
            stall, speed = self.servo["stall"]*1e-3, self.servo["rpm"]*math.pi/30
            added, rub, damp = m["rotor_inertia"], m["coulomb"]*1e-3, stall/speed
        elif name == "drum":
            rub, damp = 1e-4, 1e-6
        lo, hi = np.radians(limits)
        if name.endswith("_wire"):                              # the wire is held by its two ends
            lo, hi = lo-.3, hi+.3
        return f'<joint name="{self.name(name)}" axis="{fmt(self.axis(axis))}" range="{lo:.7g} {hi:.7g}" {STOP} armature="{added:.6g}" damping="{damp:.6g}" frictionloss="{rub:.6g}"{more}/>'

    def sites(self, link):
        """Where strings and springs run, by link."""
        e, k, n = E, F["knuckle"], self.name
        site = lambda name, p, palm=False: f'<site name="{n(name)}" pos="{fmt(self.at(p, palm), MM)}" size="0.0004" group="4"/>'
        yi = e["pull_y"]["index"]                               # the string lies around the knuckle and goes into its hole right below it
        if link in ("palm", "forearm"):                         # whatever carries the palm
            y = e["eye"]["index"]
            out = [site("eye", y, True)]
            # The string wraps around the knuckle on the side of the back of the hand.
            out.append(f'<geom name="{n("knuckle roll")}" type="cylinder" size="{self.h.arm["index"]*MM:.7g} 0.004" pos="{fmt(self.at((k[0], yi, k[1]), True), MM)}" zaxis="0 1 0" contype="0" conaffinity="0" group="4" mass="0"/>')
            out.append(site("knuckle side", (k[0]+8, yi, k[1]+3), True))
            for digit, y in S["y"].items():
                out += [site(f"{digit} spring top", (S["axis_x"], y, S["rod_z"]), True), site(f"{digit} spring exit", (S["axis_x"], y, S["exit_z"]), True)]
            return out
        if link == "spool":
            return [site("crank", (0., e["string_y"]["index"], -e["crank"]))]
        if link == "index1":
            return [site("index string end", (0., yi, -self.h.arm["index"]-.02)), site("index spring hook", (S["hook"][0], S["y"]["index"], S["hook"][1]))]
        if link == "fingers1":
            return [site("group spring hook", (S["hook"][0], S["y"]["group"], S["hook"][1]))]
        return []

    def rest_length(self):
        """Length of the index string between the crank and its end, in mm, with the hand closed and the spool at 0."""
        s = E
        crank = np.array([s["axis"][0], s["string_y"]["index"], s["axis"][1]-s["crank"]])
        eye = np.array(s["eye"]["index"], float)
        k = np.array([F["knuckle"][0], s["pull_y"]["index"], F["knuckle"][1]])
        arm, end = self.h.arm["index"], np.array([0., 0., -self.h.arm["index"]-.02])
        # In the plane of the finger: from the eye to the roll, around it, and off it to the end. Then stretched by the step sideways.
        q = self.h.close
        e2 = np.array([end[0]*math.cos(q)+end[2]*math.sin(q), -end[0]*math.sin(q)+end[2]*math.cos(q)])
        a = eye[[0, 2]]-k[[0, 2]]
        da, de = np.linalg.norm(a), np.linalg.norm(e2)
        start, stop = math.atan2(a[1], a[0])-math.acos(arm/da), math.atan2(e2[1], e2[0])+math.acos(min(arm/de, 1))
        wrap = (start-stop) % (2*math.pi)
        flat = math.sqrt(da**2-arm**2)+arm*wrap+math.sqrt(max(de**2-arm**2, 0))
        return float(np.linalg.norm(crank-eye)+math.hypot(flat, eye[1]-k[1]))

    def tendons(self, length=None):
        """Strings and springs. length is the measured length of the index string in the closed hand, for a model that was asked for it."""
        n, a, h = self.name, self.h.a, self.h
        lost, out = math.radians(E["lost_deg"]), []
        rub = a["tendon_friction"]*float(np.mean(h.bend("index", np.radians([0., E["open_deg"]]))))*float(h.closing(h.close/2, "index"))/h.arm["index"]
        if "index string" not in self.broken:
            top = (length if length is not None else self.rest_length()*MM)
            out.append(f'<spatial name="{n("index string")}" limited="true" range="0 {top:.8g}" {STRING} frictionloss="{rub:.6g}" width="0.0002" rgba=".9 .3 .3 1"><site site="{n("crank")}"/><site site="{n("eye")}"/>'
                       f'<geom geom="{n("knuckle roll")}" sidesite="{n("knuckle side")}"/><site site="{n("index string end")}"/></spatial>')
        pull = f'<joint joint="{n("spool")}" coef="{h.drum*MM:.8g}"/><joint joint="{n("drum")}" coef="{h.drum*MM:.8g}"/>'
        if "group string" not in self.broken:
            out.append(f'<fixed name="{n("group string")}" limited="true" range="-1 {(h.drum*lost+h.arm["group"]*h.close)*MM:.8g}" {STRING}>{pull}<joint joint="{n("fingers_knuckle")}" coef="{h.arm["group"]*MM:.8g}"/></fixed>')
        if "thumb string" not in self.broken:
            arm = float(h.thumb_drop(math.radians(T["open_deg"])))/math.radians(T["open_deg"])
            out.append(f'<fixed name="{n("thumb string")}" limited="true" range="-1 {h.drum*lost*MM:.8g}" {STRING}>{pull}<joint joint="{n("thumb")}" coef="{-arm*MM:.8g}"/></fixed>')
        out.append(f'<fixed name="{n("drum stop")}" limited="true" range="{-lost:.7g} 9" {STOP}><joint joint="{n("spool")}" coef="1"/><joint joint="{n("drum")}" coef="1"/></fixed>')
        for digit in ("index", "group"):
            if f"{digit} spring" not in self.broken:
                k = h.wire["n_per_mm"]*a["spring_rate"]*S["count"][digit]
                far = S["rod_z"]-S["exit_z"]+float(h.spring_length(h.close))
                relaxed = far-S["stretch_closed"]-a["spring_preload_mm"]-h.wire["start_n"]*S["count"][digit]/k
                out.append(f'<spatial name="{n(f"{digit} spring")}" stiffness="{k*1e3:.7g}" springlength="{relaxed*MM:.8g}" width="0.0004" rgba=".4 .4 .45 1"><site site="{n(f"{digit} spring top")}"/><site site="{n(f"{digit} spring exit")}"/><site site="{n(f"{digit} spring hook")}"/></spatial>')
        return out

    def wires(self):
        """The bent wire of each finger, held at the palm by its joint and at the outer half by this."""
        a, b = polar(F["wire_palm"]), polar(F["wire_tip"])
        d = (b[0]-a[0], 0., b[1]-F["inner"]-a[1])
        return [f'<connect name="{self.name(f"{w}_wire end")}" body1="{self.name(f"{w}wire")}" body2="{self.name(f"{w}2")}" anchor="{fmt(self.at(d), MM)}" solref="0.002 1" solimp="0.98 0.999 0.0002"/>' for w in ("index", "fingers") if f"{w} wire" not in self.broken]

    def servo_xml(self, band_deg=4.):
        """A position servo that gives its stall torque once it is band_deg behind. Its speed falls with the load through the damping of the joint."""
        stall = self.servo["stall"]*1e-3*self.h.a["servo_torque"]+self.servo["motor"]["coulomb"]*1e-3
        lo, hi = math.radians(digits.POINT), math.radians(digits.OPEN)
        return f'<position name="{self.name("spool")}" joint="{self.name("spool")}" kp="{stall/math.radians(band_deg):.6g}" ctrlrange="{lo:.6g} {hi:.6g}" forcerange="{-stall:.6g} {stall:.6g}"/>'

    def closed(self):
        """Angles in rad of every joint of the closed hand."""
        return {self.name(k): math.radians(v) for k, v in digits.angles(digits.CLOSED).items()}
