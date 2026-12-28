"""Forces and travel of the one-servo hand, worked out from its geometry with nothing but arithmetic. No CAD and no simulator.

Springs close the hand and the servo only opens it. So the grip can never be stronger than the springs, however the servo is driven, and a
hand without power can be opened by pulling at its fingers.

    python engine/character/mechanism.py            travel, torque and grip over the whole range, and over every mix of the uncertainties

Angles of the fingers count from straight. Lengths in mm, forces in N, torques in N mm (the same number as mN.m).
"""
import itertools
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

HANDS = Path(__file__).resolve().parents[2]/"design"/"hands"
DATA = json.loads((HANDS/"hands.json").read_text(encoding="utf-8"))
RULES = json.loads((HANDS/"requirements.json").read_text(encoding="utf-8"))
PARTS = json.loads((HANDS/"parts.json").read_text(encoding="utf-8"))
RANGES = {k: v["range"] for k, v in RULES["uncertainty"].items() if k != "note"}
NOMINAL = {k: v[1] for k, v in RANGES.items()}


def turned(v, q):
    """A vector of the hand's x-z plane after its finger has closed by q: straight down goes towards the palm side."""
    c, s = np.cos(q), np.sin(q)
    return np.stack([v[0]*c+v[1]*s, -v[0]*s+v[1]*c], -1)


def across(a, b):
    return a[0]*b[1]-a[1]*b[0]


class Hand:
    """The mechanism with one set of assumptions. Every length comes from hands.json, every assumption from the ranges in requirements.json."""

    def __init__(self, data=DATA, servo="FS0307", spring="soft", **assumed):
        unknown = set(assumed)-set(NOMINAL)
        if unknown:
            raise ValueError(f"No such uncertainty: {', '.join(sorted(unknown))}")
        self.data, self.a = data, {**NOMINAL, **assumed}
        self.servo, self.wire = PARTS["servos"][servo], PARTS["springs"][spring]
        f, s = data["finger"], data["spool"]
        self.knuckle, self.close = np.array(f["knuckle"]), math.radians(f["close_deg"])
        self.arm = {k: v+self.a["print_mm"] for k, v in s["pull_arm"].items()}      # pull strings around the knuckle
        self.drum, self.crank = s["drum"]+self.a["print_mm"], s["crank"]
        self._couple()

    # --- shape ---------------------------------------------------------------

    def _couple(self):
        """The outer half of a finger as a function of the inner half: the bent wire keeps its length."""
        f = self.data["finger"]
        polar = lambda p: p[0]*np.array([math.cos(math.radians(p[1])), math.sin(math.radians(p[1]))])
        self.wire_palm, self.wire_tip, inner = polar(f["wire_palm"]), polar(f["wire_tip"]), np.array([0., -f["inner"]])
        self.wire_long = float(np.linalg.norm(inner+self.wire_tip-self.wire_palm))
        self.q = np.linspace(0, self.close, 301)
        p, out = 0., []
        for q in self.q:
            for _ in range(30):                                 # Newton, starting from the angle before
                d = turned(inner, q)+turned(self.wire_tip, q+p)-self.wire_palm
                v = turned(self.wire_tip, q+p)
                slope = d@np.array([v[1], -v[0]])*2
                step = (d@d-self.wire_long**2)/slope
                p -= step
                if abs(step) < 1e-12:
                    break
            else:
                raise ValueError(f"The wire of a finger locks at {math.degrees(q):.0f} deg. Change wire_palm or wire_tip")
            out.append(p)
        self.p = np.array(out)

    def outer(self, q):
        return np.interp(q, self.q, self.p)

    def points(self, q):
        """Knuckle, middle joint and the centre of the fingertip."""
        f = self.data["finger"]
        middle = self.knuckle+turned(np.array([0., -f["inner"]]), q)
        return self.knuckle, middle, middle+turned(np.array([0., -f["outer"]]), q+self.outer(q))

    # --- springs -------------------------------------------------------------

    def spring_length(self, q):
        """How much of the spring's string is between its way out of the palm and its hook on the finger."""
        s = self.data["spring"]
        way = np.array([s["axis_x"], s["exit_z"]])-self.knuckle
        return np.linalg.norm(turned(np.array(s["hook"], float), np.asarray(q, float))-way, axis=-1)

    def tension(self, q):
        s = self.data["spring"]
        more = s["stretch_closed"]+self.a["spring_preload_mm"]+self.spring_length(q)-self.spring_length(self.close)
        return self.wire["start_n"]+self.wire["n_per_mm"]*self.a["spring_rate"]*np.maximum(more, 0)

    def closing(self, q, digit):
        """Torque of the springs at the knuckle of the index or of the block of three."""
        h = 1e-4
        arm = -(self.spring_length(np.asarray(q)+h)-self.spring_length(np.asarray(q)-h))/2/h
        return self.data["spring"]["count"][digit]*self.tension(q)*arm

    def rub(self, q, digit):
        """Friction torque of the steel pin, from the forces on it."""
        n = self.data["spring"]["count"][digit]*self.tension(q)
        return self.a["hinge_friction"]*self.data["finger"]["pin_mm"]/2*2*n

    # --- strings and servo ---------------------------------------------------

    def string_index(self, turn):
        """String pulled in by the crank. The same both ways, so the index opens when the spool turns either way."""
        s = self.data["spool"]
        d = s["axis"][1]-s["eye"]["index"][2]
        return np.sqrt(d**2+self.crank**2-2*d*self.crank*np.cos(turn))-abs(d-self.crank)

    def string_drum(self, turn):
        return self.drum*np.maximum(np.asarray(turn)-math.radians(self.data["spool"]["lost_deg"]), 0)

    def leaves(self, digit):
        """The angle, from straight down towards the palm side, at which a string leaves the eye for the knuckle."""
        w = self.knuckle-np.array(self.data["spool"]["eye"][digit])[[0, 2]]
        return float(math.atan2(-w[0], -w[1])-math.asin(self.arm[digit]/np.linalg.norm(w)))

    def bend(self, digit, turn):
        """How far the string turns in its eye, in rad: from the spool to the eye and on to the knuckle, sideways steps included."""
        s, turn = self.data["spool"], np.asarray(turn, float)
        x, y, z = s["eye"][digit]
        a = np.array(s["axis"], float)
        if digit == "index":                                    # from the hole in the crank, which swings
            start = np.stack([a[0]+self.crank*np.sin(turn), np.full(turn.shape, s["string_y"][digit]), a[1]-self.crank*np.cos(turn)], -1)
        else:                                                   # from where it leaves the drum, on the side of the back of the hand
            w = np.array([x, z])-a
            side = math.atan2(w[1], w[0])+math.acos(min(self.drum/np.linalg.norm(w), 1))
            start = np.broadcast_to([a[0]+self.drum*math.cos(side), s["string_y"][digit], a[1]+self.drum*math.sin(side)], (*turn.shape, 3))
        eye, way = np.array([x, y, z]), self.leaves(digit)
        w = np.linalg.norm(self.knuckle-eye[[0, 2]])
        free = math.sqrt(w**2-self.arm[digit]**2)
        on = np.array([-free*math.sin(way), s["pull_y"][digit]-y, -free*math.cos(way)])
        come = eye-start
        return np.arccos(np.clip(come@on/np.linalg.norm(come, axis=-1)/np.linalg.norm(on), -1, 1))

    def thumb_drop(self, t):
        """How far the inner end of the thumb's lever has come down when the thumb has opened by t."""
        a = math.radians(self.data["thumb"]["lever_closed_deg"])
        return self.data["thumb"]["lever"]*(math.sin(a)-np.sin(a-t))

    def pose(self, turn):
        """What the fingers do when nothing is in their way: knuckle angle of the index and of the block, and how far the thumb is open."""
        turn = np.asarray(turn, float)
        t = np.linspace(0, math.radians(self.data["thumb"]["open_deg"]), 200)
        return dict(index=np.clip(self.close-self.string_index(turn)/self.arm["index"], 0, self.close), group=np.clip(self.close-self.string_drum(turn)/self.arm["group"], 0, self.close),
                    thumb=np.interp(self.string_drum(turn), self.thumb_drop(t), t))

    def fold(self, q):
        """How far the wire of a finger has turned in the palm when the knuckle has closed by q."""
        f = self.data["finger"]
        end = lambda k: turned(np.array([0., -f["inner"]]), k)+turned(self.wire_tip, k+self.outer(k))-self.wire_palm
        a, b = end(np.asarray(q, float)), end(np.zeros(np.shape(q)))
        return np.arctan2(-a[..., 0], -a[..., 1])-np.arctan2(-b[..., 0], -b[..., 1])

    def angles(self, turn, **stuck):
        """Every joint of the hand in deg while nothing is in its way, for a spool angle in deg. stuck=(knuckle angle in deg) holds the index or the group somewhere else."""
        turn = np.asarray(turn, float)
        now = {**self.pose(np.radians(turn)), **{k: np.radians(np.broadcast_to(v, turn.shape)) for k, v in stuck.items()}}
        out = {}
        for digit, word in (("index", "index"), ("group", "fingers")):
            q = now[digit]
            out.update({f"{word}_knuckle": q, f"{word}_middle": self.outer(q), f"{word}_wire": self.fold(q)})
        out["thumb"] = now["thumb"]
        out = {k: np.degrees(v) for k, v in out.items()}
        s = self.data["spool"]
        return dict(out, spool=turn, drum=np.maximum(turn, -s["lost_deg"])-turn)           # the drum counts from the hub that it turns on

    def thumb_torque(self, t):
        k = self.data["thumb"]
        return (k["torque_closed"]+k["rate"]*np.asarray(t))*self.a["spring_rate"]

    def servo_torque(self, turn, moving=1):
        """Torque the servo needs at a spool angle. moving is 1 while it pulls the hand open, 0 to hold it with nothing from friction, -1 on the way back."""
        turn = np.asarray(turn, float)
        now, h, mu = self.pose(turn), 1e-5, self.a["tendon_friction"]
        s = self.data["spool"]
        pull = lambda digit, wrap: np.maximum((self.closing(now[digit], digit)+moving*self.rub(now[digit], digit))/self.arm[digit]*np.exp(moving*mu*wrap), 0)
        lever = np.abs(self.string_index(turn+h)-self.string_index(turn-h))/2/h
        out = pull("index", self.bend("index", turn))*lever       # around the knuckle nothing slides: the string ends on the finger that turns
        on = turn > math.radians(s["lost_deg"])                  # until then the drum stands at its stop
        out = out+on*pull("group", self.bend("group", turn))*self.drum
        t, k = now["thumb"], self.data["thumb"]
        arm = k["lever"]*np.cos(math.radians(k["lever_closed_deg"])-t)
        out = out+on*self.thumb_torque(t)*(1+moving*self.a["hinge_friction"]*.3)/arm*np.exp(moving*mu*.2)*self.drum
        return out*(1+moving*.03)                                 # the spool itself rubs a little on the servo's own bearing

    def share(self, moving=0):
        """The highest torque anywhere on the way, as a share of what the servo may give for a long time."""
        s = self.data["spool"]
        turn = np.radians(np.linspace(s["point_deg"], s["open_deg"], 221))
        return float(self.servo_torque(turn, moving).max()/(self.servo["rated"]*self.a["servo_torque"]))

    # --- grip ----------------------------------------------------------------

    def gap(self, q, x, z, digit="index"):
        """Distance from a point to the skin of a finger, and which half is nearest: (gap, half, direction from the finger to the point)."""
        k, m, t = self.points(q)
        best = None
        for half, (a, b) in enumerate(((k, m), (m, t))):
            r = self.data["finger"]["radius"][half]
            v, w = b-a, np.array([x, z])-a
            near = a+v*np.clip(w@v/(v@v), 0, 1)
            n = np.array([x, z])-near
            d = np.linalg.norm(n)
            if best is None or d-r < best[0]:
                best = d-r, half, n/max(d, 1e-9), near+n/max(d, 1e-9)*r
        return best

    def placed(self, diameter):
        """A rod across the hand, against the palm and the ball of the thumb, and the fingers closed on it: (knuckle angle, x, z), or None if they never reach it."""
        r, (hx, hz), big = diameter/2, self.data["heel"]["at"], self.data["heel"]["radius"]
        x = self.data["palm"]["x"][0]-self.data["palm"]["skin"]-r
        z = hz-math.sqrt((big+r)**2-(x-hx)**2) if abs(x-hx) < big+r else hz
        q = np.linspace(math.radians(5), self.close, 561)
        gaps = np.array([min(self._half_gap(a, x, z, h) for h in (0, 1))-r for a in q])
        hit = np.flatnonzero(gaps <= 0)
        return (float(q[hit[0]]), x, z) if len(hit) else None

    def needed_friction(self, diameter, grams, pull=1., steps=16):
        """The least friction with which a rod stays in the hand, whichever way is down. A rod of the given diameter lies across the palm.

        Palm, ball of the thumb and both finger digits press on it. For a friction value the forces either can or cannot balance the weight,
        the turning of the rod and the torque of the springs, which is a linear programme. The answer is found by halving.
        """
        spot = self.placed(diameter)
        if spot is None:
            return math.inf, None
        q, x, z = spot
        r, c = diameter/2, np.array([x, z])
        half = int(self._half_gap(q, x, z, 1) < self._half_gap(q, x, z, 0))
        heel = np.array(self.data["heel"]["at"])-c
        n, _ = self._normal(q, x, z, half)
        inward = [np.array([-1., 0.]), -heel/np.linalg.norm(heel), n]              # towards the rod: palm, ball of the thumb, finger
        a, _ = self._half(q, half)
        spots = [c-r*v for v in inward]
        h = 1e-5
        frame = self._half(q, half)
        local = [(spots[2]-frame[0])@(frame[1]-frame[0]), across(frame[1]-frame[0], spots[2]-frame[0])]
        def carried(p):                                         # the same spot of the finger after a small turn
            a, b = self._half(p, half)
            v = b-a
            return a+(v*local[0]+np.array([-v[1], v[0]])*local[1])/(v@v)
        speed = (carried(q+h)-carried(q-h))/2/h                 # mm per rad of the knuckle
        torque = pull*sum(float(self.closing(q, d)) for d in ("index", "group"))
        ways = [np.array([1., 0, 0]), np.array([-1., 0, 0]), np.array([0, 1., 0]), np.array([0, 0, 1.]), np.array([0, 0, -1.])]        # x, along the rod, z
        weight = grams*9.81e-3
        angles = np.arange(steps)*2*math.pi/steps

        def holds(mu, way):
            cols, rhs = [], np.array([*(-weight*way), 0., torque])
            for i, (v, s) in enumerate(zip(inward, spots)):
                t = np.array([-v[1], v[0]])
                for g in angles:
                    f = np.array([v[0]+mu*math.cos(g)*t[0], mu*math.sin(g), v[1]+mu*math.cos(g)*t[1]])
                    spin = float(across(s-c, np.array([f[0], f[2]])))
                    work = float(-(np.array([f[0], f[2]])@speed)) if i == 2 else 0.
                    cols.append([*f, spin, -work])
            found = linprog(np.zeros(len(cols)), A_eq=np.array(cols).T, b_eq=rhs, bounds=(0, None), method="highs")
            return found.status == 0
        worst = 0.
        for way in ways:
            lo, hi = 0., 3.
            if not holds(hi, way):
                return math.inf, dict(knuckle_deg=math.degrees(q), z=z)
            for _ in range(12):
                mid = (lo+hi)/2
                lo, hi = (lo, mid) if holds(mid, way) else (mid, hi)
            worst = max(worst, hi)
        push = torque/abs(float(n@speed))
        return worst, dict(knuckle_deg=math.degrees(q), z=z, half=("inner", "outer")[half], push_n=push, limit=q >= self.close-1e-6)

    def _half(self, q, h):
        k, m, t = self.points(q)
        return ((k, m), (m, t))[h]

    def _half_gap(self, q, x, z, h):
        a, b = self._half(q, h)
        v, w = b-a, np.array([x, z])-a
        return float(np.linalg.norm(w-v*np.clip(w@v/(v@v), 0, 1)))-self.data["finger"]["radius"][h]

    def _normal(self, q, x, z, h):
        a, b = self._half(q, h)
        v, w = b-a, np.array([x, z])-a
        near = a+v*np.clip(w@v/(v@v), 0, 1)
        n = np.array([x, z])-near
        return n/np.linalg.norm(n), near

    def touch(self, q, digit="index"):
        """Push of one fingertip square to its own path."""
        h = 1e-5
        speed = np.linalg.norm(self.points(q+h)[2]-self.points(q-h)[2])/2/h
        return float(self.closing(q, digit)/speed)


def corners(keys=None):
    """Every mix of the low and high ends."""
    keys = keys or [k for k in RANGES if k not in ("prop_friction", "servo_play_deg")]
    for ends in itertools.product((0, 2), repeat=len(keys)):
        yield {k: RANGES[k][e] for k, e in zip(keys, ends)}


def main():
    h = Hand()
    s = h.data["spool"]
    print("spool  index  outer  block  thumb   hold  pull  back   (deg and N mm)")
    for d in np.linspace(s["point_deg"], s["open_deg"], 23):
        t = math.radians(d)
        p = h.pose(t)
        print(f"{d:5.0f} {math.degrees(p['index']):6.1f} {math.degrees(h.outer(p['index'])):6.1f} {math.degrees(p['group']):6.1f} {math.degrees(p['thumb']):6.1f}  " + " ".join(f"{float(h.servo_torque(t, m)):5.2f}" for m in (0, 1, -1)))
    print(f"\nservo {h.servo['name']}: holds with {h.share():.0%} of rated, pulls with {h.share(1):.0%}")
    print("spring torque closed and open", [round(float(h.closing(q, 'index')), 2) for q in (h.close, 0)], "tension", [round(float(h.tension(q)), 2) for q in (h.close, 0)])
    print("fingertip push closed, half, open", [round(h.touch(q), 3) for q in (h.close, h.close/2, 0.01)])
    for d in (5, 8, 9, 10, 12, 14, 18, 20, 24):
        mu, where = h.needed_friction(d, 10)
        print(f"rod {d}: friction needed {mu:.2f}", where)
    worst = max(corners(), key=lambda c: Hand(**c).share())
    print(f"worst mix of the uncertainties: holds with {Hand(**worst).share():.0%}, pulls with {max(Hand(**c).share(1) for c in corners()):.0%}")
    print("fingertip closed and open", np.round(h.points(h.close)[2], 1), np.round(h.points(0)[2], 1))


if __name__ == "__main__":
    main()
