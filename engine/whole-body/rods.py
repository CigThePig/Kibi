"""Servos that turn a joint through a crank and a rod, or through a fixed ratio, instead of sitting on its axis.

A leg of this kind keeps its joints, so every pose, trial and measure stays in joint angles. What changes is what a servo feels: its angle is a
function of one or two joint angles, and by virtual work its torque reaches the joints times the slope of that function. Two servos can share two joints.

dims["rods"] of a robot holds one record for every servo that does not sit on its joint, under the name of the joint it is listed with:

    {"kind": "ratio", "joints": {joint: servo degrees per joint degree}}                       gears, a belt, or a first guess
    {"kind": "rod", "centre", "axis", "zero", "radius", "length", "ball", "chain", "branch"}   a crank on the servo, a rod with a ball at both ends, a ball on the driven part

A rod is given in the frame of the link that carries the servo: the crank turns about axis through centre, and points along zero when the servo is at 0.
chain lists the joints between that link and the part with the ball, as [joint, sign, at, axis], and ball is in the frame of that part.
"length" is left out when the rod is cut to put the crank at zero while every joint is at 0.
Lengths in mm, angles in rad. Nothing here knows about the simulator, so a controller can run the same sums.
"""
import math

import numpy as np

LEAST_SINE = .25                # of the angle between rod and crank, and rod and lever. Below it the rod pushes almost through an axis: force grows without bound and so does play


class Unreachable(ValueError):
    """A pose no servo angle can give. It is refused, never bent into the nearest one that works."""


def unit(v):
    v = np.array(v, float)
    return v/np.linalg.norm(v)


def turned(v, axis, angle):
    """v turned about a unit axis, for whole arrays of angles. Rodrigues' formula."""
    c, s = np.cos(angle)[..., None], np.sin(angle)[..., None]
    return v*c+np.cross(axis, v)*s+axis*(v@axis if v.ndim == 1 else (v*axis).sum(-1))[..., None]*(1-c)


class Rod:
    """One crank, rod and lever, solved exactly."""

    def __init__(self, r):
        self.centre, self.axis = np.array(r["centre"], float), unit(r["axis"])
        zero = np.array(r["zero"], float)
        self.x = unit(zero-self.axis*(zero@self.axis))          # where the crank points at 0
        self.y = np.cross(self.axis, self.x)
        self.radius, self.ball = float(r["radius"]), np.array(r["ball"], float)
        self.chain = [(j, float(sign), np.array(at, float), unit(axis)) for j, sign, at, axis in r["chain"]]
        self.joints = [c[0] for c in self.chain]
        self.lift = float(r.get("lift", 0.))                    # how far the ball of the crank stands off the plane through centre, along the axis
        tip = self.centre+self.axis*self.lift+self.x*self.radius
        self.length = float(r["length"]) if "length" in r else float(np.linalg.norm(self.lever([0.]*len(self.chain))[0]-tip))
        # Two crank angles fit every lever. Keep the one the rod was cut for.
        self.branch = r.get("branch")
        if self.branch is None:
            best = [abs(float(self._solve(np.array([0.]*len(self.chain)), b)[0])) for b in (1, -1)]
            self.branch = 1 if best[0] <= best[1] else -1
        self.offset = 0. if "length" not in r else float(self._solve(np.array([0.]*len(self.chain)), self.branch)[0])
        self.sign = 1.
        slope = self(np.zeros(len(self.chain)))[1]
        self.sign = -1. if slope[0] < 0 else 1.                 # a servo counts up when its first joint does

    def lever(self, q):
        """The ball on the driven part, and how it moves with each joint. q has the joints last."""
        q = np.asarray(q, float)
        point = np.broadcast_to(self.ball, (*q.shape[:-1], 3))
        moves = []
        for i in range(len(self.chain)-1, -1, -1):
            _, sign, at, axis = self.chain[i]
            point = turned(point, axis, sign*q[..., i])
            moves = [turned(m, axis, sign*q[..., i]) for m in moves]+[sign*np.cross(axis, point)]
            point = point+at
        return point, moves[::-1]

    def _solve(self, q, branch):
        ball, moves = self.lever(q)
        u = ball-self.centre-self.axis*self.lift
        a, b = u@self.x, u@self.y
        reach = np.hypot(a, b)
        k = ((u*u).sum(-1)+self.radius**2-self.length**2)/(2*self.radius*reach)
        if np.any(np.abs(k) > 1) or not np.all(np.isfinite(k)):
            raise Unreachable("the rod is too short or too long for this pose")
        turn = np.arctan2(b, a)+branch*np.arccos(k)
        turn = (turn+math.pi) % (2*math.pi)-math.pi
        return turn, ball, moves

    def __call__(self, q):
        """Servo angle, and its slope for each joint of the chain."""
        turn, ball, moves = self._solve(np.asarray(q, float), self.branch)
        rod, out = self._rod(turn, ball)
        across = (rod*out).sum(-1)*self.radius
        slope = np.stack([(rod*m).sum(-1)/across for m in moves], -1)
        return self.sign*(turn-self.offset), self.sign*slope

    def _rod(self, turn, ball):
        c, s = np.cos(turn)[..., None], np.sin(turn)[..., None]
        tip = self.centre+self.axis*self.lift+self.radius*(self.x*c+self.y*s)
        return (ball-tip)/self.length, self.y*c-self.x*s

    def shape(self, q):
        """For checks and drawings: tip of the crank, ball, unit vector along the rod, and the sines of the angles the rod makes with crank and lever."""
        turn, ball, moves = self._solve(np.asarray(q, float), self.branch)
        rod, out = self._rod(turn, ball)
        lever = np.stack(moves, -2)
        arm = np.linalg.norm(lever, axis=-1)
        return dict(turn=self.sign*(turn-self.offset), tip=ball-rod*self.length, ball=ball, rod=rod, crank_sine=np.abs((rod*out).sum(-1)), lever_sine=np.abs((rod[..., None, :]*lever).sum(-1))/np.maximum(arm, 1e-9))


def hung(row, rod, q):
    """(turn, place) of a crank and of its rod in the frame of the link that carries the servo, for the joint angles in its chain, in rad.

    The crank's own z leaves the servo and its x points at its ball. The rod's own z runs from the ball of the crank to that of the lever.
    With "side" -1 their x is turned round, so a left part is the mirror image of a right one in these frames too.
    """
    m, a, f = row.get("side", 1.), rod.axis, rod.shape(np.asarray(q, float))
    d, p = m*unit(f["tip"]-rod.centre), f["rod"]
    x = m*unit(a-p*(a@p))
    return (np.column_stack([d, np.cross(a, d), a]), rod.centre), (np.column_stack([x, np.cross(p, x), p]), f["tip"])


class Table:
    """Rods with one joint each, looked up instead of solved, because a simulator asks 2000 times a second. Between two entries runs the cubic that has the exact angle and
    slope at both, which is off by less than a billionth of a degree. A pose outside the table is solved exactly, and refused if no servo angle gives it."""
    STEPS, SPARE = 2048, math.radians(8)                        # entries, and how far they go beyond the limits of the joint

    def __init__(self, rods, limits):
        self.rods = rods
        ends = np.array([self.ends(r, *lim) for r, lim in zip(rods, limits)])
        self.low, self.step = ends[:, 0], (ends[:, 1]-ends[:, 0])/self.STEPS
        rows = [r(np.linspace(a, b, self.STEPS+1)[:, None]) for r, (a, b) in zip(rods, ends)]
        self.turn, self.slope = np.array([t for t, _ in rows]), np.array([k[:, 0] for _, k in rows])*self.step[:, None]
        self.row = np.arange(len(rods))

    def ends(self, rod, low, high):
        out = []
        for edge, way in ((low, -1), (high, 1)):
            for spare in (self.SPARE, self.SPARE/2, self.SPARE/4, 0.):
                try:
                    if min(rod.shape([edge+way*spare])[k] for k in ("crank_sine",)) > .1:
                        out.append(edge+way*spare)
                        break
                except Unreachable:
                    continue
            else:
                raise Unreachable("the rod does not reach over all the travel of its joint")
        return out

    def __call__(self, q):
        """Servo angles and slopes for the joint angles q, one per rod in the last place."""
        u = (q-self.low)/self.step
        i = np.floor(u).astype(int)
        if i.min() < 0 or i.max() >= self.STEPS:
            rows = [r(q[..., [k]]) for k, r in enumerate(self.rods)]
            return np.stack([t for t, _ in rows], -1), np.stack([k[..., 0] for _, k in rows], -1)
        t = u-i
        a, b, ka, kb = self.turn[self.row, i], self.turn[self.row, i+1], self.slope[self.row, i], self.slope[self.row, i+1]
        d = b-a
        c2, c3 = 3*d-2*ka-kb, ka+kb-2*d
        return a+t*(ka+t*(c2+t*c3)), (ka+t*(2*c2+3*t*c3))/self.step


class Train:
    """All servos of a robot at once: servo angles from joint angles, and torques the other way. Order is that of robot.driven."""

    def __init__(self, robot):
        self.names = [j.name for j in robot.driven]
        self.at = {n: i for i, n in enumerate(self.names)}
        self.rows = robot.dims.get("rods") or {}
        self.rods = {n: Rod(r) for n, r in self.rows.items() if r["kind"] == "rod"}
        self.kept = np.array([self.rows.get(n, {}).get("efficiency", 1.) for n in self.names])         # share of its torque that friction in the rod ends leaves
        self.fixed = np.eye(len(self.names))
        for n, r in self.rows.items():
            i = self.at[n]
            self.fixed[i, i] = 0.
            if r["kind"] == "ratio":
                for j, k in r["joints"].items():
                    self.fixed[i, self.at[j]] = k
            elif r["kind"] != "rod":
                raise ValueError(f"Unknown kind of drive {r['kind']}")
        alone = [n for n, r in self.rods.items() if len(r.joints) == 1]
        lim = {j.name: np.radians(j.limits) for j in robot.driven}
        self.table = Table([self.rods[n] for n in alone], [lim[self.rods[n].joints[0]] for n in alone]) if alone else None
        self.servo, self.moved = np.array([self.at[n] for n in alone], int), np.array([self.at[self.rods[n].joints[0]] for n in alone], int)
        self.picks = [(self.at[n], r, [self.at[j] for j in r.joints]) for n, r in self.rods.items() if n not in alone]          # those that share joints are solved each time

    def __bool__(self):
        return bool(self.rows)

    def turn(self, q):
        """Servo angles for joint angles in rad, which may have time in front."""
        return self.both(q)[0]

    def slope(self, q):
        """Servo angle per joint angle, as a matrix: rows are servos, columns are joints."""
        return self.both(q)[1]

    def both(self, q):
        q = np.asarray(q, float)
        out, k = q@self.fixed.T, np.broadcast_to(self.fixed, (*q.shape[:-1], *self.fixed.shape)).copy()
        if self.table:
            out[..., self.servo], k[..., self.servo, self.moved] = self.table(q[..., self.moved])
        for i, rod, of in self.picks:
            out[..., i], slope = rod(q[..., of])
            for m, j in enumerate(of):
                k[..., i, j] = slope[..., m]
        return out, k

    def torque(self, q, joint):
        """What has to arrive at the cranks for these joint torques. Power in is power out, so the joints' torque is the slope's transpose times the servos'. This also loads the rods."""
        k = self.slope(q)
        return np.linalg.solve(np.swapaxes(k, -1, -2), np.asarray(joint, float)[..., None])[..., 0]

    def motor(self, q, joint):
        """What the motors have to be good for, to be held against their ratings: torque() and what the ends of the rods lose. The simulator takes the same share off the ratings instead."""
        return self.torque(q, joint)/self.kept

    def span(self, robot, grid=9):
        """Lowest and highest angle of every servo within the limits of its joints. Beyond them a joint meets its stop first."""
        lim = {j.name: np.radians(j.limits) for j in robot.driven}
        low, high = np.array([lim[n][0] for n in self.names]), np.array([lim[n][1] for n in self.names])
        for n, r in self.rows.items():
            i = self.at[n]
            of = list(r["joints"]) if r["kind"] == "ratio" else self.rods[n].joints
            mesh = np.stack([m.ravel() for m in np.meshgrid(*(np.linspace(*lim[j], grid) for j in of), indexing="ij")], -1)
            turns = mesh@np.array(list(r["joints"].values())) if r["kind"] == "ratio" else self.rods[n](mesh)[0]
            low[i], high[i] = turns.min(), turns.max()
        return low, high

    def joint(self, turn, guess, rounds=12):
        """Joint angles from servo angles, by Newton from a pose nearby. This is what a controller can know from its encoders."""
        q = np.array(guess, float)
        for _ in range(rounds):
            now, k = self.both(q)
            step = np.linalg.solve(k, np.asarray(turn, float)-now)
            q = q+step
            if np.abs(step).max() < 1e-10:
                return q
        raise Unreachable("no joint angles belong to these servo angles")
