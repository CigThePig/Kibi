"""What a program may ask of Kibi's arms, whatever arm is on the shoulder. The partner of hand_command.py, by the same rules. No packages needed.

    arms = Arms({"right": "geared", "left": "fork"}, {"right": "turn", "left": "fixed"}, hang=24)
    arms.wake("right", {"front": 1, "side": 23, "elbow": 12}, now)      # what the servos report when the power comes on
    arms.ask("right", "present", now)                   # a pose of design/arms/scenes.json, or a dict such as {"elbow": 80, "turn": 90}
    arms.at("right", t)                                 # what each servo is told at that moment: angle of the joint, of the servo, and its bus position or pulse
    arms.feel("right", {"front": 3.1, ...}, t)          # what the servos report, 20 to 50 times a second. This is how faults are found

An arm says what it can do before anybody relies on it: arms.can("left") lists its joints and poses. Asking for a wrist that is not there raises
Unsupported and names what would work. Every move starts where the arm is told to be by then, so nothing jumps, and it takes as long as its
slowest joint needs.

Faults end in one of two ways. A joint that is blocked or has gone silent: the whole arm stops, backs off a little and waits. A joint that runs
the wrong way: its servo is switched off at once, because holding would push harder and harder. After that ask() refuses until clear() is called.

The servo of the wrist reports nothing. Where the hand really is, nobody knows, and all that can be felt is its current. So the wrist has to
stand in its middle when the power comes on. It gets no pulses before the first request.
"""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path

from hand_command import SERVO, Unsupported, soft

DESIGN = Path(__file__).resolve().parents[2]/"design"/"arms"
ARM, SCENES = (json.loads((DESIGN/f).read_text(encoding="utf-8")) for f in ("arms.json", "scenes.json"))
PALM_Z = json.loads((DESIGN.parent/"hands"/"hands.json").read_text(encoding="utf-8"))["interface"]["palm_z"]
JOINTS = ("front", "side", "elbow", "turn")
POSES, DRIVE = SCENES["poses"], SCENES["drive"]
FORK = {"front": (-60, 110), "side": (17, 110), "elbow": (0, 115)}
GEARED = {j: tuple(ARM["limits"][k]) for j, k in zip(JOINTS, ("shoulder_pitch", "shoulder_roll", "elbow", "wrist_turn"))}
RATIO = {"turn": ARM["wrist"]["teeth"][0]/ARM["wrist"]["teeth"][1]}         # how much further the joint turns than its servo
WAY = {"front": 1, "side": 1, "elbow": -1, "turn": 1}           # which way a servo on the right side turns, seen from its horn, for a positive joint. The other side is the mirror image
TICKS, COUNTS = 4096/360, 4096                                  # of an STS3032: per deg, and in a whole turn. Its bus knows no position outside 0 to 4095
ZEROS = 1024, 3072                                              # the furthest that any zero may be from the middle, 90 deg
STALL = 441.3                                                   # mN.m of an STS3032, for its torque limit in permille
STEP_US = (SERVO["pulse_us"][1]-SERVO["pulse_us"][0])/SERVO["travel_deg"]


class Fault(RuntimeError):
    """The arm has stopped because of a fault. clear() says that somebody has looked at it."""


class BadZero(Fault):
    """A joint reports an angle that it cannot have."""


@dataclass
class Calibration:
    """How one real arm differs from the drawing. zero: bus position of each servo while its joint is at 0 deg, 2048 by design. Read it with the servo switched on and the
    spring in, so that the teeth lie where they always do and half of their play does not become an error. turned: joints whose servo turns the other way round.
    An arm refuses a zero that leaves part of its travel outside the counts of the servo.

    wrist_us: the pulse at which the palm faces the body. The servo of the wrist has no travel to spare, so every 10 us beside 1500 takes 1.5 deg
    off one end. 66 us still leave the 80 deg that requirements.json asks for. Beyond that, put the gear on the next tooth of the horn.
    """
    zero: dict = field(default_factory=lambda: dict(front=2048, side=2048, elbow=2048))
    turned: tuple = ()
    wrist_us: float = 1500.

    def __post_init__(self):
        if set(self.turned)-set(JOINTS) or set(self.zero) != {"front", "side", "elbow"}:
            raise ValueError(f"The joints of an arm are {', '.join(JOINTS)}")
        if not all(isinstance(v, (int, float)) and ZEROS[0] <= v <= ZEROS[1] for v in self.zero.values()):
            raise ValueError(f"A zero lies between {ZEROS[0]} and {ZEROS[1]}. Further off, put the horn on another tooth")
        if not abs(self.wrist_us-1500) <= 66:
            raise ValueError(f"wrist_us is {self.wrist_us:g}, and only 66 us around 1500 leave 80 deg to both sides. Put the gear on the next tooth of the horn")


@dataclass
class State:
    """What one servo is told at one moment."""
    deg: float                                                  # of the joint
    servo_deg: float                                            # of the servo, seen from its horn
    tell: float | None                                          # bus position of an STS3032, or the pulse of the wrist in us. None: no pulses, or switched off
    limit: int | None = None                                    # torque limit of an STS3032 in permille of its stall torque


def permille(j):
    """The torque limit for the servo of a joint, as it is written into an STS3032. It caps the duty of the motor, and so its speed as well. The small servo of the wrist has none."""
    return None if j == "turn" else round(1000*DRIVE["torque_mNm"][j]/STALL)


def limits(kind, wrist, given=None):
    """{joint: (lowest, highest)} of one arm. given narrows it, as the limits of a configuration do."""
    if kind not in ARM["arms"]:
        raise ValueError(f"There is no arm called {kind}. Known: {', '.join(ARM['arms'])}")
    if kind == "fork" and wrist != "fixed":
        raise Unsupported(f"The fork arm keeps its hand where it is, so its wrist cannot be {wrist}. The geared arm can turn it")
    out = dict(FORK if kind == "fork" else GEARED)
    if wrist != "turn":
        out.pop("turn", None)
    return {j: (max(v[0], (given or {}).get(j, v)[0]), min(v[1], (given or {}).get(j, v)[1])) for j, v in out.items()}


class Arm:
    """One arm on one side, with a plan of where each joint goes. lengths: from shoulder to elbow and on to the palm in mm. Only the fork arm comes in other lengths."""

    def __init__(self, kind="fork", wrist="fixed", side="right", hang=None, given=None, calibration=None, lengths=(55., 55.)):
        if side not in ("right", "left"):
            raise ValueError(f"An arm is right or left, not {side}")
        self.kind, self.wrist, self.side, self.calibration, self.lengths = kind, wrist, side, calibration or Calibration(), tuple(map(float, lengths))
        self.limits = limits(kind, wrist, given)
        for j, v in self.calibration.zero.items():              # wherever the joint can stand, the servo has to have a count for it
            ends = [self.way(j)*TICKS*deg for deg in (self.limits[j][0]-DRIVE["outside_deg"], self.limits[j][1]+DRIVE["outside_deg"])]
            low, high = max(ZEROS[0], math.ceil(-min(ends))), min(ZEROS[1], math.floor(COUNTS-1-max(ends)))
            if not low <= v <= high:
                raise ValueError(f"With its zero at {v:g} the {side} {j} would leave the counts of its servo, which go from 0 to {COUNTS-1}. Put its horn on another tooth, so that the zero lies between {low} and {high}")
        if "turn" in self.limits:                               # a zero beside the middle takes something off one end
            off = self.way("turn")*(self.calibration.wrist_us-1500)/STEP_US*RATIO["turn"]
            low, high = self.limits["turn"]
            self.limits["turn"] = max(low, -90-min(off, 0)), min(high, 90-max(off, 0))
        self.hang = self.limits["side"][0] if hang is None else hang
        self.joints = tuple(self.limits)
        self.plan = {j: [(-math.inf, -math.inf, v, v)] for j, v in self.pose("rest").items()}
        self.awake, self.asked_wrist, self.fault, self.off = False, False, None, set()
        self.late, self.answered, self.starts, self.woke, self.wrist_since = {}, {}, {}, 0., None        # what feel() remembers

    @property
    def can(self):
        """The poses that this arm can take. The others need a wrist that turns, or more travel."""
        return tuple(k for k in POSES if self.misses(POSES[k]) is None)

    def misses(self, pose):
        for j, v in pose.items():
            v = self.hang if v == "hang" else v
            if j == "says" or j == "turn" and v == 0 and "turn" not in self.limits:
                continue
            if j not in self.limits:
                return f"it has no {j if j != 'turn' else 'wrist that turns'}"
            if not self.limits[j][0]-1e-9 <= v <= self.limits[j][1]+1e-9:
                return f"its {j} turns from {self.limits[j][0]:g} to {self.limits[j][1]:g} deg and would have to go to {v:g}"
        return None

    def pose(self, what):
        """{joint: deg} of a named pose, or of a dict with some joints."""
        if isinstance(what, str) and what not in POSES:
            raise Unsupported(f"There is no pose called {what}. This arm can take {', '.join(self.can)}")
        want = POSES[what] if isinstance(what, str) else dict(what)
        if set(want)-{*JOINTS, "says"} or not all(k == "says" or v == "hang" or isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for k, v in want.items()):
            raise ValueError(f"A pose gives deg for some of {', '.join(JOINTS)}")
        why = self.misses(want)
        if why:
            raise Unsupported(f"The {self.side} arm ({self.kind}, wrist {self.wrist}) cannot take {what if isinstance(what, str) else 'this pose'}: {why}. It can take {', '.join(k for k in POSES if self.misses(POSES[k]) is None)}")
        return {j: float(self.hang if want[j] == "hang" else want[j]) for j in self.limits if j in want}

    # --- moves
    def wake(self, seen, now=0.):
        """The power is on and the servos have reported where they are. The plan starts there, not where the arm should be."""
        if set(seen) != set(self.joints)-{"turn"}:
            raise Fault(f"The {self.side} arm needs a report from {', '.join(j for j in self.joints if j != 'turn')} before it moves, and got one from {', '.join(seen) or 'none'}")
        for j, v in seen.items():
            low, high = self.limits[j]
            if not low-DRIVE["outside_deg"] <= v <= high+DRIVE["outside_deg"]:
                raise BadZero(f"The {self.side} {j} reports {v:.0f} deg and can only be between {low:g} and {high:g}. Its zero is wrong, or its horn sits on another tooth. Calibrate it before it moves")
            v = min(max(v, low), high)
            self.plan[j] = [(-math.inf, -math.inf, v, v)]
        self.awake, self.woke, self.late, self.answered, self.starts = True, now, {}, {}, {}

    def ask(self, what, now=0., seconds=None):
        """Start a move at the time now. Returns when it will be done."""
        want = self.pose(what)
        if self.fault:
            raise Fault(f"The {self.side} arm has stopped: {self.fault}. Look at it, then call clear()")
        if not self.awake:
            raise Fault(f"The {self.side} arm does not know yet where it is. Call wake() with what its servos report")
        if seconds is not None and not (isinstance(seconds, (int, float)) and math.isfinite(seconds) and seconds > 0):
            raise ValueError("seconds has to be a positive number")
        start = {j: self.deg(j, now) for j in self.joints}
        least = max((1.875*abs(v-start[j])/DRIVE["fastest"][j] for j, v in want.items()), default=0.)     # a soft move is 1.875 times as fast in its middle as on average
        took = max(least, seconds or .3)
        for j in self.joints:                                   # a joint that is not named stops where it is
            self.plan[j] = [(now, now+took, start[j], want.get(j, start[j]))]
        self.asked_wrist |= "turn" in want
        return now+took

    def follow(self, tracks, now=0.):
        """A whole scene: {joint: [[time, deg], ...]}, in time from now. It has to start where the arm is."""
        for j, points in tracks.items():
            for _, v in points:
                self.pose({j: v})
            if abs(points[0][1]-self.deg(j, now)) > 1:
                raise ValueError(f"The scene starts with {j} at {points[0][1]:g} deg and the arm is at {self.deg(j, now):.0f}. Ask for its first pose before")
            for (a, u), (b, v) in zip(points, points[1:]):
                if 1.875*abs(v-u) > DRIVE["fastest"][j]*(b-a)*1.001:
                    raise ValueError(f"{j} would have to turn {abs(v-u):g} deg in {b-a:.2g} s, which is faster than {DRIVE['fastest'][j]} deg/s")
        if self.fault or not self.awake:
            self.ask({}, now)                                   # says why not
        for j, points in tracks.items():
            self.plan[j] = [(now, now, points[0][1], points[0][1])]+[(now+a, now+b, u, v) for (a, u), (b, v) in zip(points, points[1:])]
        self.asked_wrist |= "turn" in tracks

    def deg(self, j, t):
        """Where a joint is told to be at the time t."""
        a, b, start, stop = self.leg(j, t)
        out = start+(stop-start)*soft((t-a)/(b-a) if b > a else float(t >= a))
        return min(max(out, self.limits[j][0]), self.limits[j][1])

    def leg(self, j, t):
        """The stretch of its plan that a joint is on at the time t: when it starts and ends, and from where to where it goes."""
        return next((v for v in reversed(self.plan[j]) if t >= v[0]), self.plan[j][0])

    def way(self, j):
        return WAY[j]*(1 if self.side == "right" or j == "elbow" and self.kind == "geared" else -1)*(-1 if j in self.calibration.turned else 1)*(-1 if j == "elbow" and self.kind == "fork" else 1)

    def at(self, t):
        """{joint: what its servo is told at the time t}."""
        out = {}
        for j in self.joints:
            deg = self.deg(j, t)
            turn = self.way(j)*deg/RATIO.get(j, 1.)
            if j == "turn":
                out[j] = State(deg, turn, self.calibration.wrist_us+turn*STEP_US if self.asked_wrist and j not in self.off else None)
            else:
                out[j] = State(deg, turn, None if j in self.off or not self.awake else round(self.calibration.zero[j]+turn*TICKS), permille(j))
        return out

    def report(self, j, ticks):
        """The angle of a joint from the position that its servo sends back."""
        return (ticks-self.calibration.zero[j])/TICKS*self.way(j)*RATIO.get(j, 1.)

    # --- faults
    def feel(self, seen, now, wrist_a=0.):
        """Tell the arm what its servos report, {joint: deg}, with a joint left out if it did not answer, and the current of the wrist. Returns the fault, or None."""
        if self.fault or not self.awake:
            return self.fault
        for j in (j for j in self.joints if j != "turn"):
            if j not in seen:
                if now-self.answered.get(j, self.woke) > DRIVE["silent_s"]:
                    self.stop(now, f"{j} has not answered for {DRIVE['silent_s']:g} s", hold=None)
                    return self.fault
                continue
            self.answered[j] = now
            want, (_, _, start, stop) = self.deg(j, now), self.leg(j, now)
            way = int(stop > start)-int(stop < start)
            if j not in self.starts or way and way != self.starts[j][0]:    # it turns round here. Pauses and further steps the same way count as one move
                self.starts[j] = way, start, way*min(way*seen[j], way*start)    # in full swing it lags behind, and first has to get to where it turns
            asked, gone = want-self.starts[j][1], seen[j]-self.starts[j][2]
            if abs(asked) > DRIVE["wrong_way_deg"] and gone*asked < 0 and abs(gone) > DRIVE["wrong_way_deg"]:
                self.off.add(j)
                self.stop(now, f"{j} runs the wrong way. Its servo is off. It is either turned in the calibration or has lost its zero", hold=None)
                return self.fault
            was = self.deg(j, now-DRIVE["late_s"])              # a sound servo runs a little behind, and in a fast move that is many deg
            astray = max(min(want, was)-seen[j], seen[j]-max(want, was))
            if astray > DRIVE["blocked_deg"]:
                self.late.setdefault(j, now)
                if now-self.late[j] >= DRIVE["blocked_s"]:
                    self.stop(now, f"{j} is {astray:.0f} deg from where it should be. Something holds it, or a gear slips", hold=seen)
                    return self.fault
            else:
                self.late.pop(j, None)
        if wrist_a < DRIVE["blocked_a"]:
            self.wrist_since = None
        elif self.wrist_since is None:
            self.wrist_since = now
        elif now-self.wrist_since >= DRIVE["blocked_wrist_s"]:
            self.off.add("turn")                                # the hand turns freely then, which lets go of whatever was in its way
            self.stop(now, "the wrist is blocked. Its pulses are off", hold=None)
        return self.fault

    def stop(self, now, why, hold=None):
        """Every joint stays where it is. With hold, the angles that were reported, a joint that pressed against something also backs off by a few deg."""
        self.fault = why
        for j in self.joints:
            told = self.deg(j, now)
            v = told
            if hold and j in hold and abs(told-hold[j]) > DRIVE["blocked_deg"]/2:
                v = hold[j]-math.copysign(DRIVE["retreat_deg"], told-hold[j])
            v = min(max(v, self.limits[j][0]), self.limits[j][1])
            self.plan[j] = [(-math.inf, -math.inf, v, v)]

    def clear(self):
        """Somebody has looked at the arm. It has to report where it is before it moves again."""
        self.fault, self.awake, self.off, self.wrist_since, self.asked_wrist = None, False, set(), None, False

    # --- where the hand is
    def where(self, pose):
        """The middle of the palm in mm from the shoulder, which way the palm faces and which way the fingers point: outward, forward, up. The same for both sides."""
        q = {**self.pose("rest"), "turn": float(self.wrist) if isinstance(self.wrist, (int, float)) else 0., **pose}
        if self.kind == "geared":
            out, front, long, back, low = ARM["upper"]["apart"]/2, ARM["shoulder"]["y"], ARM["upper"]["long"], ARM["wrist"]["behind"], 110-ARM["upper"]["long"]
        else:
            out, front, (long, low), back = 0., 0., self.lengths, 0.
        r = times(turned((1, 0, 0), q["front"]), turned((0, -1, 0), q["side"]))
        elbow = turn(r, (out, front, -long))
        r = times(r, turned((1, 0, 0), q["elbow"]))
        palm = tuple(a+b for a, b in zip(elbow, turn(r, (0, -back, -low))))
        r = times(r, turned((0, 0, -1), q["turn"]))
        return palm, turn(r, (-1, 0, 0)), turn(r, (0, 0, -1))

    def point_at(self, target, elbow=15., miss=.5):
        """{front, side, elbow} that send the line from the palm along the fingers through a target, given in mm from the shoulder: outward, forward, up. miss: by how many deg it may
        point beside."""
        low, found = self.limits["side"][0], []
        for side, front in ((side, front) for side in (max(low, 10.), 60., 105.) for front in (80., 0., -50.)):      # from one start alone it may end at a pose that no joint reaches
            q, beside = self.aimed(target, elbow, front, side)
            found.append((beside, q))
            if beside < miss and self.misses(q) is None:
                return self.pose(q)
        beside, q = min(found, key=lambda v: v[0])
        if beside < miss:
            return self.pose(q)                                 # which says what joint is in the way
        raise Unsupported(f"The {self.side} arm ({self.kind}, wrist {self.wrist}) cannot point at {', '.join(f'{v:g}' for v in target)} mm with its elbow at {elbow:g} deg. The best it finds is {beside:.0f} deg beside")

    def aimed(self, target, elbow, front, side):
        """Newton's way from one start toward a pose that points at a target, and by how many deg that still points beside it."""
        q = [front, side]

        def look(q):
            palm, _, way = self.where(dict(front=q[0], side=q[1], elbow=elbow))
            to = [a-b for a, b in zip(target, palm)]
            far = max(math.sqrt(sum(v*v for v in to)), 1e-9)
            return way, [v/far for v in to]

        def miss(q):
            way, to = look(q)
            return [way[0]-to[0], way[2]-to[2]]
        for _ in range(40):
            m = miss(q)
            a, b = ([(u-v)/1e-3 for u, v in zip(miss([q[0]+1e-3*(i == 0), q[1]+1e-3*(i == 1)]), m)] for i in (0, 1))
            det = a[0]*b[1]-a[1]*b[0]
            if abs(det) < 1e-12:
                break
            d = (m[0]*b[1]-m[1]*b[0])/det, (a[0]*m[1]-a[1]*m[0])/det
            q = [q[0]-max(-15., min(15., d[0])), min(max(q[1]-max(-15., min(15., d[1])), self.limits["side"][0]), self.limits["side"][1])]
        if not -180 < q[0] <= 180:
            q[0] = 180-(180-q[0]) % 360
        way, to = look(q)                                       # forward counts here too: a target behind has the same outward and upward part as one in front
        return dict(front=q[0], side=q[1], elbow=elbow), math.degrees(math.acos(min(max(sum(a*b for a, b in zip(way, to)), -1.), 1.)))


def turned(axis, deg):
    c, s, (x, y, z) = math.cos(math.radians(deg)), math.sin(math.radians(deg)), axis
    return ((c+x*x*(1-c), x*y*(1-c)-z*s, x*z*(1-c)+y*s), (y*x*(1-c)+z*s, c+y*y*(1-c), y*z*(1-c)-x*s), (z*x*(1-c)-y*s, z*y*(1-c)+x*s, c+z*z*(1-c)))


def times(a, b):
    return tuple(tuple(sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def turn(r, v):
    return tuple(sum(r[i][k]*v[k] for k in range(3)) for i in range(3))


class Arms:
    """Both arms of one Kibi, by the arms, wrists, limits, hang_deg and arm lengths of its body."""

    def __init__(self, kinds, wrists="fixed", hang=None, given=None, calibration=None, lengths=(55., 55.)):
        kinds, wrists = (dict.fromkeys(("right", "left"), v) if not isinstance(v, dict) else v for v in (kinds, wrists))
        if set(kinds) != {"right", "left"} or set(wrists) != {"right", "left"}:
            raise ValueError("Name the arm of the right and of the left side")
        self.arms = {s: Arm(kinds[s], wrists[s], s, hang, given, (calibration or {}).get(s), lengths) for s in kinds}

    @classmethod
    def of(cls, robot, calibration=None):
        """The arms of a body as engine/character/body.py builds it. Its lengths come from the drawing, because half of a short arm has no room for servo and hand."""
        c = robot.dims["config"]
        lim = c["limits"]
        return cls(c["arms"], c["wrists"], c["hang_deg"], {j: tuple(lim[k]) for j, k in zip(JOINTS, ("shoulder_pitch", "shoulder_roll", "elbow", "wrist_turn")) if k in lim}, calibration, robot.dims["arm"])

    def __getitem__(self, side):
        if side not in self.arms:
            raise ValueError(f"An arm is right or left, not {side}")
        return self.arms[side]

    def can(self, side):
        return self[side].can

    def wake(self, side, seen, now=0.):
        return self[side].wake(seen, now)

    def ask(self, side, what, now=0., seconds=None):
        return self[side].ask(what, now, seconds)

    def feel(self, side, seen, now, wrist_a=0.):
        return self[side].feel(seen, now, wrist_a)

    def at(self, side, t):
        return self[side].at(t)


def tracks(name, arm, miss=.5):
    """What one arm does in a scene, {joint: [[time, deg], ...]}, for the joints it has. A scene needs a turning wrist only where it asks for one. miss: as in Arm.point_at."""
    s = SCENES["scenes"][name]
    if "arm" in s:
        out = {j: [[t, arm.hang if v == "hang" else float(v)] for t, v in points] for j, points in s["arm"].items() if j in arm.joints or j == "turn" and any(v for _, v in points)}
    elif "targets_mm" in s:
        rest, poses = arm.pose("rest"), [arm.point_at(p, s["elbow"], miss) for p in s["targets_mm"]]
        out = {}
        for j in ("front", "side", "elbow"):
            out[j] = [[s["at_s"][0][0], rest[j]]]
            for (_, there, leave), p in zip(s["at_s"], poses):
                out[j] += [[there, p[j]], [leave, p[j]]]
            out[j].append([s["home_s"][1], rest[j]])
    else:
        raise Unsupported(f"{name} is planned by the trials of the whole body")
    for j, points in out.items():
        for _, v in points:
            arm.pose({j: v})
    return out
