"""What a program may ask of Kibi's hands, whatever hand is plugged in. No packages needed, so the same rules can go onto the controller.

    hands = Hands({"right": "one", "left": "open"})
    hands.ask("right", "open")                      # or relax, present, point, grasp, release
    hands.ask("right", "to", .3, seconds=1.2)       # 0 is closed, 1 is open
    hands.at("right", t)                            # what the servo is told at that moment: angle, pulse, whether it is on at all

A hand says what it can do before anybody relies on it: Hands.can("left") lists it. Asking for more raises Unsupported and names what would work.
A hand without a motor keeps its one shape. It can be asked for that shape and nothing else.

The servo reports nothing. "grasp" means that it lets go and the springs close the fingers. Whether they hold something, nobody knows. All
that can be felt is the current of a hand, over a small resistor: Hands.feel("right", amps, t) stops a servo that something blocks.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

DESIGN = Path(__file__).resolve().parents[2]/"design"/"hands"
BOOK = json.loads((DESIGN/"hands.json").read_text(encoding="utf-8"))
SERVO = json.loads((DESIGN/"parts.json").read_text(encoding="utf-8"))["servos"]["FS0307"]
KINDS, WAYS, SPOOL = BOOK["kinds"], {k: v for k, v in BOOK["gestures"].items() if k != "note"}, BOOK["spool"]
FIXED = {"open": ("open", "present"), "relaxed": ("relax",), "point": ("point",), "cradle": ("cradle",), "mitten": ("closed",)}     # what a hand without a motor shows all the time
ASK = {"open": "open", "relax": "relax", "present": "present", "point": "point", "closed": "closed", "grasp": "closed", "release": "open"}
FASTEST = 400.                                                  # deg/s of the spool, 60 percent of what the servo does without a load
LET_GO_S = .4                                                   # after this long at rest and closed, the pulses stop: the springs hold, and the servo draws and heats nothing
BLOCKED_A = .35                                                 # a moving servo stays below 0.2 A and a blocked one takes 0.5, or 0.4 from a low battery
BLOCKED_S = .5                                                  # starting up takes less
SOFT_RELEASE_S = .9                                             # a release starts slowly, so that nothing is flicked away
TRIM_US = (SERVO["travel_deg"]/2-max(SPOOL["open_deg"], -SPOOL["point_deg"]))*(SERVO["pulse_us"][1]-SERVO["pulse_us"][0])/SERVO["travel_deg"]       # the most that calibration may move the zero before an end of the travel gets out of reach


class Unsupported(ValueError):
    """The hand that is plugged in cannot do this."""


@dataclass
class Calibration:
    """How one real hand differs from the drawing. zero_us is the pulse at which the fingers have just closed and the drum is about to touch its stop.

    open_deg and point_deg are where the fingers are just straight. If a knuckle prints 0.15 mm thinner, that is a few deg earlier, and a
    servo sent to 55 deg would pull against the stop of the finger with nearly all it may give for long. So find them on the first run.
    """
    zero_us: float = 1500.
    open_deg: float = float(SPOOL["open_deg"])
    point_deg: float = float(SPOOL["point_deg"])
    turned: bool = False                                        # set this if a servo turns the other way round

    def __post_init__(self):
        if not abs(self.zero_us-1500) <= TRIM_US:
            raise ValueError(f"zero_us is {self.zero_us:g}, and only {TRIM_US:g} us around 1500 leave room for both ends. Put the horn on the next tooth, or print a hub whose bed for the horn is turned: hand_first.py makes them")
        if not .8*SPOOL["open_deg"] <= self.open_deg <= SPOOL["open_deg"] or not SPOOL["point_deg"] <= self.point_deg <= .8*SPOOL["point_deg"]:
            raise ValueError(f"The fingers are straight at {self.open_deg:g} and {self.point_deg:g} deg. It should be {.8*SPOOL['open_deg']:g} to {SPOOL['open_deg']:g}, and the same to the other side. Check the length of the strings")


@dataclass
class State:
    """What the servo is told at one moment."""
    spool_deg: float
    opening: float                                              # 0 closed, 1 open. Pointing counts as 0
    pulse_us: float | None                                      # None: no pulses, the servo is limp


def soft(u):
    """From 0 to 1 without a jerk at either end."""
    u = min(max(u, 0.), 1.)
    return u*u*u*(10-15*u+6*u*u)


def moves(kind):
    if kind not in KINDS:
        raise ValueError(f"There is no hand called {kind}. Known: {', '.join(KINDS)}")
    return kind not in FIXED


class Hand:
    """One hand on one side, with a plan of where its servo goes."""

    def __init__(self, kind="mitten", side="right", calibration=None):
        self.moves = moves(kind)
        if side not in ("right", "left"):
            raise ValueError(f"A hand is right or left, not {side}")
        self.kind, self.side, self.calibration = kind, side, calibration or Calibration()
        self.plan = []                                          # (start, end, from, to) in s and deg of the spool, one after the other
        self.name, self.since, self.gave_up = "closed", None, False

    @property
    def can(self):
        return (*ASK, "to") if self.moves else FIXED[self.kind]

    def ask(self, what, opening=None, seconds=None, now=0.):
        """Start a move at the time now. Returns when it will be done. The way starts wherever the hand is by then, so nothing jumps."""
        if what not in self.can:
            word = f"It can do {', '.join(self.can)}" if self.moves else f"It has no motor and always shows {' and '.join(self.can)}. Plug in the hand called one to move fingers"
            raise Unsupported(f"The {self.side} hand ({self.kind}) cannot {what}. {word}")
        if (opening is not None) != (what == "to"):
            raise ValueError("Give an opening from 0 to 1 with to, and only with that")
        if opening is not None and not (isinstance(opening, (int, float)) and not isinstance(opening, bool) and 0 <= opening <= 1):
            raise ValueError(f"The opening goes from 0 (closed) to 1 (open), not {opening}")
        if seconds is not None and not (isinstance(seconds, (int, float)) and math.isfinite(seconds) and seconds > 0):
            raise ValueError("seconds has to be a positive number")
        if not self.moves:
            return now
        goal = opening*SPOOL["open_deg"] if what == "to" else float(WAYS[ASK[what]]["spool"])
        start = self.at(now).spool_deg
        usual = WAYS[ASK[what]]["seconds"] if what != "to" else .5
        if what == "release":
            usual = SOFT_RELEASE_S
        way = [goal] if start*goal >= 0 else [0., goal]         # from pointing to open and back the hand closes first, or two strings would pull at once
        self.plan, self.name, self.since, self.gave_up = [], what, None, False
        for stop in way:
            far = abs(stop-start)
            # A soft move is 1.875 times as fast in its middle as on average.
            least = 1.875*far/FASTEST
            took = max(least, (seconds or usual)/len(way) if far > 1e-9 else 0.)
            self.plan.append((now, now+took, start, stop))
            now, start = now+took, stop
        return now

    def feel(self, amps, now):
        """Tell the hand what its servo draws. True once it is blocked: it then lets go, the springs close the fingers, and it waits for the next request."""
        if not self.moves or amps < BLOCKED_A:
            self.since = None
        elif self.since is None:
            self.since = now
        elif now-self.since >= BLOCKED_S:
            self.plan, self.gave_up = [], True
        return self.gave_up

    def at(self, t):
        """What the servo is told at the time t."""
        if not self.moves:
            return State(0., float(self.kind == "open"), None)
        if self.gave_up:
            return State(0., 0., None)
        deg, end = 0., -math.inf
        for a, b, start, stop in self.plan:
            if t >= a:
                deg, end = start+(stop-start)*soft((t-a)/(b-a) if b > a else 1.), b
                deg = min(max(deg, min(start, stop)), max(start, stop))         # rounding must not go past an end
        limp = deg == 0 and t >= end+LET_GO_S
        return State(deg, max(deg, 0.)/SPOOL["open_deg"], None if limp else self.pulse(deg))

    def pulse(self, deg):
        """The pulse for an angle of the spool. A left hand is the mirror image of a right one, so its servo turns the other way."""
        lo, hi = SERVO["pulse_us"]
        deg = deg*(self.calibration.open_deg/SPOOL["open_deg"] if deg > 0 else self.calibration.point_deg/SPOOL["point_deg"])
        way = (1 if self.side == "right" else -1)*(-1 if self.calibration.turned else 1)
        us = self.calibration.zero_us+way*deg*(hi-lo)/SERVO["travel_deg"]
        if not lo <= us <= hi:
            raise ValueError(f"{deg:g} deg would need a pulse of {us:.0f} us, and the servo takes {lo} to {hi}. Check the calibration")
        return us


class Hands:
    """Both hands of one Kibi, by the hands setting of its configuration."""

    def __init__(self, kinds, calibration=None):
        kinds = dict.fromkeys(("right", "left"), kinds) if isinstance(kinds, str) else kinds
        if set(kinds) != {"right", "left"}:
            raise ValueError("Name the hand of the right and of the left side")
        self.hands = {side: Hand(kind, side, (calibration or {}).get(side)) for side, kind in kinds.items()}

    def __getitem__(self, side):
        if side not in self.hands:
            raise ValueError(f"A hand is right or left, not {side}")
        return self.hands[side]

    def can(self, side):
        return self[side].can

    def ask(self, side, what, opening=None, seconds=None, now=0.):
        return self[side].ask(what, opening, seconds, now)

    def both(self, what, opening=None, seconds=None, now=0.):
        """The same for both hands. If one of them cannot do it, none of them starts."""
        for h in self.hands.values():
            if what not in h.can:
                h.ask(what)
        return max(h.ask(what, opening, seconds, now) for h in self.hands.values())

    def feel(self, side, amps, now):
        return self[side].feel(amps, now)

    def at(self, side, t):
        return self[side].at(t)
