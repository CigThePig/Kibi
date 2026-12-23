"""Kibi's right shoulder frame, mm and degrees. An oriented box and two round envelopes."""
from dataclasses import dataclass
from math import cos, sin, radians, dist, hypot
from typing import NamedTuple


class Pose(NamedTuple):
    t: float
    arm: float
    yaw: float


def halfway(a, b):
    return Pose(*((i+j)*0.5 for i, j in zip(a, b)))


def segment_box(start, end, half):
    """Closest centreline and box points, both in the box's local frame.

    Clamping regimes only change at box face planes. In each regime the
    squared distance is a quadratic in distance fraction along the segment.
    """
    delta = tuple(b-a for a, b in zip(start, end))
    cuts = [0., 1.]
    for a, d, h in zip(start, delta, half):
        if d:
            for t in ((-h-a)/d, (h-a)/d):
                if 0 < t < 1:
                    cuts.append(t)
    cuts.sort()
    best = float("inf")
    for left, right in zip(cuts, cuts[1:]):
        middle = (left+right)/2
        slope = curvature = 0.
        for a, d, h in zip(start, delta, half):
            value = a+d*middle
            if abs(value) > h:
                slope += d*(a - (h if value > 0 else -h))
                curvature += d*d
        s = min(right, max(left, -slope/curvature)) if curvature else left
        p = tuple(a+s*d for a, d in zip(start, delta))
        q = tuple(max(-h, min(h, v)) for v, h in zip(p, half))
        distance = dist(p, q)
        if distance < best:
            best, pair = distance, (p, q)
    return best, *pair


@dataclass(frozen=True)
class Assembly:
    size: tuple
    edge: float
    overhang: float
    length: float
    radius: float
    cap: float

    @property
    def center(self):
        return (self.overhang-self.size[0]/2, 0., self.edge+self.size[2]/2)

    def clearances(self, pose):
        """Return both gaps and the nearest point on the head in shoulder coordinates."""
        a, y = radians(pose.arm), radians(pose.yaw)
        c, s = cos(y), sin(y)
        x, _, z = self.center
        start = (-x*c, x*s, -z)
        reach = self.length*sin(a)
        end = (start[0]+reach*c, start[1]-reach*s, -z-self.length*cos(a))
        half = tuple(v*0.5 for v in self.size)
        axis_gap, _, q = segment_box(start, end, half)
        cap_gap = hypot(*(max(0., abs(u)-h) for u, h in zip(start, half)))
        gaps = axis_gap-self.radius, cap_gap-self.cap
        if gaps[1] < gaps[0]:
            q = tuple(max(-h, min(h, u)) for u, h in zip(start, half))
        return gaps, (x+c*q[0]-s*q[1], s*q[0]+c*q[1], z+q[2])

    def gaps(self, pose):
        return self.clearances(pose)[0]

    def movement(self, a, b):
        # A sphere's own rotation is irrelevant. Its centre travels with the segment.
        return (self.length*abs(radians(a.arm-b.arm))
                + hypot(*self.size[:2])/2*abs(radians(a.yaw-b.yaw)))


def scan(body, poses, minimum, precision=0.005):
    """Bound minimum gap for piecewise linear angles. Retain earliest possible violation."""
    if not precision > 0 or len(poses) < 2 or any(a.t >= b.t for a, b in zip(poses, poses[1:])):
        raise ValueError("Need an increasing pose sequence and positive tolerance")
    samples = [min(body.gaps(p)) for p in poses]
    best, at = min(zip(samples, poses))
    checks = len(poses)
    first = possible = None

    def visit(a, b, ga, gb):
        nonlocal checks, best, at, first, possible
        travel = body.movement(a, b)
        # Every intermediate pose lies within half the total travel of an endpoint.
        lower = min(ga, gb)-travel/2
        if lower >= best-precision and (first or lower >= minimum):
            return
        if travel/2 <= precision:
            if lower < minimum and possible is None:
                possible = a.t
            if first is None:
                if ga < minimum:
                    first = a
                elif gb < minimum:
                    first = b
            return
        mid = halfway(a, b)
        gm = min(body.gaps(mid))
        checks += 1
        if gm < best:
            best, at = gm, mid
        visit(a, mid, ga, gm)
        visit(mid, b, gm, gb)

    for i, (a, b) in enumerate(zip(poses, poses[1:])):
        visit(a, b, samples[i], samples[i+1])
    # Each pruned interval has a lower bound of at least final best - precision.
    status = "fail" if best < minimum else "clear" if best-precision >= minimum else "unresolved"
    return dict(gap_mm=best, lower_mm=best-precision, worst=at, status=status, evaluations=checks,
                pair="arm" if body.gaps(at)[0] <= body.gaps(at)[1] else "cap",
                first_possible_s=possible, first_below=first, samples=samples)
