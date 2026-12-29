"""Does anything meet while the body moves? Exact gaps at every look, and a proof for what lies between two looks.

A look is one pose. Between two looks a part can come closer to another one only by as much as it travels. So if the gaps at both looks
together are larger than the travel between them, nothing can meet in between. If they are not, there is a look halfway, and so on.
The meshes keep within kit.OFF of the drawn surfaces. Every gap here is what the meshes show less twice that, so what this proves holds for the
drawn surfaces, and for the motion that was asked about. It says nothing about other motions, print errors, bending parts or cables.

Parts that touch at a look by design, such as a horn on its own servo, leave no gap to reason with. They are only looked at, in small
steps, and the result names them.
"""
import math

import manifold3d as m3
import numpy as np

import kit
import robot as rb
import rods
import size

SURE = 2*kit.OFF                                                # mm that two meshes can be nearer to each other, or further apart, than the drawn surfaces
SKIN = SURE                                                     # mm. Two meshes of touching parts may share this much
RUN, MOVE, RADIUS = (size.TRIALS["clearance"][k] for k in ("running_mm", "moving_mm", "running_radius_mm"))
RINGS = (0., RADIUS, 14., 25., 45., math.inf)                   # mm from the axis of a joint. Two parts can only meet at the same distance from it
FINE = .03                                                      # mm of travel that is not split any further where two parts touch or nearly do
FINEST = .004                                                   # mm of travel at which the search for the smallest gap ends
GRAZE = .5                                                      # mm of travel between two looks at parts that touch
FAR = 3.                                                        # mm. A larger gap is not measured, because long searches are slow. It counts as this much
COARSE = 5.                                                     # deg between the first looks


def thickness(both):
    """How deep two parts are in each other, in mm: at least the largest ball that fits into what they share, in its thickest piece."""
    deep = 0.
    for piece in both.decompose():
        v, a, box = piece.volume(), piece.surface_area(), piece.bounding_box()
        if v > 1e-6 and a:
            deep = max(deep, min(6*v/a, *(box[k+3]-box[k] for k in range(3))))
    return deep


def shared(a, b):
    """(depth in mm, volume in mm3) of what two solids share. Zero if they only touch."""
    both = a^b
    v = both.volume()
    if v <= 1e-6:
        return 0., 0.
    deep = thickness(both)
    return (deep, v) if deep > SKIN else (0., 0.)


def tube(inner, outer, long):
    """A tube around z that holds everything from inner to outer, whatever the corners of its polygon, and as far up and down as long."""
    n, long = 128, 2*long
    out = m3.Manifold.cylinder(long, outer/math.cos(math.pi/n), -1, n, True)
    return out-m3.Manifold.cylinder(long, inner, -1, n, True) if inner else out


def onto(axis):
    """Turns z onto an axis."""
    z = np.asarray(axis, float)
    x = np.cross(z, (1, 0, 0) if abs(z[0]) < .9 else (0, 1, 0))
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def summed(q):
    """How far every joint has turned up to each row, there and back counted in full."""
    return np.concatenate([np.zeros((1, q.shape[1])), np.cumsum(np.abs(np.diff(q, axis=0)), axis=0)])


class Path:
    """Joint angles in deg along a motion, straight between the given poses. A joint that is not mentioned keeps its first angle."""

    def __init__(self, robot, poses, time=None):
        full = [rb.complete(robot, p) for p in poses]
        self.robot = robot
        self.names = [*(j.name for j in robot.joints if not j.fixed), *robot.hung]          # a crank or a rod moves as its joint turns, so it counts the degrees of that joint
        self.q = np.array([[p[robot.hung.get(n, n)] for n in self.names] for p in full], float)
        self.turned = summed(self.q)
        self.end = len(self.q)-1
        self.time = np.arange(len(self.q)) if time is None else time
        self.moving = np.flatnonzero(self.turned[-1] > 1e-9)
        self._frames = {}

    @classmethod
    def table(cls, robot, names, q, time):
        """A path from one row of angles per instant. Every row is a pose of it: a joint can turn back within a few of them."""
        return cls(robot, [dict(zip(names, map(float, row))) for row in q], np.asarray(time))

    def at(self, table, t):
        i = min(int(t), self.end-1) if self.end else 0
        return table[i]+(t-i)*(table[i+1]-table[i]) if self.end else table[0]

    def angles(self, t):
        return dict(zip(self.names, map(float, self.at(self.q, t))))

    def frames(self, t):
        if t not in self._frames:
            self._frames[t] = rb.frames(self.robot, rb.complete(self.robot, self.angles(t)))
        return self._frames[t]

    def travel(self, t0, t1):
        """How far every joint turns from t0 to t1, there and back counted in full, in rad."""
        return np.radians(self.at(self.turned, t1)-self.at(self.turned, t0))

    def looks(self):
        """The first looks, with no joint turning more than COARSE deg between two of them."""
        out, steps = [0.], np.arange(self.end+1)
        while out[-1] < self.end:
            goal = self.at(self.turned, out[-1])+COARSE
            out.append(min([float(self.end)]+[float(np.interp(goal[k], self.turned[:, k], steps, right=self.end)) for k in self.moving if goal[k] < self.turned[-1, k]]))
        return out


class Hung:
    """How a crank or a rod moves against the link that holds its servo, over all its joint can do. It takes the place of a joint in a scene."""
    STEPS, SPARE = 200, 1.05                                    # looks at its speed, and room for what is a little faster between two of them

    def __init__(self, robot, link):
        n = robot.hung[link]
        row, joint = robot.dims["rods"][n], robot.joint(n)
        self.name = self.child = link
        self.parent, self.fixed, self.follows, self.at, self.axis = row["host"], False, (n, 1.), (0., 0., 0.), (0., 0., 1.)
        self.round = link.endswith("_crank")                    # it turns about its own z and does nothing else
        self.q, rod = np.radians(np.linspace(*joint.limits, self.STEPS)), rods.Rod(row)
        self.frames = [rods.hung(row, rod, [q])[0 if self.round else 1] for q in self.q]
        self.slope = float(np.abs(rod(self.q[:, None])[1]).max())

    def swing(self, corners):
        """(most mm per rad of the joint, most mm from the middle of the link that holds it) for a part with these corners."""
        way = np.array([corners@R.T+p for R, p in self.frames])
        return self.SPARE*float(np.linalg.norm(np.diff(way, axis=0), axis=2).max()/np.diff(self.q)[0])+kit.OFF, float(np.linalg.norm(way, axis=2).max())+kit.OFF


class Scene:
    """The parts of a robot, with how far each can swing around every joint that carries it."""

    def __init__(self, robot, rows):
        self.robot, self.rows = robot, rows
        joints = [*robot.joints, *(Hung(robot, k) for k in robot.hung)]
        self.hung = {j.name: j for j in joints[len(robot.joints):]}
        up = {j.child: j for j in joints}
        self.chain = {}
        for link in (*robot.links, *robot.hung):
            out, at = [], link
            while at in up:
                out.append(up[at])
                at = up[at].parent
            self.chain[link] = out                              # from the link up to the torso
        names = [j.name for j in joints if not j.fixed]
        self.index = {n: i for i, n in enumerate(names)}
        self.reach = np.zeros((len(rows), len(names)))
        for i, p in enumerate(rows):
            v, far = np.asarray(p.mesh.vertices, float), None
            for j in self.chain[p.link]:
                axis = np.array(j.axis, float)
                if j.name in self.hung:
                    here, far = self.hung[j.name].swing(p.corners)
                elif far is None:                               # the joint that carries the link itself: the true distance from its axis
                    here, far = np.linalg.norm(np.cross(v, axis), axis=1).max()+kit.OFF, np.linalg.norm(v, axis=1).max()+kit.OFF
                else:                                           # further up it depends on the pose, so all pieces of the way are added up
                    here = far = far+np.linalg.norm(below.at)
                if not j.fixed:
                    self.reach[i, self.index[j.name]] = here
                below = j
        self._cut = {}

    def between(self, a, b):
        """Joints that change how two links stand to each other: those on the way from a and those on the way from b."""
        ours, theirs = ([j.name for j in self.chain[k] if not j.fixed] for k in (a, b))
        return [n for n in ours if n not in theirs], [n for n in theirs if n not in ours]

    def neighbours(self, a, b):
        """Whether one joint alone decides how two links stand to each other. The shaft of a servo that only follows a joint through its gears adds nothing of its own, so the two gears of a pair are neighbours too. So are a crank, its rod and the lever."""
        return len({(self.joint(n).follows or (n,))[0] for n in sum(self.between(a, b), [])}) == 1

    def joint(self, name):
        return self.hung.get(name) or self.robot.joint(name)

    def ring(self, i, joint, frames, k, key):
        """What a part has in one ring around the axis of a joint, as (solid, corners of its box, largest radius), or None.

        A ring reaches as far into the next one as a gap that matters is wide. So two spots on either side of a border still meet in one of them.
        """
        if (i, joint, k, key) not in self._cut:
            j, p = self.joint(joint), self.rows[i]
            (R, o), (Rj, oj) = frames[p.link], frames[j.child]
            turn, at = R.T@Rj@onto(j.axis), R.T@(oj-o)
            around = (np.asarray(p.mesh.vertices)-at)@turn
            radii = np.linalg.norm(around[:, :2], axis=1)
            piece, outer = None, min(RINGS[k+1]+MOVE+SURE, radii.max()+1)       # the last ring has no end, and a tube has to hold all of the part
            if radii.max() > RINGS[k]:
                whole = radii.max() <= outer and not k
                piece = p.solid if whole else p.solid^tube(RINGS[k], outer, np.abs(around[:, 2]).max()+1).transform(np.column_stack([turn, at]))
                box = piece.bounding_box()
                piece = None if piece.is_empty() else (piece, np.array([[box[3*x], box[3*y+1], box[3*z+2]] for x in (0, 1) for y in (0, 1) for z in (0, 1)]), min(float(radii.max()), outer)+kit.OFF)
            self._cut[i, joint, k, key] = piece
        return self._cut[i, joint, k, key]


def apart(ca, cb):
    """A floor for the gap between two parts, from the boxes around them."""
    return np.linalg.norm(np.maximum(0, np.maximum(ca.min(-2)-cb.max(-2), cb.min(-2)-ca.max(-2))), axis=-1)


def ball_link(a, b):
    """A ball and the link around it, by their names. Both middles are the same spot in every pose, so the ball only turns there and nothing can be told from how far it goes."""
    for ends, name in ((" rod ends", "ball"), (" rod bearings", "pin")):
        for x, y in ((a, b), (b, a)):
            if x.endswith(ends) and y in [f"{x.removesuffix(ends)} {k} {name}" for k in ("crank", "lever")]:
                return True
    return False


class Pair:
    """Two parts, or what they have in one ring around the only joint that moves between them, along a path."""

    def __init__(self, names, links, solids, corners, path, levers, least):
        self.names, self.links, self.solids, self.corners, self.path, self.levers, self.least = names, links, solids, corners, path, levers, least
        self.gaps, self.count = {}, 0

    def travel(self, t0, t1):
        return float(self.levers@self.path.travel(t0, t1))

    def placed(self, t):
        f = self.path.frames(t)
        return [(*f[link], c) for link, c in zip(self.links, self.corners)]

    def together(self, t):
        """Both solids as they stand to each other. Only the lighter mesh is moved, because a moved mesh has to be sorted again before every look."""
        (a, b), ((Ra, pa, _), (Rb, pb, _)) = self.solids, self.placed(t)
        if a.num_tri() < b.num_tri():
            a, b, Ra, pa, Rb, pb = b, a, Rb, pb, Ra, pa
        return a, b.transform(np.column_stack([Ra.T@Rb, Ra.T@(pb-pa)]))

    def gap(self, t, enough):
        """The gap that is certain at t, or enough if it is at least that. Zero means that the two share space, touch or come closer than their meshes can tell."""
        known = self.gaps.get(t)
        if known is None or known[0] >= known[1] and known[1] < enough:
            (Ra, pa, ca), (Rb, pb, cb) = self.placed(t)
            g = float(apart(ca@Ra.T+pa, cb@Rb.T+pb))-SURE
            if g < enough:
                self.count += 1
                a, b = self.together(t)
                g = a.min_gap(b, enough+SURE)-SURE
            known = self.gaps[t] = max(0., min(g, enough)), enough
        return known[0]

    def depth(self, t):
        self.count += 1
        return shared(*self.together(t))

    def follow(self, t0, t1):
        """From t0 to t1: dict(hit=when they first share space, floor=proved least gap, at=where that is, seen=smallest gap at a look, only_looked=no proof).

        It looks closer until the gap that the pair has to keep is proved, or until a look shows that it does not keep it.
        """
        out = dict(hit=None, floor=math.inf, at=t0, seen=(math.inf, t0), only_looked=False)
        if ball_link(*self.names):
            deep = max((self.depth(t), t) for t in (t0, t1))
            return dict(out, floor=0., only_looked=True, hit=(deep[1], *deep[0]) if deep[0][0] else None)
        todo = [(t0, t1)]
        while todo:
            a, b = todo.pop()
            far = self.travel(a, b)
            enough = min(2*self.least+far, FAR)
            ga, gb = self.gap(a, enough), self.gap(b, enough)
            for g, t in ((ga, a), (gb, b)):
                if g < enough:
                    out["seen"] = min(out["seen"], (g, t))
            sure = (ga+gb-far)/2
            if sure >= self.least or min(ga, gb) > 0 and sure > 0 and (far <= FINEST or min(ga, gb) < self.least and sure >= min(ga, gb)/2):
                if sure < out["floor"]:
                    out["floor"], out["at"] = sure, (a+b)/2
                continue
            if min(ga, gb) <= 0:                                # they touch or share space at a look
                for g, t in ((ga, a), (gb, b)):
                    if g <= 0 and (deep := self.depth(t))[0]:
                        if t == a or far <= FINE:
                            return dict(out, hit=(t, *deep), floor=0.)
                        break
                else:
                    out["only_looked"], out["floor"] = True, 0.
                    if far <= GRAZE:
                        continue
            elif far <= FINE and sure <= 0:                     # closer than can be told apart, without sharing space
                out["only_looked"], out["floor"] = True, 0.
                continue
            m = (a+b)/2
            todo += [(m, b), (a, m)]
        return out


def too_close(found, least):
    """(gap, when) of a pair that comes closer than it may, or for which that cannot be ruled out. None if it is proved to keep its distance."""
    if found["seen"][0] < least:
        return found["seen"]
    return (found["floor"], found["at"]) if found["floor"] < least else None


def follow(scene, path, only=None, stop=True, neighbours=None):
    """Every pair of parts on different links along a path, in order of time.

    only(part) limits the parts and stop ends at the first contact. neighbours=True takes only links with a single joint between them, not counting gears that follow it, False only the others.
    """
    robot, rows = scene.robot, scene.rows
    link = np.array([p.link for p in rows])
    links = sorted(set(link))
    row_of = {k: np.flatnonzero((link == k)&np.array([only is None or only(p) for p in rows])) for k in links}
    moving = {path.names[k] for k in path.moving}
    column = {n: path.names.index(n) for n in moving}
    corners = [p.corners for p in rows]
    key = tuple(np.round([v for n, v in path.angles(0).items() if n not in moving], 6))
    groups = []                                                 # (links, joints that move between them, levers for every pair)
    for x, a in enumerate(links):
        for b in links[x+1:]:
            joints = scene.between(a, b)
            ours, theirs = ([n for n in side if n in moving] for side in joints)
            if not ours+theirs or neighbours is not None and neighbours != scene.neighbours(a, b) or not len(row_of[a]) or not len(row_of[b]):
                continue
            lever = np.zeros((len(row_of[a]), len(row_of[b]), len(path.names)))
            for n in ours:
                lever[:, :, column[n]] += scene.reach[row_of[a], scene.index[n]][:, None]
            for n in theirs:
                lever[:, :, column[n]] += scene.reach[row_of[b], scene.index[n]][None]
            groups.append((a, b, ours+theirs, lever))
    pairs, found = {}, dict(hits=[], close={}, nearest={}, only_looked=set(), looks=0, floor=math.inf, done=path.end)
    looks = path.looks()
    boxes = lambda t: {k: np.stack([corners[i]@path.frames(t)[k][0].T+path.frames(t)[k][1] for i in v]) for k, v in row_of.items() if len(v)}
    before = boxes(looks[0])
    for t0, t1 in zip(looks, looks[1:]):
        after, hits = boxes(t1), []
        turned = path.travel(t0, t1)
        for a, b, joints, lever in groups:
            far = lever@turned
            room = sum(apart(f[a][:, None], f[b][None]) for f in (before, after))
            for i, k in np.argwhere(room-far < 2*(MOVE+SURE)):
                for part in pieces(scene, path, a, b, row_of[a][i], row_of[b][k], joints, lever[i, k], key, pairs):
                    r = part.follow(t0, t1)
                    if r["hit"]:
                        hits.append((r["hit"][0], *part.names, *r["hit"][1:]))
                    found["floor"] = min(found["floor"], r["floor"])
                    kind = "running" if part.least == RUN else "moving"
                    if r["only_looked"]:
                        found["only_looked"].add(part.names)
                    elif not r["hit"]:
                        found["nearest"][kind] = min(found["nearest"].get(kind, (math.inf,)), (*r["seen"], *part.names))
                        near = too_close(r, part.least)
                        if near:
                            found["close"][part.names] = min(found["close"].get(part.names, (math.inf,)), near)
        before = after
        found["hits"] += hits
        if hits and stop:
            found["done"] = min(h[0] for h in hits)
            break
    found["looks"] = sum(p.count for v in pairs.values() for p in v)
    found["hits"].sort()
    return found


def pieces(scene, path, a, b, i, k, joints, lever, key, pairs):
    """A pair of parts to follow. If only one joint moves between them, it is cut into rings around that joint, where every ring has its own travel."""
    if (i, k) not in pairs:
        rows = scene.rows
        names, out = (rows[i].name, rows[k].name), []
        only = scene.joint(joints[0])
        if len(joints) == 1 and getattr(only, "round", True):   # a rod turns and shifts at once, so it has no axis to cut rings around
            frames = path.frames(0)
            for r in range(len(RINGS)-1):
                p, q = (scene.ring(x, joints[0], frames, r, key) for x in (i, k))
                if p and q:
                    levers = np.zeros(len(path.names))
                    levers[path.names.index(joints[0])] = min(p[2], q[2])*getattr(only, "slope", 1.)
                    out.append(Pair(names, (a, b), (p[0], q[0]), (p[1], q[1]), path, levers, MOVE if r else RUN))
        else:
            out.append(Pair(names, (a, b), (rows[i].solid, rows[k].solid), (rows[i].corners, rows[k].corners), path, lever, MOVE))
        pairs[i, k] = out
    return pairs[i, k]
