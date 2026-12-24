"""Read design.json and turn it into links, joints, collision parts and pairs. Nothing else holds a dimension."""
import copy
from dataclasses import dataclass, field, replace
import hashlib
import json
from pathlib import Path

import numpy as np

import gaps as g

HERE = Path(__file__).resolve().parent
DATA = HERE.parents[1]/"reference"/"kibi-25cm"/"shoulder"       # the inputs and results of the 25 cm benchmark
CHANNELS = ("yaw", "right_front", "right_side", "left_front", "left_side")
LINKS = ("torso", "head", "right_carrier", "right_arm", "left_carrier", "left_arm")
# Names a phone user may change, with the range the study can represent.
INPUTS = {
    "hand_load_g": (5, 100), "arm_length_mm": (55, 85), "chamfer_depth_mm": (0, 8), "head_depth_mm": (50, 110),
    "edge_mm": (22, 30), "overhang_mm": (14, 22), "supply_v": (4.8, 7.4),
}


def digest(data):
    if isinstance(data, Path):
        data = data.read_bytes().replace(b"\r\n", b"\n")
    elif not isinstance(data, bytes):
        data = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    return hashlib.sha256(data).hexdigest()


def load(changes=None, path=DATA/"design.json"):
    """Return the parameter set. Changes use dotted names such as B.side_servo."""
    spec = json.loads(Path(path).read_text(encoding="utf-8"))
    if spec["schema"] != "kibi-upper-body-design-1":
        raise ValueError("Unknown design schema")
    for name, value in (changes or {}).items():
        *parents, last = name.split(".")
        node = spec
        for k in parents:
            node = node[k]
        if last not in node:
            raise ValueError(f"Unknown parameter {name}")
        node[last] = value
    return spec


def candidates(path=DATA/"candidates.json"):
    c = json.loads(Path(path).read_text(encoding="utf-8"))
    if c["schema"] != "kibi-upper-body-candidates-1":
        raise ValueError("Unknown candidate schema")
    return c


def candidate(name, extra=None, listed=None):
    """One named design: its mechanism, its full parameter set and how it plays PR 1's waves."""
    listed = listed or candidates()
    row = listed["designs"][name]
    spec = load({**(listed["host"]["changes"] if row["host"] else {}), **row["changes"], **(extra or {})})
    if spec[row["key"]]["id"] != name:
        raise ValueError(f"{name} carries the id {spec[row['key']]['id']}")
    return row["key"], spec, row["waves"]


def public_change(name, value):
    """Translate one phone-facing input into parameter changes."""
    if name not in INPUTS:
        raise ValueError(f"Choose one of {', '.join(INPUTS)}")
    value = float(value)
    low, high = INPUTS[name]
    if not low <= value <= high:
        raise ValueError(f"{name} must lie between {low} and {high}")
    if name == "chamfer_depth_mm":
        return {"head.chamfer_depth": value, "head.chamfer_width": 2*value}
    return {"arm_length_mm": {"arm.length": value}, "head_depth_mm": {"head.depth": value},
            "edge_mm": {"head.edge": value}, "overhang_mm": {"head.overhang": value},
            "hand_load_g": {}, "supply_v": {}}[name]


@dataclass
class Part:
    """One collision shape. Group is what a reader would call it."""
    name: str
    link: str
    shape: g.Shape
    group: str


@dataclass
class Design:
    key: str
    spec: dict
    parts: list
    pairs: list                 # (part index, part index, kind) with kind moving or running
    pivot: float
    transmission: np.ndarray    # drive shaft angles = transmission @ (front, side), right shoulder
    notes: dict = field(default_factory=dict)

    @property
    def own(self):
        return self.spec[self.key]

    @property
    def id(self):
        return self.own["id"]

    def index(self, name):
        return next(i for i, p in enumerate(self.parts) if p.name == name)


def head_section(h, r=0.):
    """Counterclockwise (x, z) outline in the body frame."""
    w, z0, z1, c, d = h["width"]/2, h["edge"], h["edge"]+h["height"], h["chamfer_width"], h["chamfer_depth"]
    if not d:
        return [(-w, z0), (w, z0), (w, z1), (-w, z1)]
    return [(-w+c, z0), (w-c, z0), (w, z0+d), (w, z1), (-w, z1), (-w, z0+d)]


def servo_box(a, shaft):
    """Case, tabs and boss of a servo with its output along +y at the origin and its length along -z.

    shaft is the y position of the output face of the case.
    """
    w, length, deep = a["case"]
    near = a["axis_from_end"]
    base = shaft-deep
    case = ((-w/2, base, near-length), (w/2, shaft, near))
    t0, t1 = a["tab_z"]
    tab_half = min(w, 11 if w > 12 else 12)/2
    tabs = ((-tab_half, base+t0, a["tab_axis_near"]-a["tab_length"]), (tab_half, base+t1, a["tab_axis_near"]))
    return case, tabs


def d_shape(radius, half, low, sides=12):
    """A disc about the side axis joined to a straight leg down to z = low. Points are (x, z)."""
    arc = [p for p in g.disc(radius, sides) if p[1] >= 0]
    arc = sorted(arc, key=lambda p: np.arctan2(p[1], p[0]))
    top = [(max(half, arc[0][0]), 0.)] if arc[0][1] > 0 else []
    end = [(min(-half, arc[-1][0]), 0.)] if arc[-1][1] > 0 else []
    pts = top+[tuple(p) for p in arc]+end+[(-half, low), (half, low)]
    return _hull(pts)


def _hull(points):
    pts = sorted(set((round(float(x), 9), round(float(y), 9)) for x, y in points))
    def half(seq):
        out = []
        for p in seq:
            while len(out) > 1 and ((out[-1][0]-out[-2][0])*(p[1]-out[-2][1])
                                    - (out[-1][1]-out[-2][1])*(p[0]-out[-2][0])) <= 1e-9:
                out.pop()
            out.append(p)
        return out[:-1]
    return half(pts)+half(pts[::-1])


def shoulder(key, spec):
    """Right shoulder parts about its pivot. Returns (name, link, shape, group)."""
    d, arm = spec[key], spec["arm"]
    length, r = arm["length"], arm["radius"]
    parts = []
    add = lambda name, link, shape, group: parts.append((name, link, shape, group))
    if key == "A":
        gear = spec["gears"][d["miter"]]
        y0, y1, y2 = d["tine_inner"], d["tine_inner"]+d["tine"], d["tine_inner"]+d["tine"]+d["cheek"]
        x0, x1 = d["base"]
        add("fork base", "carrier", g.box((x0, -y2, -d["base_half_height"]), (x1, y2, d["base_half_height"])), "fork")
        tine = g.disc(d["tine_radius"], keep=(0, x0, 1))
        add("front tine", "carrier", g.prism(tine, "y", y0, y2), "fork")
        add("rear tine", "carrier", g.prism(tine, "y", -y2, -y0), "fork")
        crown = -(gear["mount"]-gear["crown_to_back"])
        add("front tube", "carrier", g.prism(g.disc(d["flare_radius"]), "x", d["flare_from"], x0), "front tube")
        add("drive gear", "carrier", g.prism(g.disc(gear["outer_radius"]), "x", x1, crown), "gear")
        l0, l1 = d["lug_inner"], d["lug_inner"]+d["lug"]
        lug = d_shape(d["lug_radius"], d["lug_radius"], -d["bridge"][1])
        add("front lug", "arm", g.prism(lug, "y", l0, l1), "arm root")
        add("rear lug", "arm", g.prism(lug, "y", -l1, -l0), "arm root")
        add("arm bridge", "arm", g.box((-d["lug_radius"], -l1, -d["bridge"][1]), (d["lug_radius"], l1, -d["bridge"][0])),
            "arm root")
    else:
        servo = spec["actuators"][d["side_servo"]]
        x0, x1 = d["plate"]
        deep, w = servo["case"][2], servo["case"][0]/2
        stack = (deep+d["gap_drive"]+d["tine"], d["back"]+d["gap_idler"]+d["idler_tine"])
        face = (stack[0]+stack[1])/2-d["gap_drive"]-d["tine"]     # centres the yoke on the arm
        case, tabs = servo_box(servo, face)
        x1 = -w
        x0 = x1-(d["plate"][1]-d["plate"][0])
        add("servo case", "carrier", g.box(*case), "shoulder servo")
        add("servo tabs", "carrier", g.box(*tabs), "shoulder servo")
        rear = face-deep-d["back"]
        add("cradle plate", "carrier", g.box((x0, rear, tabs[0][2]), (x1, tabs[0][1]+3.5, tabs[1][2])), "cradle")
        add("cradle back", "carrier", g.box((x0, rear, -7), (w, rear+d["back"], 7)), "cradle")
        c = d["cable"]
        flat = c["radius"]*c["leads"]
        add("servo lead", "carrier", g.box((x0-.35, rear+1, -14-flat/2), (x0+c["radius"]*2-.35, 1.6, -14+flat/2)), "cable")
        add("servo lead rise", "carrier", g.box((x0-.35, -1.6, -14), (x0+1.3, 1.6, 1.6)), "cable")
        add("cradle shelf", "carrier", g.box((x0, tabs[0][1]-d["shelf"], tabs[0][2]), (tabs[1][0], tabs[0][1], tabs[1][2])), "cradle")
        add("front tube", "carrier", g.prism(g.disc(d["tube_radius"]), "x", d["tube_end"], x0), "front tube")
        y0, y1 = face+d["gap_drive"], face+d["gap_drive"]+d["tine"]
        z0, z1 = rear-d["gap_idler"], rear-d["gap_idler"]-d["idler_tine"]
        leg = d_shape(d["tine_radius"], d["tine_half"], -d["bridge"][1])
        add("drive tine", "arm", g.prism(leg, "y", y0, y1), "yoke")
        add("idler tine", "arm", g.prism(leg, "y", z1, z0), "yoke")
        cap = g.disc(d["cheek_radius"])
        add("front cheek", "arm", g.prism(cap, "y", y1, y1+d["cheek"]), "yoke")
        add("rear cheek", "arm", g.prism(cap, "y", z1-d["cheek"], z1), "yoke")
        add("yoke bridge", "arm", g.box((-d["tine_half"], z1, -d["bridge"][1]), (d["tine_half"], y1, -d["bridge"][0])),
            "yoke")
    neck = arm["neck_radius"]
    add("arm neck", "arm", g.prism(g.disc(neck), "z", -(d["shell_from"]+r), -d["bridge"][0]), "arm root")
    add("arm shell", "arm", g.capsule((0, 0, -(d["shell_from"]+r)), (0, 0, -length), r), "arm")
    return parts


def shared(spec):
    h, n, t, legs = spec["head"], spec["neck"], spec["torso"], spec["legs"]
    w, dy = h["width"]/2, h["depth"]/2
    z0 = h["edge"]
    yz = g.disc(h["ear_radius"], centre=(h["ear_forward"], z0+h["ear_up"]))
    top = z0+h["height"]
    b = h["bow_half_width"]
    rows = [("head shell", "head", g.prism(head_section(h), "y", -dy, dy), "head"),
            ("right ear", "head", g.prism(yz, "x", w, w+h["ear_out"]), "ear"),
            ("left ear", "head", g.prism(yz, "x", -w-h["ear_out"], -w), "ear"),
            ("bow", "head", g.box((-b, h["bow_y"][0], top-2), (b, h["bow_y"][1], top+h["bow_height"])), "bow"),
            ("neck post", "torso", g.prism(g.disc(n["radius"]), "z", n["bottom"], z0+h["wall"]+.3-n["socket_clearance"]), "neck"),
            ("torso shell", "torso", g.box((-t["half_width"], -t["half_depth"], t["bottom"]),
                                           (t["half_width"], t["half_depth"], t["top"]), t["round"]), "torso"),
            ("lower body space", "torso", g.box((-legs["half_width"], -legs["half_depth"], legs["floor"]),
                                                (legs["half_width"], legs["half_depth"], t["bottom"])), "lower body")]
    return rows


def build(key, spec=None):
    spec = spec or load()
    if key not in ("A", "B"):
        raise ValueError("Design must be A or B")
    pivot = spec["head"]["width"]/2-spec["head"]["overhang"]
    parts = [Part(*row) for row in shared(spec)]
    for side in ("right", "left"):
        for name, link, shape, group in shoulder(key, spec):
            shape = shape if side == "right" else shape.mirrored()
            parts.append(Part(f"{side} {name}", f"{side}_{link}", shape, group))
    pairs = []
    for i, a in enumerate(parts):
        for j in range(i):
            b = parts[j]
            links = {a.link, b.link}
            if len(links) == 1:
                continue
            if links == {"head", "torso"}:
                # The neck post carries the head. The bow and ears are far from it by construction.
                if "neck" not in (a.group, b.group):
                    pairs.append((j, i, "moving"))
                continue
            sides = {l.split("_")[0] for l in links if "_" in l}
            kinds = {l.split("_")[1] for l in links if "_" in l}
            running = len(sides) == 1 and kinds == {"arm", "carrier"}
            if "torso" in links and {"gear", "front tube"} & {a.group, b.group}:
                continue                       # turns inside its own torso bearing
            pairs.append((j, i, "running" if running else "moving"))
    return Design(key, spec, parts, pairs, pivot, transmission(key, spec))


def transmission(key, spec):
    """Right shaft angles, downstream of the spur pair. Left uses mirrored coordinates.

    In the fork frame the pitch point is (-r, sign*r, 0). Rolling requires
    sign*(shaft-front) = -side, since the raised arm rotates about -Y.
    """
    if key == "B":
        return np.eye(2)
    return np.array([[1., 0.], [1., -float(spec["A"]["gear_side"])]])


def frames(q, pivot, fore_aft=0., links=LINKS):
    """Rotation and position of each link. q is (T, 5) in degrees, in the order of CHANNELS."""
    q = np.radians(np.atleast_2d(q))
    n = len(q)
    c, s = np.cos(q), np.sin(q)
    one, zero = np.ones(n), np.zeros(n)
    def rows(*r):
        return np.stack([np.stack(x, -1) for x in r], 1)
    out = {}
    if "torso" in links:
        out["torso"] = np.broadcast_to(np.eye(3), (n, 3, 3)), np.zeros((n, 3))
    if "head" in links:
        out["head"] = rows((c[:, 0], -s[:, 0], zero), (s[:, 0], c[:, 0], zero), (zero, zero, one)), np.zeros((n, 3))
    for side, sign, f, k in (("right", 1, 1, 2), ("left", -1, 3, 4)):
        if not {f"{side}_carrier", f"{side}_arm"} & set(links):
            continue
        p = np.zeros((n, 3))
        p[:, 0], p[:, 1] = sign*pivot, fore_aft
        rx = rows((one, zero, zero), (zero, c[:, f], -s[:, f]), (zero, s[:, f], c[:, f]))
        # Side is about the carried -Y on the right and +Y on the left.
        ry = rows((c[:, k], zero, -sign*s[:, k]), (zero, one, zero), (sign*s[:, k], zero, c[:, k]))
        out[f"{side}_carrier"] = (rx, p)
        out[f"{side}_arm"] = (rx@ry, p)
    return out


def tip(q, design, side="right"):
    r, p = frames(q, design.pivot)[f"{side}_arm"]
    return np.einsum("tij,j->ti", r, [0, 0, -design.spec["arm"]["length"]])+p


def landmarks(transform=frames, pivot=30., length=70.):
    """Known poses worked out by hand. A swapped or reversed joint fails here first."""
    cases = [((0, 0, 0, 0, 0), "right_arm", (pivot, 0, -length)),
             ((0, 90, 0, 0, 0), "right_arm", (pivot, length, 0)),
             ((0, 0, 90, 0, 0), "right_arm", (pivot+length, 0, 0)),
             ((0, 0, 120, 0, 0), "right_arm", (pivot+length*np.sqrt(3)/2, 0, length/2)),
             ((0, 0, 0, 90, 0), "left_arm", (-pivot, length, 0)),
             ((0, 0, 0, 0, 90), "left_arm", (-pivot-length, 0, 0)),
             # Front moves first. A raised arm then swings back when front is positive.
             ((0, 90, 120, 0, 0), "right_arm", (pivot+length*np.sqrt(3)/2, -length/2, 0))]
    for q, link, want in cases:
        r, p = transform(np.array([q], float), pivot)[link]
        got = r[0]@[0, 0, -length]+p[0]
        if np.abs(got-want).max() > 1e-9:
            raise ValueError(f"Joint landmark mismatch for {link} at {q}. A joint is reversed, swapped or mislabelled")
    r, _ = transform(np.array([[26., 0, 0, 0, 0]]), pivot)["head"]
    if not (r[0]@[1, 0, 0])[1] > 0.4:
        raise ValueError("Joint landmark mismatch for the head. Positive yaw must turn the right ear forward")


def stressed(spec, edge=0., overhang=0., radius=0., shallow=0.):
    """Dimensional errors. The pivot moves with the overhang and the head is lowered by a negative edge."""
    spec = copy.deepcopy(spec)
    h = spec["head"]
    h["edge"] += edge
    h["overhang"] += overhang
    if h["chamfer_depth"]:
        ratio = h["chamfer_width"]/h["chamfer_depth"]
        h["chamfer_depth"] = max(0., h["chamfer_depth"]-shallow)
        h["chamfer_width"] = h["chamfer_depth"]*ratio
    spec["arm"]["radius"] += radius
    return spec
