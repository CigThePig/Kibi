"""PR 2's shoulder, untouched, and what happens to its checks when a cheaper servo takes over a joint.

Everything is judged by engine/shoulder itself. This file only swaps component records and reads the verdicts.
"""
import copy
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
UPPER = HERE.parent/"shoulder"
DATA = HERE.parents[1]/"reference"/"kibi-25cm"/"whole-body"       # the inputs and results of the 25 cm benchmark
if str(UPPER) not in sys.path:
    sys.path.insert(0, str(UPPER))
import design as dm      # noqa: E402  PR 2's modules keep their names
import drive             # noqa: E402
import judge             # noqa: E402
import moves as mv       # noqa: E402
import solids as sd      # noqa: E402

BUDGET = "SCS0009"               # sold by Waveshare as the SC09
SWAPS = {"B2": (), "side": ("side",), "front": ("front",), "yaw": ("yaw",), "all": ("side", "front", "yaw")}


def spec_b2(swap=()):
    """B2's parameters. A swap changes only which servo record drives a joint, with nothing else retuned."""
    key, spec, waves = dm.candidate("B2")
    spec = copy.deepcopy(spec)
    for joint in swap:
        if joint in ("side", "front"):
            spec["B"][f"{joint}_servo"] = BUDGET
        elif joint == "yaw":
            # PR 2 reads the neck servo from the STS3032 record, so keep the shoulders on a copy of it.
            own = copy.deepcopy(spec["actuators"]["STS3032"])
            spec["actuators"]["STS3032 shoulder"] = own
            for j in ("side", "front"):
                if spec["B"][f"{j}_servo"] == "STS3032":
                    spec["B"][f"{j}_servo"] = "STS3032 shoulder"
            spec["actuators"]["STS3032"] = copy.deepcopy(spec["actuators"][BUDGET])
        else:
            raise ValueError(f"Unknown joint {joint}")
    return key, spec, waves


def servo_of(spec, joint):
    return spec["actuators"]["STS3032" if joint == "yaw" else spec["B"][f"{joint}_servo"]]


def substitution(name, cases=tuple(judge.CASES), crew=None):
    """PR 2's full judgement of one swap."""
    key, spec, waves = spec_b2(SWAPS[name])
    exp = mv.experiment()
    result = judge.evaluate(key, spec, exp, mv.known(exp, waves), drive.bodies(key, spec), cases, True, crew)
    worst = {}
    for r in result["rows"]:
        for k, w in r["worst"].items():
            v = w["value"]
            old = worst.get(k)
            rank = (judge.ORDER.index(w["status"]), -(float("inf") if v is None else v))
            if old is None or rank < old[0]:
                worst[k] = (rank, dict(value=judge.plain(v), status=w["status"], gesture=r["gesture"], load_g=r["load_g"], case=w["case"], joint=w.get("joint")))
    return dict(swap=name, joints=list(SWAPS[name]), status=result["status"], nominal=result["status_nominal"], head_gap_mm=result["head_gap_mm"],
                hand_error_mm=result["hand_error_mm"], worst={k: v[1] for k, v in worst.items()}, failures=judge.failures(result))


def main(out):
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with judge.pool() as crew:
        rows = {}
        for n in SWAPS:
            rows[n] = substitution(n, crew=crew)
            print(n, rows[n]["status"], rows[n]["nominal"], round(rows[n]["head_gap_mm"], 2), round(rows[n]["hand_error_mm"], 2), len(rows[n]["failures"]), flush=True)
            out.write_text(json.dumps(dict(schema="kibi-upper-swaps-1", budget=BUDGET, rows=rows), indent=1, allow_nan=False)+"\n")


if __name__ == "__main__":
    main(sys.argv[1])
