"""The design search, kept so the trade-offs can be read and repeated. Uses only declared trials, never the challenge set."""
import itertools
import json
from pathlib import Path
import sys
import time

import bench
import mass
import robot as rb
import score
import trials

ROOT = Path(__file__).resolve().parents[2]


def grids():
    """name -> list of (label, build, control)."""
    out = {}
    out["L2 stance"] = [(f"foot centre {c}, pivots at y {y}", dict(lower="L2", servos=None, changes={"L2.hip_y": y, "L2.foot.inner": c-12., "L2.foot.outer": c+12.}), None)
                        for c, y in itertools.product((17., 18.5, 20.), (0., -5., -9.))]
    out["L2 waist control"] = [(f"p {p}, d {d}, i {i}", dict(lower="L2", servos=None), dict(waist_p=p, waist_d=d, waist_i=i))
                               for p, d, i in ((0, 0, 0), (.3, .03, 1.5), (.5, .03, 1.5), (.5, .06, 1.5), (.8, .03, 1.5), (.5, .03, 3.), (.8, .06, 3.))]
    out["L10 balance control"] = [(f"ankle p {p}, d {d}, i {i}, sway d {s}, roll p {r}", dict(lower="L10", servos=None), dict(ankle_p=p, ankle_d=d, ankle_i=i, sway_d=s, roll_p=r, roll_i=0., limit_deg=12.))
                                  for p, d, i, s, r in ((0, 0, 0, 0, 0), (.4, .05, .7, .08, 0), (.4, .1, .7, .08, 0), (.6, .1, 1.5, .08, 0), (.3, .03, 1.5, .08, 0), (.8, .1, 1.5, .08, .2), (.4, .03, 1.5, .15, .2), (.6, .05, 3., .08, 0))]
    out["L10 stance"] = [(f"leg gap {g}, foot {a} to {b}, heel {h}", dict(lower="L10", servos=None, changes={"L10.leg_gap": g, "L10.foot_inner": a, "L10.foot_outer": b, "L10.heel": h}), None)
                         for g, a, b, h in ((2.2, -12., 18.9, -23.5), (4., -12., 18.9, -23.5), (6., -12., 18.9, -23.5), (4., -14., 18.9, -26.), (2.2, -12., 21., -26.))]
    return out


def margin(rows):
    """Mean of how much of each numeric limit is used, 1 meaning at the limit. Only sorts variants with equal passes."""
    g = trials.experiment()["gates"]
    use = []
    for r in rows:
        for k in r["states"]:
            v, lim = r["metrics"].get(k), g.get(k, {}).get("value") if isinstance(g.get(k), dict) else None
            if isinstance(v, (int, float)) and lim:
                use.append(min(3., lim/v if k in score.LEAST and v > 0 else v/lim))
            elif v in (None, "never"):
                use.append(3.)
    return sum(use)/len(use)


def explore(names, out):
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    found = json.loads(out.read_text()) if out.exists() else {}
    with bench.pool() as crew:
        for name in names:
            rows = []
            for label, build, control in grids()[name]:
                t = time.time()
                need = bench.run([dict(j, gaps=False) for j in bench.required(build, control)], crew)
                hard = bench.run([dict(j, gaps=False) for j in bench.adverse(build, control)], crew)
                for r in need+hard:             # arm clearance does not depend on the legs and is judged in the full comparison
                    r["states"].pop("head_gap_mm", None)
                    r["status"] = score.overall(r["states"])
                robot = rb.build(**build)
                row = dict(label=label, build=build, control=control, mass_g=round(mass.table(robot)["total_g"], 1), nominal=bench.summary(need), adverse=bench.summary(hard), limit_use=round(margin(need+hard), 4))
                rows.append(row)
                print(f"{name}: {label}: {row['nominal']['passed']}/{row['nominal']['total']} and {row['adverse']['passed']}/{row['adverse']['total']}, use {row['limit_use']:.3f}, {time.time()-t:.0f} s", flush=True)
            found[name] = rows
            out.write_text(json.dumps(dict(found), indent=1)+"\n")


if __name__ == "__main__":
    explore(sys.argv[2:] or list(grids()), sys.argv[1])
