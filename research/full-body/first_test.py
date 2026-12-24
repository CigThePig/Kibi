"""What the unpowered legs should do on the load stand, before anyone prints them.

The printed two-servo legs carry a cup of coins with the mass and centre of the upper body. Both servos are locked
stand-ins. Gravity rests the legs on the front stop of their free play. Shims under the front edge of the stand tip it
back until Kibi rocks onto the back stop, and the pointer jumps by the free play. This file predicts that jump.

    python first_test.py OUT.json
    python first_test.py decide OUT.json      which jump would change the recommendation, about 5 minutes
"""
import json
import math
from pathlib import Path
import sys

import numpy as np

import fixtures
import mass
import plant as pl
import robot as rb

PLAY = (.4, .8, 1.2, 1.6, 2., 3., 4.)
REACH = 6.5                                             # degrees the stand tips back
COIN_DEG = math.degrees(math.asin(fixtures.COIN["thick_mm"]/106))       # the stand is 108 mm deep and turns about its rounded back edge
EACH = .25                                              # a reading every quarter degree


def locked(robot, table, case):
    """The free-standing model with every servo shaft held at its starting angle, as the clamped stand-ins do."""
    text = pl.xml(robot, table, case)
    rest = rb.rest(robot)
    hold = "".join(f'<joint joint1="{j.name} rotor" polycoef="{math.radians(rest[j.name]):.9g} 0 0 0 0" solref="0.002 1" {pl.HARD}/>' for j in robot.driven)
    return text.replace("<equality>", "<equality>"+hold, 1)


def tilt(robot, table, play):
    """Pointer reading in mm against backward tilt, tipping back and then returning to level."""
    case = dict(link_play_deg=play, lash_deg=0.)
    p = pl.Plant(robot, table, case, text=locked(robot, table, case))
    p.place(rb.rest(robot))
    p.kp = 0.                                           # the stand-ins need no drive
    point = np.array([0, 0, (fixtures.POINTER-145)*1e-3])
    zero = np.zeros(len(p.names))
    feet = p.d.site_xpos[p.sites].copy()
    read = lambda: float((p.d.xpos[p.torso]+p.d.xmat[p.torso].reshape(3, 3)@point)[1]*1e3-(p.d.site_xpos[p.sites]-feet)[:, 1].mean()*1e3)    # the stand's pockets hold the feet
    angles = np.r_[0:REACH+1e-9:EACH, REACH-EACH:-1e-9:-EACH]
    now, out = 0., []
    for a in angles:
        for i in range(2100):            # a quarter degree takes 0.05 s, then a second of rest
            b = math.radians(now+(a-now)*min(1., (i+1)/100))
            p.m.opt.gravity[:] = 0, -pl.G*math.sin(b), -pl.G*math.cos(b)
            p.advance(zero)
        now = a
        out.append((float(a), round(read(), 3)))
    slip = float(np.linalg.norm(p.d.site_xpos[p.sites]-feet, axis=1).max()*1e3)
    up = out[:len(angles)//2+1]
    fell = next((a for a, r in out if abs(r) > 25), None)
    soft = (up[0][1]-up[4][1])/(4*EACH)                            # mm per degree while the legs rest on the front stop
    first = next((i for i in range(len(up)-1) if up[i][1]-up[i+1][1] > .5), None)
    # The legs need a moment to cross their play, so the reading after the jump is taken half a degree later.
    jump = None if first is None or first+3 >= len(up) or abs(up[first+3][1]) > 25 else (up[first][1]-up[first+3][1]-3*EACH*soft, up[first+1][0])
    home = next((y[0] for x, y in zip(out[len(up)-1:], out[len(up):]) if y[1]-x[1] > .5), None)
    return dict(play_deg=play, jump_mm=jump and round(jump[0], 2), rocks_back_at_deg=jump and jump[1], rocks_home_at_deg=home, falls_at_deg=fell, level_mm=out[0][1], soft_mm_per_deg=round(soft, 3), foot_moved_mm=round(slip, 3), readings=out)


def predict():
    robot = rb.build("L2")
    table = mass.table(robot)
    return dict(schema="kibi-first-test-1", evidence="simulation only", pointer_mm=fixtures.POINTER, assumed_play_deg=pl.CASE["link_play_deg"], tilt=[tilt(robot, table, v) for v in PLAY],
                note="The simulated upper body stands in for the coins, which match its mass and centre. Printed parts are rigid here.")


def chart(r, shown=(.4, .8, 1.6)):
    """Pointer against tilt while the stand tips back. The assumed play is drawn in colour and its neighbours in grey."""
    rows = [t for t in r["tilt"] if t["play_deg"] in shown]
    W, H, left, right, top, low = 720, 400, 64, 176, 92, 62
    X = lambda a: left+(W-left-right)*a/REACH
    Y = lambda v: top+(H-top-low)*(4-v)/8
    ink, soft = "#23211f", "#6b655d"
    out = [f'<text x="24" y="34" font-size="19" font-weight="600">What the first test should show</text>',
           f'<text x="24" y="56" font-size="13.5" fill="{soft}">Pointer 200 mm up, in mm, as the stand tips back. Simulated for three amounts of free play.</text>']
    for v in range(-4, 5, 2):
        out.append(f'<path d="M{left} {Y(v):.1f}H{W-right}" stroke="#d9d3c7"/><text x="{left-10}" y="{Y(v)+4:.1f}" font-size="12.5" text-anchor="end" fill="{soft}">{str(v).replace("-", "−")}</text>')
    for a in range(0, 7):
        out.append(f'<text x="{X(a):.1f}" y="{H-low+20}" font-size="12.5" text-anchor="middle" fill="{soft}">{a}°</text>')
    out.append(f'<text x="{(left+W-right)/2:.0f}" y="{H-low+42}" font-size="13" text-anchor="middle" fill="{soft}">Backward tilt of the stand. One CA$2 coin under the front edge adds {COIN_DEG:.2f}°.</text>')
    n = round(REACH/EACH)+1
    for t in sorted(rows, key=lambda t: t["play_deg"] == .8):
        main = t["play_deg"] == .8
        up = t["readings"][:n]
        out.append(f'<path d="M{"L".join(f"{X(a):.1f} {Y(v):.1f}" for a, v in up)}" fill="none" stroke="{"#d95a16" if main else "#8f887c"}" stroke-width="{3 if main else 2}" stroke-linejoin="round"/>')
        out.append(f'<text x="{X(REACH)+10:.1f}" y="{Y(up[-1][1])+5:.1f}" font-size="13.5" font-weight="{600 if main else 400}" fill="{ink}">{t["play_deg"]:g}° of play{", assumed" if main else ""}</text>')
        if main:
            k = next(i for i, (a, _) in enumerate(up) if a == t["rocks_back_at_deg"])
            y = Y(up[k][1])-11
            out.append(f'<text x="{X(up[k-1][0])-12:.1f}" y="{y+16:.1f}" font-size="13.5" font-weight="600" text-anchor="end">Jumps {t["jump_mm"]:.1f} mm</text>')
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="system-ui,sans-serif" fill="{ink}"><rect width="{W}" height="{H}" fill="#fffdf8"/>{"".join(out)}</svg>\n')


def save(path, r):
    Path(path).write_text(json.dumps(r, separators=(",", ":")).replace('{"play_deg"', '\n {"play_deg"')+"\n", encoding="utf-8")


def decide(values=(.8, 2., 3., 4., 5., 6.)):
    """The 20 hard cases of the recommended legs again, each with at least this much play in the feet."""
    import bench
    import kibi
    exp = bench.trials.experiment()
    best, cs = kibi.candidates()
    jobs = []
    for v in values:
        for j in bench.adverse(kibi.build_of(cs[best]), exp=exp):
            jobs.append(dict(j, case=dict(j["case"], link_play_deg=max(v, j["case"].get("link_play_deg", 0))), gaps=False))
    with bench.pool() as crew:
        rows = bench.run(jobs, crew)
    n = len(jobs)//len(values)
    out = []
    for k, v in enumerate(values):
        mine = rows[k*n:(k+1)*n]
        good = lambda r: all(s == "pass" for g, s in r["states"].items() if g != "head_gap_mm")
        out.append(dict(play_deg=v, passed=sum(map(good, mine)), total=n, stood=sum(r["states"].get("fall_tilt_deg") == "pass" for r in mine), failing=[dict(case=r["label"], gates=[g for g, s in r["states"].items() if s != "pass" and g != "head_gap_mm"]) for r in mine if not good(r)]))
    return dict(schema="kibi-first-test-decision-1", evidence="simulation only", design=best, trial="hello with 20 g", rows=out)


if __name__ == "__main__":
    if sys.argv[1:2] == ["decide"]:
        r = decide()
        Path(sys.argv[2]).write_text(json.dumps(r, indent=1)+"\n", encoding="utf-8")
        for row in r["rows"]:
            print(row["play_deg"], row["passed"], "of", row["total"], "stood", row["stood"], [(f["case"], f["gates"]) for f in row["failing"]])
        raise SystemExit
    r = predict()
    if len(sys.argv) > 1:
        save(sys.argv[1], r)
        Path(sys.argv[1]).with_suffix(".svg").write_text(chart(r), encoding="utf-8")
    for row in r["tilt"]:
        print({k: v for k, v in row.items() if k != "readings"})
