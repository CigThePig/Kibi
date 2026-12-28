"""The character model: see what is in it, change it, test it and write its files.

    python engine/character.py list                             modules, servos and printed parts, with weights and prices
    python engine/character.py build                            print files, STEP, simulator files and the 3D page, in runs/character
    python engine/character.py show                             only the 3D page
    python engine/character.py fit                              do real parts touch, at rest, over every joint's travel and during the moves?
    python engine/character.py servo --joint elbow --load 40    test each servo on a virtual bench
    python engine/character.py power                            what the supply has to give, and which known ones can
    python engine/character.py sim                              the full simulated trials, the same ones as for every other body

Changes go after the command, for this run only:

    python engine/character.py list without=bow,ears
    python engine/character.py servo servos.elbow=SC09 --joint elbow
    python engine/character.py build control.ankle_d=0.08 --out runs/softer

To keep a change, or to add a part of your own, edit the configuration called character in design/configs.json. A word without an
equals sign is the name of another drawn configuration.
"""
import argparse
from collections import Counter, defaultdict
from pathlib import Path
import sys
import time

ENGINE = Path(__file__).resolve().parent
RUNS = ENGINE.parent/"runs"


def listing(config):
    import body
    import mass
    robot = body.build(config)
    rows = body.solids(robot)
    by = defaultdict(list)
    for r in rows:
        by[r.module].append(r)
    c = robot.dims["config"]
    from layout import MODULES
    print(f"{c['name']}: {mass.table(robot)['total_g']:.0f} g, {len(robot.driven)} servos, {sum(r.kind == 'designed' for r in rows)} printed parts\n")
    print(f"{'module':15} {'weight':>7}  {'printed':>7}  can be left out")
    for m in [*(m for m in MODULES if m in by), *(m for m in by if m not in MODULES)]:
        print(f"{m:15} {sum(r.mass for r in by[m]):5.0f} g  {sum(r.kind == 'designed' for r in by[m]):7}  {'yes' if m in MODULES or m == 'added' else 'no'}")
    if c["without"]:
        print("left out:", ", ".join(c["without"]))
    print("\nservos:", ", ".join(f"{n} {s}" for s, n in Counter(j.servo for j in robot.driven).items())+("" if "hands" in body.left_out(c) else ". A hand that moves has one more"))
    for side, kind in c["arms"].items():
        if kind != "fork":
            import geared
            print(geared.told(side, c["wrists"][side], sum(r.mass for r in rows if r.link.startswith(side) and r.link.split("_", 1)[1] in geared.LINKS and r.module != "hands")))
    if "hands" not in body.left_out(c):
        import digits
        import hand_command
        for side, kind in c["hands"].items():
            own = sum(r.mass for r in rows if r.module == "hands" and r.name.startswith(side))
            print(f"{side} hand: {kind}, {own:.0f} g{', with a servo of its own' if digits.moves(kind) else ''}. {digits.SPEC['kinds'][kind]}. Can {', '.join(hand_command.Hand(kind, side).can)}")
    for k, v in c["servos"].items():
        print(f"   servos.{k}={v}")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=["list", "build", "show", "fit", "servo", "power", "sim"])
    p.add_argument("config", nargs="*", metavar="CHANGE", help="such as without=bow or servos.elbow=SC09")
    p.add_argument("--out", type=Path, help="folder for the results, runs/character by default")
    p.add_argument("--no-step", action="store_true", help="build: leave out the STEP file, which takes longest")
    p.add_argument("--joint", action="append", help="servo: only this joint, on both sides if they carry different things")
    p.add_argument("--load", type=float, default=0., help="servo: grams in the right hand")
    p.add_argument("--volts", type=float, help="servo: supply voltage, 6 by default")
    a = p.parse_args(argv)
    config = a.config if a.config and "=" not in a.config[0] else ["character", *a.config]
    out = a.out or RUNS/"character"
    sys.path[:0] = [str(ENGINE), str(ENGINE/"character")]
    began = time.time()
    good = True
    import body
    try:
        if body.build(config).dims["config"]["body"] != "drawn":
            p.error(f"{config[0]} is made of blocks. Use engine/workbench.py for it")
    except ValueError as e:
        p.error(str(e))
    if a.what == "list":
        listing(config)
    if a.what == "build":
        import files
        r = files.everything(config, out, not a.no_step)
        files.tell(r, out)
        good = r["ok"]
    if a.what in ("build", "show"):
        import show
        r = show.everything(config, out)
        print(f"Open {r['path']} in a browser, also on a phone. {r['bytes']/1e6:.1f} MB, needs no network")
        good &= "fail" not in r["moves"].values()
        print("moves:", ", ".join(f"{k} {v}"+(f" ({r['cannot'][k]})" if k in r["cannot"] else "") for k, v in r["moves"].items()))
    if a.what == "build":
        import agree
        good &= agree.tell(agree.compare(out, not a.no_step))
    if a.what == "fit":
        import fitting
        good = fitting.tell(fitting.everything(config))
    if a.what == "servo":
        import servos
        servos.main([*config, *(w for j in a.joint or [] for w in ("--joint", j)), "--load", str(a.load), *(["--volts", str(a.volts)] if a.volts else []), *(["--out", str(a.out)] if a.out else [])])
    if a.what == "power":
        import power
        power.main(config)
    if a.what == "sim":
        import json
        import subprocess
        good = subprocess.run([sys.executable, str(ENGINE/"workbench.py"), json.dumps(config), "--full", "--must-pass", *(["--out", str(a.out)] if a.out else [])]).returncode == 0
    print(f"{time.time()-began:.0f} s")
    if not good:
        raise SystemExit("Something did not pass. It is named above.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    main()
