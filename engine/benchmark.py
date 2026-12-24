"""Does the engine still give the published results of the 25 cm Kibi? Run this after changing anything in the engine.

    python engine/benchmark.py                          the short form of all three studies, about 4 minutes
    python engine/benchmark.py whole-body               the recommended legs on every required trial and three hard cases
    python engine/benchmark.py whole-body challenge     all six legs on the 40 random cases, about 5 minutes
    python engine/benchmark.py whole-body full          all six legs on everything, about 25 minutes
    python engine/benchmark.py whole-body workshop      print files, the coin test, one step, cup reach and cheaper shoulder servos
    python engine/benchmark.py shoulder [full]          two shoulders in four drive cases, or four in all fourteen (13 minutes)
    python engine/benchmark.py head-turn [full]         the published finalists again, or the whole search (5 minutes)
    python engine/benchmark.py compare NEW              only compare a whole-body record that was made before

Every trial has to get the published verdict on every gate, and every number has to agree within the tolerance below.
A whole-body trial that differs runs again with its mass changed by a few parts in a billion. If that alone moves it as
far as the published result, the trial hangs on how a processor rounds. It is then listed as too close to call.
The published files are only read. New records go to runs/benchmark.
"""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ENGINE = Path(__file__).resolve().parent
REFERENCE = ENGINE.parent/"reference"/"kibi-25cm"
PUBLISHED = REFERENCE/"whole-body"/"results"
OUT = ENGINE.parent/"runs"/"benchmark"
# Another processor rounds differently, and contact makes a little of that grow. A real change in the model is far larger.
SHARE, LEAST = .02, .02
NUDGES = tuple(k*1e-9 for k in (-4, -3, -2, -1, 1, 2, 3, 4))        # of the mass, far less than any scale can see
GROUPS = ("required", "adverse", "numerics", "edge")
WHOLE = ("mass_g", "feasible", "robust_share", "push", "hand_wobble_mm", "dims")


def numbers(value, path=""):
    """Every number in a nested record, by its path."""
    if isinstance(value, dict):
        for k, v in value.items():
            yield from numbers(v, f"{path}.{k}" if path else k)
    elif isinstance(value, (list, tuple)):
        for i, v in enumerate(value):
            yield from numbers(v, f"{path}[{i}]")
    elif isinstance(value, (int, float)) and not isinstance(value, bool):
        yield path, float(value)


def apart(name, new, old):
    """Numbers that differ by more than the tolerance, and texts that differ at all."""
    a, b = dict(numbers(new)), dict(numbers(old))
    out = [f"{name}: {k} {'appeared' if k in a else 'is missing'}" for k in sorted(set(a) ^ set(b))]
    # A time at which a maximum was reached can jump between two equal peaks, so it is not compared.
    return out+[f"{name}: {k} is {a[k]:.4g} and was {b[k]:.4g}" for k in a if k in b and not k.endswith("_at_s") and abs(a[k]-b[k]) > max(LEAST, SHARE*abs(b[k]))]


def nudged(row, folder):
    """The same trial again, each time with a mass that differs by a few parts in a billion."""
    import bench
    import numpy as np
    with np.load(Path(folder)/row["trace"]) as z:
        job = json.loads(str(z["meta"]))["job"]
    case = job.get("case") or {}
    with bench.pool() as crew:
        return bench.run([dict(job, case=dict(case, mass_factor=case.get("mass_factor", 1.)*(1+e))) for e in NUDGES], crew)


def hangs_on_rounding(row, was, again):
    """Do these reruns move as far as the published result, in every verdict and number that differs?"""
    for k in set(row["states"]) | set(was["states"]):
        if row["states"].get(k) != was["states"].get(k) and was["states"].get(k) not in [r["states"].get(k) for r in again]:
            return False
    tries, then, now = [dict(numbers(r["metrics"])) for r in (row, *again)], dict(numbers(was["metrics"])), dict(numbers(row["metrics"]))
    if set(then) != set(now):
        return False
    for k, v in then.items():
        low, high = min(t.get(k, v) for t in tries), max(t.get(k, v) for t in tries)       # a try can lack a number, such as a settling time of "never"
        room = high-low+max(LEAST, SHARE*abs(v))        # nine tries don't find the ends of the range, so it counts double
        if not k.endswith("_at_s") and not low-room <= v <= high+room:
            return False
    return True


def rows_apart(name, new, old, folder=None, close=None):
    """Rows are matched by label, so a shorter new run is compared with its part of the published one."""
    old = {r["label"]: r for r in old}
    out, seen = [], 0
    for i, r in enumerate(new):
        was = old.get(r["label"])
        if was is None:
            out.append(f"{name}, {r['label']}: not in the published record")
            continue
        seen += 1
        more = [] if r["states"] == was["states"] else [f"{name}, {r['label']}: verdicts changed: "+", ".join(f"{k} {was['states'].get(k)} to {v}" for k, v in r["states"].items() if v != was["states"].get(k))]
        more += apart(f"{name}, {r['label']}", r["metrics"], was["metrics"])
        if more and folder and r.get("trace") and hangs_on_rounding(r, was, nudged(r, folder)):
            close += more
            new[i] = was                                # so that totals and ranking are compared as if it had come out the same
        else:
            out += more
    return out, seen


def compare(new, old, folder=None):
    """All differences between two records, how many trials were compared, and the differences that only rounding makes.

    Without the folder that holds the traces of the new record nothing can run again, and every difference counts.
    """
    out, count, close = [], 0, []
    for cid, a in new["candidates"].items():
        b = old["candidates"].get(cid)
        if b is None:
            out.append(f"{cid}: not in the published record")
            continue
        if new["mode"] == "challenge":
            more, n = rows_apart(cid, a["rows"], b["rows"], folder, close)
            out, count = out+more, count+n
            a["passed"] = sum(r["status"] == "pass" for r in a["rows"])
            if (a["passed"], a["total"]) != (b["passed"], b["total"]):
                out.append(f"{cid}: passed {a['passed']} of {a['total']} and was {b['passed']} of {b['total']}")
            continue
        for g in GROUPS:
            if g in a and isinstance(a[g][0], dict) and "states" in a[g][0]:
                more, n = rows_apart(f"{cid} {g}", a[g], b[g], folder, close)
                out, count = out+more, count+n
        a["robust_share"] = sum(r["status"] == "pass" for r in a["adverse"])/len(a["adverse"])
        for k in ("mass_g", "dims") if new["mode"] == "quick" else WHOLE:
            out += apart(f"{cid} {k}", a[k], b[k])
            if isinstance(a[k], str) and a[k] != b[k]:
                out.append(f"{cid}: {k} is {a[k]} and was {b[k]}")
    if new["mode"] == "full":
        if new["ranking"]["winner"] != old["ranking"]["winner"]:
            out.append(f"{new['ranking']['winner']} wins and it was {old['ranking']['winner']}")
        elif (ranked(new) if close else new["ranking"]) != old["ranking"]:
            out.append("The ranking changed")
    return out, count, close


def ranked(record):
    """The ranking worked out again from the rows as they now stand."""
    import kibi
    return json.loads(json.dumps(kibi.rank(list(record["candidates"].values()), kibi.trials.experiment())))


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def altered():
    """Published files that are not what they were. SHA256SUMS lists them, one folder at a time."""
    out = []
    for listing in sorted(REFERENCE.rglob("SHA256SUMS"))+sorted(REFERENCE.rglob("*.sha256")):
        for line in listing.read_text(encoding="utf-8").splitlines():
            digest, name = line.split(maxsplit=1)
            path = listing.parent/name.lstrip("*")
            if not path.exists() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                out.append(path.relative_to(REFERENCE).as_posix())
    return out


def whole_body(mode):
    """Differences and the number of trials compared."""
    import kibi
    if mode == "workshop":
        return workshop()
    folder = OUT/"whole-body"/mode
    new = kibi.challenge(folder) if mode == "challenge" else kibi.full(folder, mode == "quick")
    return against(json.loads(json.dumps(kibi.judge.plain(new))), folder)


def against(new, folder):
    return compare(new, read(PUBLISHED/("challenge.json" if new["mode"] == "challenge" else "record.json")), folder)


def script(name, *arguments):
    """Run one of the older studies as its own program. It writes to a new folder and fails on its own if a check breaks."""
    subprocess.run([sys.executable, str(ENGINE/name), *map(str, arguments)], check=True)


def facts(value, path=""):
    """Every yes or no in a nested record, by its path."""
    if isinstance(value, bool):
        yield path, value
    elif isinstance(value, (dict, list)):
        for k, v in value.items() if isinstance(value, dict) else enumerate(value):
            yield from facts(v, f"{path}.{k}")


def workshop():
    """What was worked out beside the ranking, each by its own script: cup reach, weaker shoulder servos, one step, the coin test, print files."""
    folder = OUT/"whole-body"/"workshop"
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir(parents=True)
    script("whole-body/offer.py", folder/"offer")
    script("whole-body/upper.py", folder/"swaps.json")
    script("whole-body/step.py", folder/"step.json")
    script("whole-body/first_test.py", "decide", folder/"first-test-decision.json")
    script("whole-body/exports.py", folder/"files", "L2-SC09")
    out, seen = [], 0
    for made, old in (("offer/screen.json", "offer/screen.json"), ("swaps.json", "results/swaps.json"), ("step.json", "results/step.json"),
                      ("first-test-decision.json", "results/first-test-decision.json"), ("files/first-test.json", "results/first-test.json")):
        a, b = read(folder/made), read(REFERENCE/"whole-body"/old)
        out += apart(made, a, b)+([f"{made}: a yes or no changed"] if dict(facts(a)) != dict(facts(b)) else [])
        seen += len(dict(numbers(a)))
    for name in ("assembly.md", "first-experiment.csv", "parts-L2-SC09.csv"):
        out += [] if (folder/"files"/name).read_text(encoding="utf-8") == (PUBLISHED/name).read_text(encoding="utf-8") else [f"{name} reads differently"]
        seen += 1
    out += [] if read(folder/"files"/"workshop.json")["ok"] else ["a print or CAD file failed its own check"]
    return out, seen


def shoulder(mode):
    """A short run sees fewer drive cases, so only what does not depend on them is compared."""
    folder = OUT/"shoulder"/mode
    shutil.rmtree(folder, ignore_errors=True)
    script("shoulder/compare.py", mode, folder)
    new, old = read(folder/"record.json"), read(REFERENCE/"shoulder"/"results"/"record.json")
    out = [d for k in ("legacy", "nested") for d in apart(k, new[k], old[k])]
    seen = 0
    for name, a in new["designs"].items():
        b = old["designs"][name]
        for k in ("head_gap_mm", "hand_error_mm", "lifted_mass_g", "arm_mass_g", "carrier_mass_g", "cost_cad", "shared_cost_cad", "strict_excess_mm", "sweeps", "fit"):
            out += apart(f"{name} {k}", a[k], b[k])
            seen += len(dict(numbers({k: a[k]})))
        if mode == "full":
            out += apart(f"{name} rows", a["rows"], b["rows"])+[f"{name}: a verdict changed" for _ in [0] if [r["status"] for r in a["rows"]] != [r["status"] for r in b["rows"]] or a["status"] != b["status"]]
            seen += len(dict(numbers(a["rows"])))
    if mode == "full" and new["ranking"]["winner"] != old["ranking"]["winner"]:
        out.append(f"{new['ranking']['winner']} wins and it was {old['ranking']['winner']}")
    return out, seen


def head_turn(mode):
    """A short run works the published finalists out again. A full one repeats the search that found them."""
    saved = REFERENCE/"head-turn"/"results"
    if mode == "quick":
        sys.path.insert(0, str(ENGINE/"head-turn"))
        import optimize
        old = read(saved/"record.json")
        rows = {role: optimize.recalculate(saved/"record.json", name) for role, name in old["shortlist"]["roles"].items()}
        return [f"{role}: gap is {r['recalculated_gap_mm']:.4g} and was {r['saved_gap_mm']:.4g}" for role, r in rows.items() if not r["matches"]], len(rows)
    folder = OUT/"head-turn"
    shutil.rmtree(folder, ignore_errors=True)
    mango = OUT.parent/"mango"          # a checkout of the pinned revision in head-turn/pinned.py, if there is one: one more opinion
    script("head-turn/optimize.py", folder, "--mode", "full", "--mujoco", "--cad", *(("--mango", mango) if mango.exists() else ()))
    new, old = read(folder/"record.json"), read(saved/"record.json")
    out = [f"{role} is {name} and was {old['shortlist']['roles'].get(role)}" for role, name in new["shortlist"]["roles"].items() if name != old["shortlist"]["roles"].get(role)]
    pick = lambda r: {k: dict(gap=f["row"]["gap_mm"], nominal=f["row"]["nominal_gap_mm"], reserved=f["reserved"]["bare"]["gap_mm"]) for k, f in r["finalists"].items()}
    return out+apart("finalist", pick(new), pick(old)), len(dict(numbers(pick(new))))


STUDIES = {"whole-body": (whole_body, ("quick", "challenge", "full", "workshop")), "shoulder": (shoulder, ("quick", "full")), "head-turn": (head_turn, ("quick", "full"))}


def main(argv):
    if argv[:1] == ["compare"] and len(argv) == 2:
        todo = {argv[1]: lambda: against(read(argv[1]), Path(argv[1]).parent)}
    elif not argv:
        todo = {f"{name}, quick": (lambda f=f: f("quick")) for name, (f, _) in STUDIES.items()}
    elif argv[0] in STUDIES and len(argv) <= 2 and (argv[1:] or ["quick"])[0] in STUDIES[argv[0]][1]:
        mode = (argv[1:] or ["quick"])[0]
        todo = {f"{argv[0]}, {mode}": lambda: STUDIES[argv[0]][0](mode)}
    else:
        raise SystemExit(__doc__)
    if altered():
        raise SystemExit("The published files have changed, so there is nothing to compare with: "+", ".join(altered()))
    sys.path.insert(0, str(ENGINE/"whole-body"))
    bad = 0
    for name, f in todo.items():
        out, count, *close = f()
        if not count:
            out = ["nothing was compared, so nothing is confirmed"]
        print(f"\n{name}: compared {count} results with the published record. "+(f"{len(out)} differences:" if out else f"Every verdict is the same, and every number agrees within {SHARE:.0%}"+(", apart from trials that are too close to call." if any(close) else ".")), *out[:60], sep="\n- ", flush=True)
        if any(close):
            print("Too close to call, because a few parts in a billion of the mass move these just as far:", *close[0][:60], sep="\n- ", flush=True)
        bad += bool(out)
    raise SystemExit(bool(bad))


if __name__ == "__main__":
    main(sys.argv[1:])
