"""Does the engine still give the published results of the 25 cm Kibi? Run this after changing anything in the engine.

    python engine/benchmark.py              the recommended body: every required trial and three hard cases, about 2 minutes
    python engine/benchmark.py challenge    all six bodies on the 40 random cases, about 5 minutes
    python engine/benchmark.py full         all six bodies on everything, about 20 minutes
    python engine/benchmark.py compare NEW  only compare a record that was made before

Every trial has to get the published verdict on every gate, and every number has to agree within the tolerance below.
The published files are only read. A new record goes to runs/benchmark.
"""
import json
from pathlib import Path
import sys

ENGINE = Path(__file__).resolve().parent
sys.path.insert(0, str(ENGINE/"whole-body"))
PUBLISHED = ENGINE.parent/"reference"/"kibi-25cm"/"whole-body"/"results"
OUT = ENGINE.parent/"runs"/"benchmark"
# Another processor rounds differently, and contact makes a little of that grow. A real change in the model is far larger.
SHARE, LEAST = .02, .02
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


def rows_apart(name, new, old):
    """Rows are matched by label, so a shorter new run is compared with its part of the published one."""
    old = {r["label"]: r for r in old}
    out, seen = [], 0
    for r in new:
        was = old.get(r["label"])
        if was is None:
            out.append(f"{name}, {r['label']}: not in the published record")
            continue
        seen += 1
        if r["states"] != was["states"]:
            out.append(f"{name}, {r['label']}: verdicts changed: "+", ".join(f"{k} {was['states'].get(k)} to {v}" for k, v in r["states"].items() if v != was["states"].get(k)))
        out += apart(f"{name}, {r['label']}", r["metrics"], was["metrics"])
    return out, seen


def compare(new, old):
    """All differences between two records, and how many trials were compared."""
    out, count = [], 0
    for cid, a in new["candidates"].items():
        b = old["candidates"].get(cid)
        if b is None:
            out.append(f"{cid}: not in the published record")
            continue
        if new["mode"] == "challenge":
            more, n = rows_apart(cid, a["rows"], b["rows"])
            out, count = out+more, count+n
            if (a["passed"], a["total"]) != (b["passed"], b["total"]):
                out.append(f"{cid}: passed {a['passed']} of {a['total']} and was {b['passed']} of {b['total']}")
            continue
        for g in GROUPS:
            if g in a and isinstance(a[g][0], dict) and "states" in a[g][0]:
                more, n = rows_apart(f"{cid} {g}", a[g], b[g])
                out, count = out+more, count+n
        for k in ("mass_g", "dims") if new["mode"] == "quick" else WHOLE:
            out += apart(f"{cid} {k}", a[k], b[k])
            if isinstance(a[k], str) and a[k] != b[k]:
                out.append(f"{cid}: {k} is {a[k]} and was {b[k]}")
    if new["mode"] == "full" and new["ranking"] != old["ranking"]:
        out.append("The ranking changed")
    return out, count


def main(argv):
    mode = argv[0] if argv else "quick"
    if mode not in ("quick", "full", "challenge", "compare") or len(argv) != (2 if mode == "compare" else min(1, len(argv))):
        raise SystemExit(__doc__)
    if mode == "compare":
        new = json.loads(Path(argv[1]).read_text(encoding="utf-8"))
    else:
        import kibi
        new = json.loads(json.dumps(kibi.judge.plain(kibi.challenge(OUT/mode) if mode == "challenge" else kibi.full(OUT/mode, mode == "quick"))))
    old = json.loads((PUBLISHED/("challenge.json" if new["mode"] == "challenge" else "record.json")).read_text(encoding="utf-8"))
    out, count = compare(new, old)
    print(f"\nCompared {count} trials of {len(new['candidates'])} bodies with the published record.")
    if not count:
        raise SystemExit("Nothing was compared, so nothing is confirmed.")
    if out:
        print(f"{len(out)} differences:", *out[:60], sep="\n- ")
        raise SystemExit(1)
    print(f"Every verdict is the same, and every number agrees within {SHARE:.0%}.")


if __name__ == "__main__":
    main(sys.argv[1:])
