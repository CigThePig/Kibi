"""Every regression test of the engine, spread over the processor cores.

    python engine/tests.py                      all of them, about 5 minutes on four cores, 10 the first time
    python engine/tests.py sizing whole-body    only these folders, or part of a name such as test_blocks or Gaps

Each test class runs in a process of its own. A class that does not run counts as a failure.
"""
import ast
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

ENGINE = Path(__file__).resolve().parent
TIMES = ENGINE.parent/"runs"/"cache"/"test-times.json"          # so that the slowest start first next time


def classes(words=()):
    """(folder, module, class, number of tests) read from the files, without importing them."""
    out = []
    for path in sorted(ENGINE.glob("*/test_*.py")):
        for node in ast.parse(path.read_text(encoding="utf-8")).body:
            if isinstance(node, ast.ClassDef):
                count = sum(isinstance(f, ast.FunctionDef) and f.name.startswith("test") for f in node.body)
                name = f"{path.parent.name}/{path.stem}.{node.name}"
                if count and (not words or any(w in name for w in words)):
                    out.append((path.parent, path.stem, node.name, count))
    return out


def draw_once():
    """Nearly every group of the character needs its standard parts. Without this, each would draw them for itself at the same time. If it fails, the tests say why."""
    script = "import body, mass; robot = body.build(['character']); body.solids(robot); mass.table(robot)"
    subprocess.run([sys.executable, "-c", script], cwd=ENGINE/"character", capture_output=True)


def one(job):
    folder, module, name, count = job
    began = time.time()
    r = subprocess.run([sys.executable, "-m", "unittest", f"{module}.{name}"], cwd=folder, capture_output=True, text=True, encoding="utf-8", errors="replace")
    ran = re.search(r"^Ran (\d+) test", r.stderr, re.M)
    skipped = re.search(r"skipped=(\d+)", r.stderr)
    ran = int(ran.group(1)) if ran else 0
    return dict(name=f"{folder.name}/{module}.{name}", ok=r.returncode == 0 and ran == count, ran=ran, count=count, skipped=int(skipped.group(1)) if skipped else 0, seconds=time.time()-began, text=r.stdout[-3000:]+r.stderr)


def main(words):
    jobs = classes(words)
    if not jobs:
        raise SystemExit(f"No test matches {' '.join(words)}")
    try:
        known = json.loads(TIMES.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        known = {}
    key = lambda j: f"{j[0].name}/{j[1]}.{j[2]}"
    jobs.sort(key=lambda j: -known.get(key(j), 1e6))
    began, rows = time.time(), []
    if any(j[0].name == "character" for j in jobs):
        draw_once()
    with ThreadPoolExecutor(min(4, os.cpu_count() or 1)) as crew:
        for r in crew.map(one, jobs):
            rows.append(r)
            print(f"{'ok  ' if r['ok'] else 'FAIL'} {r['ran']:3} of {r['count']:3}  {r['seconds']:5.0f} s  {r['name']}"+(f", {r['skipped']} skipped" if r["skipped"] else ""), flush=True)
    for r in rows:
        if not r["ok"]:
            print(f"\n--- {r['name']}\n{r['text']}")
    TIMES.parent.mkdir(parents=True, exist_ok=True)
    TIMES.write_text(json.dumps({**known, **{r["name"]: round(r["seconds"], 1) for r in rows}}, indent=1)+"\n", encoding="utf-8")
    bad = [r["name"] for r in rows if not r["ok"]]
    print(f"\n{sum(r['ran'] for r in rows)} tests, {sum(r['skipped'] for r in rows)} skipped, {len(bad)} of {len(rows)} groups failed, {time.time()-began:.0f} s")
    raise SystemExit(bool(bad))


if __name__ == "__main__":
    main(sys.argv[1:])
