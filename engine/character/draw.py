"""Draws one group of parts in a process of its own, and writes it into a folder. Started by body.store() with a job on standard input.

The job holds the inputs of the drawing and the files it is made with. Both are in the name under which body.py keeps the drawing. If the
drawing looks at anything else in this repository, it stops with an error instead of ending up in a body that it was not made for.
"""
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
WATCHED = tuple(str(ROOT/n)+os.sep for n in ("engine", "design", "reference"))


class Inputs(dict):
    """Only what the name of the drawing knows about."""

    def get(self, key, default=None):
        return self[key]

    def __missing__(self, key):
        raise ValueError(f"the drawing asks for {key}, which the name of its saved copy does not mention. Add it to inputs() in layout.py")


def watch():
    """A list that fills up with every file of this repository that Python opens from now on."""
    seen = []

    def note(event, args):
        if event == "open" and isinstance(args[0], (str, bytes, os.PathLike)):
            p = os.path.abspath(os.fsdecode(args[0]))
            if "__pycache__" not in p:
                seen.append(p)
    sys.addaudithook(note)
    return seen


def strangers(opened, files):
    """Files that shaped a drawing and are not on its list: modules that were loaded, and data that was read."""
    loaded = [os.path.abspath(m.__file__) for m in list(sys.modules.values()) if getattr(m, "__file__", None)]
    known = {str(ROOT/f) for f in files}
    used = {p for p in (*opened, *loaded) if p.startswith(WATCHED) and os.path.isfile(p)}         # libraries also look for settings that are not there
    return sorted(str(Path(p).relative_to(ROOT)) for p in used-known)


def main():
    job = json.load(sys.stdin)
    opened = watch()
    import kit                      # noqa: E402  only now, so that what the modules read is seen
    import layout
    import numpy as np
    folder = Path(job["folder"])
    rows, meshes = [], {}
    for i, r in enumerate(layout.draw(Inputs(job["inputs"]), job["group"])):
        meshes[f"p{i}"], meshes[f"f{i}"] = kit.mesh(r.shape)
        r.shape.exportBrep(str(folder/f"{i}.brep"))
        rows.append({k: getattr(r, k) for k in layout.FIELDS})
    odd = strangers(opened, job["files"])
    if odd:
        raise ValueError(f"the drawing uses {', '.join(odd)}, which the name of its saved copy does not mention. See sources() in body.py")
    np.savez(folder/"mesh.npz", **meshes)
    sizes = {f.name: f.stat().st_size for f in sorted(folder.iterdir())}
    (folder/"parts.json").write_text(json.dumps(dict(made_from=job["made_from"], files=sizes, parts=rows)), encoding="utf-8")


if __name__ == "__main__":
    main()
