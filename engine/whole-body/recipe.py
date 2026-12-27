"""What a saved result was made with. A cache may hand out an old result only if every one of these is the same.

Files are followed from import to import, so a new module or a new helper cannot be forgotten in a hand-written list.
"""
import ast
import hashlib
from importlib.metadata import version
from pathlib import Path
import sys

ENGINE = Path(__file__).resolve().parents[1]
ROOT = ENGINE.parent
_texts, _tools = {}, {}


def imported(text):
    """Names of all modules that a source text imports, wherever in it."""
    if text not in _texts:
        nodes = list(ast.walk(ast.parse(text)))
        _texts[text] = sorted({a.name for n in nodes if isinstance(n, ast.Import) for a in n.names}|{n.module for n in nodes if isinstance(n, ast.ImportFrom)})
    return _texts[text]


def sources(*starts, folders):
    """Every file of this repository behind the given ones: what they import, what that imports and so on, looked up in folders in this order."""
    todo, found = list(starts), set()
    while todo:
        f = todo.pop()
        if f not in found:
            found.add(f)
            for name in imported(f.read_text(encoding="utf-8")):
                todo += [p for p in (folder/f"{name}.py" for folder in folders) if p.exists()][:1]
    return sorted(f.relative_to(ROOT).as_posix() for f in found)


def digests(files):
    """{file: hash of its content}, for paths as sources() gives them."""
    return {f: hashlib.sha256((ROOT/f).read_bytes().replace(b"\r\n", b"\n")).hexdigest() for f in files}


def tools():
    """Versions of what turns numbers into solids, meshes and weights. Another version can round or split a surface in another way."""
    if not _tools:
        _tools.update({n: version(n) for n in ("cadquery", "cadquery-ocp", "numpy", "scipy")}, python="{}.{}".format(*sys.version_info))
    return dict(_tools)
