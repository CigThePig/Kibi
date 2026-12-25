"""Read the two reviewed upstream Mango modules from a trusted external checkout."""
import hashlib
import sys

# Mango revision 46da2b5dad82918612321c8335a8a0e42a31316b. Load only the two reviewed files.
SOURCES = {
    "plan": "8add4843821ea7d0d61050b34091faca14c1c00d8aa12b3dcb7132a9b0d7bb36",
    "simulate": "d9c30262404be12c930d0a365260350474f4084515c011970690f99cac473dbe",
}


def engine(root):
    scripts = root.resolve() / ".agents/skills/mango/scripts"
    for name, digest in SOURCES.items():
        data = (scripts / (name + ".py")).read_bytes().replace(b"\r\n", b"\n")
        if hashlib.sha256(data).hexdigest() != digest or name in sys.modules:
            raise ValueError(f"Expected a fresh process and pinned Mango {name}.py")
    sys.path.insert(0, str(scripts))
    import simulate
    return simulate
