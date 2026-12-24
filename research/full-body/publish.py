"""Copy the evidence worth keeping in the repository out of a finished full run, and seal it.

    python publish.py RUN_FOLDER

The run folder needs a full run, the challenge, the workshop files, the page, the video with its greeting.gif, and preview.png.
"""
import json
from pathlib import Path
import shutil
import sys
import zipfile

import summary

HERE = Path(__file__).resolve().parent
FILES = ["record.json", "challenge.json", "summary.md", "screen.json", "swaps.json", "step.json", "first-test-decision.json", "preview.png", "greeting.gif", "Kibi-Full-Body.html", "Kibi-Full-Body.mp4"]
WORKSHOP = ["prices.csv", "parts-L2-SC09.csv", "parts-L10-SC09.csv", "sections.svg", "first-test.json", "first-test.svg", "first-experiment.csv", "assembly.md", "workshop.json"]


def main(run):
    run, out = Path(run), HERE/"results"
    record = json.loads((run/"record.json").read_text(encoding="utf-8"))
    late = json.loads((run/"challenge.json").read_text(encoding="utf-8"))
    step = json.loads((run/"step.json").read_text(encoding="utf-8"))
    if "+changes" in record["revision"]+late["revision"]+step["revision"] or record["sources"] != late["sources"] or record["upper_sources"] != late["upper_sources"]:
        raise SystemExit("The run and the challenge have to come from committed code with the same frozen files")
    if not json.loads((run/"workshop"/"workshop.json").read_text(encoding="utf-8"))["ok"]:
        raise SystemExit("The workshop files failed their own checks")
    summary.write(run)
    out.mkdir(exist_ok=True)
    for n in FILES:
        shutil.copyfile(run/n, out/n)
    for n in WORKSHOP:
        shutil.copyfile(run/"workshop"/n, out/n)
    with zipfile.ZipFile(out/"first-test-stl.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for folder in ("print-L2-SC09", "print-fixtures"):
            for p in sorted((run/"workshop"/folder).glob("*.stl")):
                z.writestr(zipfile.ZipInfo(f"{folder}/{p.name}", (2026, 1, 1, 0, 0, 0)), p.read_bytes(), zipfile.ZIP_DEFLATED)
    summary.seal(out)


if __name__ == "__main__":
    main(sys.argv[1])
