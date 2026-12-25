"""Optional reference checks. Supply your own original WMV or the inspected Microban URDF."""
import argparse
import csv
import hashlib
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

DATA = Path(__file__).resolve().parents[3]/"reference"/"kibi-25cm"/"whole-body"/"offer"
MICROBAN = "a282e2f176468a12a789561606adca17deff6aea"


def microban(path):
    source = path.read_bytes()
    blob = hashlib.sha1(f"blob {len(source)}\0".encode() + source).hexdigest()
    if blob != MICROBAN:
        raise ValueError(f"Different URDF revision ({blob}). Check before comparing.")
    tree = ET.fromstring(source)
    joints = {j.get("name"): j for j in tree.findall("joint") if j.get("type") == "revolute"}

    def point(key):
        return [float(x)*1000 for x in joints[key].find("origin").get("xyz").split()]

    print("Revolute joints", len(joints))
    print("Model mass (g)", 1000*sum(float(m.get("value")) for m in tree.findall(".//inertial/mass")))
    for name in ("shoulder_pitch", "hip_yaw"):
        left, right = "left_"+name, "right_"+name
        if joints[left].find("parent").get("link") != joints[right].find("parent").get("link"):
            raise ValueError("The two points need a common frame")
        print(name, "span (mm)", math.dist(point(left), point(right)))
    print("Right shoulder roll to elbow (mm)", math.hypot(*point("right_elbow")))


def stage(path):
    with (DATA/"sources.csv").open() as stream:
        expected = next(r["sha256_studied"] for r in csv.DictReader(stream) if r["filename"] == "stage.wmv")
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError("The recording differs from the 2009 clip studied")
    cmd = ["ffmpeg", "-loglevel", "error", "-i", str(path.resolve()), "-an", "-pix_fmt", "rgb24",
           "-fps_mode", "passthrough", "-f", "rawvideo", "-"]
    rows = []
    with subprocess.Popen(cmd, stdout=subprocess.PIPE) as p:
        for i in range(465):
            frame = np.frombuffer(p.stdout.read(640*480*3), np.uint8).reshape(480, 640, 3)
            mask = frame.max(axis=2) < 69
            xs = np.nonzero(mask[:285, 55:505])[1] + 55
            lo, hi = np.percentile(xs, [1, 99])
            rows.append([i, round(i/30, 4), round(hi-lo, 2)])
        if p.stdout.read() or p.wait() != 0:
            raise ValueError("Unexpected clip length or decoder error")
    with Path("stage.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["frame", "s_nominal", "spread_px"])
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("check", choices=("microban", "stage"))
    parser.add_argument("path", type=Path)
    args = parser.parse_args()
    (microban if args.check == "microban" else stage)(args.path)
