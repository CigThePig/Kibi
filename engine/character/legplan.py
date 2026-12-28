"""Lengths of the legs that cranks and rods move, and the rods themselves in the terms of engine/whole-body/rods.py. No CAD here, so the simulator, the sizing and the
command layer read the same numbers as the drawing in rodleg.py. All of them come from design/legs/legs.json. x is outward, y forward and z up.
"""
import json
import math
from pathlib import Path
import sys

import numpy as np

WHOLE = Path(__file__).resolve().parents[1]/"whole-body"
if str(WHOLE) not in sys.path:
    sys.path.append(str(WHOLE))
from rods import Rod                                            # noqa: E402

FILE = Path(__file__).resolve().parents[2]/"design"/"legs"/"legs.json"
D = json.loads(FILE.read_text(encoding="utf-8"))
JOINTS = ("hip_roll", "hip_pitch", "knee", "ankle_pitch")       # those with a rod
CARRIER = dict(hip_roll="torso", hip_pitch="thigh", knee="shin", ankle_pitch="shin")         # the link that carries the servo, its crank and one end of its rod
c, s = (lambda a: math.cos(math.radians(a))), (lambda a: math.sin(math.radians(a)))


class Plan:
    """Lengths that more than one part has to agree on."""

    def __init__(self, d=D):
        self.d, p, j = d, d["place"], d["joint"]
        self.hip_pitch, self.drop, self.ankle_pitch, self.ankle_roll = p["hip_pitch"], p["drop"], p["ankle_pitch"], p["ankle_roll"]
        self.hip_roll = self.hip_pitch+self.drop
        self.ankle_drop = self.ankle_pitch-self.ankle_roll
        self.half = (self.hip_pitch-self.ankle_pitch)/2/c(p["rest_bend_deg"])
        self.tongue, self.neck, self.round = j["tongue"], j["neck"], j["round"]
        self.cheek = self.tongue+j["gap"], self.tongue+j["gap"]+j["cheek"]          # inner and outer face of a cheek
        self.lip = j["lip"]
        self.servo_roll = d["hip_roll"]["axis"]
        bend = p["rest_bend_deg"]
        self.standing = dict(hip_roll=0., hip_pitch=bend, knee=-2*bend, ankle_pitch=bend)

    def rods(self, side="right"):
        """What the simulator and the controller need to know about every rod of one leg, by the joint it is listed with."""
        m = 1. if side == "right" else -1.
        d, h, out = self.d, self.half, {}
        R, P, K, A = (d[n] for n in JOINTS)
        out["hip_roll"] = dict(centre=[R["axis"][0], R["ball_y"], R["axis"][1]], axis=[0, -1, 0], zero=[-c(R["start"]), 0, s(R["start"])], radius=R["radius"],
                               ball=[-R["lever"]*c(R["lever_deg"]), R["ball_y"], R["lever"]*s(R["lever_deg"])], chain=[["hip_roll", 1, [0, 0, 0], [0, 1, 0]]], stud=[0, -1, 0])
        out["hip_pitch"] = dict(centre=[P["lane"], -P["face"]-P["up"], P["height"]], axis=[0, -1, 0], zero=[c(P["start"]), 0, s(P["start"])], radius=P["radius"],
                                ball=[P["ball_x"], -P["lever"]*c(P["lever_deg"]), -P["lever"]*s(P["lever_deg"])], chain=[["hip_pitch", -1, [0, 0, 0], [1, 0, 0]]], stud=[1, 0, 0])
        for n, r, sign, z in (("knee", K, -1, 0.), ("ankle_pitch", A, 1, -h)):
            x = r["side"]*r["ball_x"]
            out[n] = dict(centre=[x, r["lane"], r["height"]], axis=[r["side"], 0, 0], zero=[0, c(r["start"]), s(r["start"])], radius=r["radius"],
                          ball=[x, r["lever"]*c(r["lever_deg"]), r["lever"]*s(r["lever_deg"])], chain=[[n, sign, [0, 0, z], [1, 0, 0]]], stud=[r["side"], 0, 0])
        for n, r in out.items():
            b = d[d[n].get("end", "ball")]
            for k in ("centre", "axis", "zero", "ball", "stud"):
                r[k] = [m*r[k][0], *map(float, r[k][1:])]
            r["chain"] = [[f"{side}_{j}", sign, place, axis] for j, sign, place, axis in r["chain"]]
            r.update(kind="rod", side=m, efficiency=b["efficiency"], host=CARRIER[n] if n == "hip_roll" else f"{side}_{CARRIER[n]}")
            loose = 2*b["play_mm"]+2*d["bearing"]["play_mm"]   # along the rod: both its ends, and the bearings that hold the lever
            r["play_deg"] = math.degrees(loose/(r["radius"]*float(Rod(r).shape(np.radians([self.standing[n]]))["crank_sine"])))
        return {f"{side}_{n}": r for n, r in out.items()}
