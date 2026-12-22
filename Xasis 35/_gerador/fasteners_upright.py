r"""
The uprights' caliper bolts and bearing retention, by hand calculation on the study's loads
(``TO\to_setup.json``). Loads x the 1.5 safety factor against the resistances of EN 1993-1-8.

- M6 caliper bolts, thread in the shear plane, screwed into the 10 mm plate (AISI 1020).
- 3208 bearing: a shoulder stops it inboard; outboard a retaining compound has to hold it.

Usage:  python fasteners_upright.py
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import upright_weldment as U  # noqa: E402

SETUP = json.load(open(os.path.join(U.FOLDER, "TO", "to_setup.json"), encoding="utf-8"))
AS = 20.1                                       # M6 stress area, mm2
GRADES = {"8.8": (800.0, 0.6), "10.9": (1000.0, 0.5), "12.9": (1200.0, 0.5)}    # fub, shear factor
GM = 1.25
MU = 0.15                                       # dry steel on steel / aluminium, low side (estimate)
SHEAR_641 = 6.5                                 # Loctite 641, least shear strength, N/mm2 (Henkel data sheet)


def thread_area(le: float) -> float:
    """Shear area of an M6 internal thread over the engaged length le (6H/6g limits)."""
    d_min, d2_max, p = 5.794, 5.5, 1.0
    return math.pi * le / p * d_min * (p / 2 + 0.57735 * (d_min - d2_max))


def check(cid: str) -> dict:
    d, F, sf = U.definition(cid), U.Frame(cid), SETUP["safety_factor"]
    mat = SETUP["materials"][SETUP["material"]]
    worst = {"shear_N": 0.0, "axial_N": 0.0, "use": 0.0}
    out_push = 0.0
    for k, c in SETUP["corners"][cid]["cases"].items():
        a = c["applied_unfactored"]
        for b in ("caliper_bolt_1", "caliper_bolt_2"):
            f = F.vec(a[b]["force_N"])
            v, t = float(np.hypot(f[1], f[2])), abs(float(f[0]))
            fub, av = GRADES["8.8"]
            use = sf * v / (av * fub * AS / GM) + sf * t / (1.4 * 0.9 * fub * AS / GM)
            if use > worst["use"]:
                worst = {"case": k, "bolt": b, "shear_N": v, "axial_N": t, "use": use}
        out_push = max(out_push, float(F.vec(a["bearing_seat"]["force_N"])[0]))
    v, t = worst["shear_N"], worst["axial_N"]
    le = d["lug_s"][1] - d["lug_s"][0]
    strip = thread_area(le) * 0.577 * mat["Sy_MPa"]
    res = {"bolt": {"case": worst["case"], "shear_N": round(v), "axial_N": round(t), "grades": {}}, "thread_yield_N": round(strip)}
    for g, (fub, av) in GRADES.items():
        pre = 0.7 * fub * AS
        res["bolt"]["grades"][g] = {
            "use": round(sf * v / (av * fub * AS / GM) + sf * t / (1.4 * 0.9 * fub * AS / GM), 2),
            "full_preload_N": round(pre), "thread_use_at_full_preload": round((pre + sf * t) / strip, 2),
            "held_by_friction_N": round(MU * pre)}
    seat = d["ring"]["seat"]
    area = math.pi * 2 * d["ring"]["bore"] * (min(seat[1], d["ring"]["s"][1]) - seat[0])
    res["bearing"] = {"push_outboard_N": round(sf * out_push), "compound_holds_N": round(area * SHEAR_641),
                      "margin": round(area * SHEAR_641 / max(sf * out_push, 1.0))}
    return res


if __name__ == "__main__":
    out = {c: check(c) for c in ("FL", "RL")}
    json.dump(out, open(os.path.join(U.FOLDER, "TO", "run", "fasteners.json"), "w"), indent=1)
    print(json.dumps(out, indent=1))
