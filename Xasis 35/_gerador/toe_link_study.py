r"""
The rear toe link on Xasis 35, by the method of the earlier stages.

The 2027 design declares the rear toe link in ``scripts/geometry_summary.py``
(REAR_TOE_LINK_INBOARD / _OUTBOARD; docs/GEOMETRY_AUDIT_2026-09-01_rev5.md section 4 and
docs/GEOMETRY_AUDIT_2026-09-02_rev6.md section 2):

* INBOARD (chassis): shares the lower wishbone's rear bracket -- same X and Y as LCA_IN_REAR,
  above it. Its Z is the bump-steer knob: the zero of the linear bump-steer rate
  (``toe_link_z_for_zero_bump_steer``, bracket 140-200 mm); X barely matters. 2027: null at
  169.065 mm, built at the round 169.
* OUTBOARD (upright): a feature of the rear upright's steering arm, 54.6 mm behind the axle
  line, left unchanged by every revision.

Here the outboard point is carried over RIGIDLY from the 2027 rear upright to the PDF's rear
upright: it is expressed in the 2027 upright's own frame (lower ball joint; kingpin axis;
wheel centre) and rebuilt in the PDF upright's frame. The inboard point goes on the PDF's
LCA_IN_REAR in X and Y, and its Z is solved for zero linear bump steer exactly as in 2027.

Geometry (2026-12-20): ``x35geo`` -- the hardpoints from CAD (inboard pivots on the chassis
nodes, so the inboard toe-link point sits on the chassis LCA rear node), ISO 8855, ground at z = 0
with the 252.6 mm loaded radius. Solver: VD Studio's engine
(DWSolver). Writes ``..\DIRECAO\toe_link.json`` in the chassis frame and prints the checks.

Usage:  python toe_link_study.py
"""
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import x35geo  # noqa: E402

from apps.vdstudio.engine import geometry as G  # noqa: E402
from apps.vdstudio.engine import kpis as K  # noqa: E402
from apps.vdstudio.engine.project import load_project  # noqa: E402

PROJECT = x35geo.PROJECT
TEAM_2027 = REPO / "projects" / "FSAE_2027.vdproj.json"
OUT = REPO / "Xasis 35" / "DIRECAO" / "toe_link.json"
Z_BRACKET = (140.0, 200.0)          # geometry_summary.toe_link_z_for_zero_bump_steer
GROUPS = ["bump_steer", "rod_end"]


def frame(lbj, ubj, wc):
    """Upright frame: origin LBJ, e1 kingpin, e2 toward the wheel centre (normal to e1)."""
    e1 = (ubj - lbj) / np.linalg.norm(ubj - lbj)
    v = (wc - lbj) - ((wc - lbj) @ e1) * e1
    e2 = v / np.linalg.norm(v)
    return np.array([e1, e2, np.cross(e1, e2)])


def pts(project, cid):
    P = project.hardpoints.points[cid]
    return {k: np.array(v, float) for k, v in P.items()}


def with_rear(base, tli, tlo):
    p = copy.deepcopy(base)
    for cid, sy in (("RL", 1.0), ("RR", -1.0)):
        p.hardpoints.points[cid]["TIE_ROD_IN"] = (float(tli[0]), sy * float(tli[1]), float(tli[2]))
        p.hardpoints.points[cid]["TIE_ROD_OUT"] = (float(tlo[0]), sy * float(tlo[1]), float(tlo[2]))
    return p


def rear_kpis(project):
    ks = K.compute_all(G.resolve(project), groups=GROUPS)
    return {k.key: {"label": k.label, "value": k.value, "unit": k.unit, "band": k.band}
            for k in ks.items.values() if k.key.startswith("rear.") and not k.key.endswith("_R")
            and any(w in k.key for w in ("bump", "toe", "rod_end", "tie_rod"))}


def seg_dist(p, q, a, b, n=400):
    """Closest distance between segments pq and ab (sampled + refined)."""
    t = np.linspace(0, 1, n)
    P = p + np.outer(t, q - p)
    best = 1e9
    for x in P:
        ab = b - a
        s = np.clip((x - a) @ ab / (ab @ ab), 0, 1)
        best = min(best, float(np.linalg.norm(x - (a + s * ab))))
    return best


def main():
    # 0. the toolchain reproduces the 2027 rear result
    team = load_project(TEAM_2027)
    k27 = rear_kpis(team)
    print("2027 team project, rear: linear", round(k27["rear.bump_steer"]["value"], 6),
          "deg/mm, peak", round(k27["rear.bump_steer_peak"]["value"], 4), "deg")

    g27 = G.resolve(team)
    q = {n: np.array(g27.vehicle_data and team.hardpoints.points["RL"][n], float)
         for n in ("LCA_OUT", "UCA_OUT", "WHEEL_CENTER", "TIE_ROD_OUT", "LCA_IN_REAR", "TIE_ROD_IN")}
    F27 = frame(q["LCA_OUT"], q["UCA_OUT"], q["WHEEL_CENTER"])
    local = F27 @ (q["TIE_ROD_OUT"] - q["LCA_OUT"])

    # 1. the new geometry
    base = load_project(PROJECT)
    n = pts(base, "RL")
    Fn = frame(n["LCA_OUT"], n["UCA_OUT"], n["WHEEL_CENTER"])
    tlo = n["LCA_OUT"] + Fn.T @ local
    x_in, y_in = n["LCA_IN_REAR"][0], n["LCA_IN_REAR"][1]

    def lin(z):
        v = K.compute_dynamic(G.resolve(with_rear(base, (x_in, y_in, z), tlo)),
                              groups=["bump_steer"]).value("rear.bump_steer")
        if math.isnan(v):
            raise ValueError("rear bump steer failed")
        return v

    lo, hi = Z_BRACKET
    z_null = brentq(lin, lo, hi, xtol=1e-6) if lin(lo) * lin(hi) < 0 else float("nan")
    z_built = float(round(z_null)) if math.isfinite(z_null) else float("nan")
    tli = np.array([x_in, y_in, z_built])
    k = rear_kpis(with_rear(base, tli, tlo))

    # checks the 2027 audits made
    lca_rear_leg = (n["LCA_IN_REAR"], n["LCA_OUT"])
    res = {
        "method": "2027 (geometry_summary REAR_TOE_LINK_*): inboard on the LCA rear bracket, Z for "
                  "zero linear bump steer, rounded to the mm; outboard = the 2027 rear upright's "
                  "steering-arm point carried rigidly onto the PDF upright",
        "outboard_in_upright_frame_mm": local.round(4).tolist(),
        "z_null_mm": round(z_null, 4), "z_built_mm": z_built,
        "iso_left": {"inboard": tli.round(4).tolist(), "outboard": tlo.round(4).tolist()},
        "link_length_mm": round(float(np.linalg.norm(tlo - tli)), 2),
        "plan_view_sweep_deg": round(math.degrees(math.atan2(abs(tlo[0] - tli[0]), abs(tlo[1] - tli[1]))), 2),
        "outboard_behind_axle_mm": round(float(n["WHEEL_CENTER"][0] - tlo[0]), 2),
        "inboard_above_lca_rear_mm": round(z_built - float(n["LCA_IN_REAR"][2]), 2),
        "clearance_to_lca_rear_leg_centreline_mm": round(seg_dist(tli, tlo, *lca_rear_leg), 2),
        "kpis": k,
        "reference_2027": {"inboard": q["TIE_ROD_IN"].tolist(), "outboard": q["TIE_ROD_OUT"].tolist(),
                           "link_length_mm": round(float(np.linalg.norm(q["TIE_ROD_OUT"] - q["TIE_ROD_IN"])), 2),
                           "bump_steer_linear": k27["rear.bump_steer"]["value"],
                           "bump_steer_peak": k27["rear.bump_steer_peak"]["value"]},
    }

    # chassis frame for the CAD
    def ch(p, sy=1.0):
        q = x35geo.iso_to_ch(np.asarray(p, float) * np.array([1.0, sy, 1.0]))
        return [round(float(v), 4) for v in q]

    e1 = Fn[0]
    base_pt = n["LCA_OUT"] + ((tlo - n["LCA_OUT"]) @ e1) * e1   # arm root: on the kingpin, level with the point
    res["chassis"] = {"tli": {"RL": ch(tli), "RR": ch(tli, -1)}, "tlo": {"RL": ch(tlo), "RR": ch(tlo, -1)},
                      "arm_base": {"RL": ch(base_pt), "RR": ch(base_pt, -1)}}
    OUT.write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8", newline="\n")
    print(json.dumps({k: v for k, v in res.items() if k not in ("kpis", "chassis")}, indent=1))
    for key, v in k.items():
        print(f"  {v['label'][:55]:55s} {v['value']:10.5g} {v['unit']:7s} band {v['band']}")
    print("wrote", OUT)


if __name__ == "__main__":
    main()
