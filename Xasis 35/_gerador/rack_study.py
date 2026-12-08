r"""
Where the front rack can go on Xasis 35, by the method of the earlier stages.

The earlier stages (``steering_geometry.py``, the 2027 team project) fix the steering like this:

* tie-rod outer point (TRO): ``tro_height_along_kingpin_mm`` up the kingpin from the lower
  ball joint, then ``steer_arm_length_mm`` forward at ``steer_arm_angle_deg``
  (``steering_geometry._tro_from_arm_params``; reproduced here to 0.000000 mm on the 2027
  project);
* rack lateral and horizontal at ``rack_x_mm`` (rearward of the front axle) and
  ``rack_z_mm`` (above the ground), inside the packaging windows ``rack_x_window_mm`` /
  ``rack_z_window_mm``;
* tie-rod inner point (TRI) at (rack_x, +-half length, rack_z), with a free half length
  solved for zero linear bump steer (``steering_geometry.y_tri_for_zero_bump_steer``), and the
  arm angle solved for the Ackermann target (``arm_angle_for_ackermann_target``).

Two things are new on Xasis 35. The team's rack, ``Cremalheira.SLDPRT``, fixes the inner
points: its eyes are at +-120.5 mm from the rack centre (``RACK_EYE_MM``), so the half length
is no longer free and zero bump steer has to come from the rack HEIGHT instead (solved here).
And the 2027 rack station (30 mm behind the axle) now falls inside the team's front damper set
(``SUSP_DIA``), so the rack moves fore-aft to the first clear station ahead of or behind it.
Both stations are reported, with the 2027 arm angle and, where one exists, the arm angle that
reaches the Ackermann target. The script does not pick one.

Geometry: ``projects/FSAE_2027_pdf_report_points.vdproj.json`` (the PDF's points in ISO 8855:
x = -Y_pdf - 120.4, y = X_pdf, z = Z_pdf + 75, so the front axle is at x = 0.6 and the
ground at z = 0). The solver is VD Studio's engine (DWSolver).

Usage:  python rack_study.py [out.json]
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

from apps.vdstudio.engine import geometry as G  # noqa: E402
from apps.vdstudio.engine import kpis as K  # noqa: E402
from apps.vdstudio.engine.project import load_project  # noqa: E402

PROJECT = REPO / "projects" / "FSAE_2027_pdf_report_points.vdproj.json"
# the damper set (SUSP_DIA: coil-overs, support, rockers) in ISO x, from its CAD boxes in the
# chassis frame (y -143.9 .. -77.2  ->  x = -y - 120.4); heights z 79.4 .. 213.1 cover rack_z
DAMPER_X = (-43.4, 23.5)
CLEAR_MM = 25.0  # rack axis to the damper-set box: bar radius 8.5 + a housing allowance


def tro_rule(lbj, ubj, s, angle_deg):
    k = (ubj - lbj) / np.linalg.norm(ubj - lbj)
    f = np.array([1.0, 0.0, 0.0])
    f = f - (f @ k) * k
    f /= np.linalg.norm(f)
    inb = -np.cross(k, f)                       # left corner: k x forward points outboard
    inb /= np.linalg.norm(inb)
    t = math.radians(angle_deg)
    return lbj + s.tro_height_along_kingpin_mm * k + s.steer_arm_length_mm * (
        math.cos(t) * f + math.sin(t) * inb)


def with_steering(base, tri, tro):
    p = copy.deepcopy(base)
    pts = p.hardpoints.points
    for cid, sy in (("FL", 1.0), ("FR", -1.0)):
        pts[cid]["TIE_ROD_IN"] = (float(tri[0]), sy * float(tri[1]), float(tri[2]))
        pts[cid]["TIE_ROD_OUT"] = (float(tro[0]), sy * float(tro[1]), float(tro[2]))
    return p


def kpi(project, groups, key):
    ks = K.compute_dynamic(G.resolve(project), groups=groups)
    v = ks.value(key)                             # nan when the KPI failed
    return None if math.isnan(v) else v


KEEP = ("bump", "acker", "tie_rod", "rod_end", "ratio", "steer", "trail", "scrub", "effort")


RACK_EYE_MM = 120.5  # Cremalheira.SLDPRT: eye-hole centres at z = +-120.5 mm on its axis


def main(out=None):
    base = load_project(PROJECT)
    s = base.steering
    P = base.hardpoints.points["FL"]
    lbj, ubj = np.array(P["LCA_OUT"], float), np.array(P["UCA_OUT"], float)
    half = RACK_EYE_MM
    target = s.target_ackermann_pct
    stations = {"ahead": -(DAMPER_X[1] + CLEAR_MM), "behind": -(DAMPER_X[0] - CLEAR_MM)}
    res = {"rack_eye_half_mm": half, "target_ackermann_pct": target, "steering_2027": {
        "tro_height_along_kingpin_mm": s.tro_height_along_kingpin_mm,
        "steer_arm_length_mm": s.steer_arm_length_mm, "steer_arm_angle_deg": s.steer_arm_angle_deg,
        "rack_x_mm": s.rack_x_mm, "rack_z_mm": s.rack_z_mm},
        "windows": {"rack_x": list(s.limits.rack_x_window_mm), "rack_z": list(s.limits.rack_z_window_mm)},
        "candidates": {}}

    def z_for_zero_bump(x_iso, tro):
        def bs(z):
            v = kpi(with_steering(base, (x_iso, half, z), tro), ["bump_steer"], "front.bump_steer")
            if v is None:
                raise ValueError("bump steer failed")
            return v
        return brentq(bs, 40.0, 260.0, xtol=0.05)

    def acker(x_iso, angle):
        tro = tro_rule(lbj, ubj, s, angle)
        z = z_for_zero_bump(x_iso, tro)
        v = kpi(with_steering(base, (x_iso, half, z), tro), ["ackermann"], "steering.ackermann")
        return v

    for name, rack_x in stations.items():
        x_iso = 0.6 - rack_x                      # rack_x is rearward of the axle (x = 0.6)
        grid = {}
        for a in (-30.0, -20.0, -12.0, 0.0, 10.0, 20.0):
            try:
                grid[a] = acker(x_iso, a)
            except ValueError:
                grid[a] = None
        print(name, "Ackermann vs arm angle:", {k: (None if v is None else round(v, 1)) for k, v in grid.items()}, flush=True)
        pts = [(a, v) for a, v in grid.items() if v is not None]
        br = [(a0, a1) for (a0, v0), (a1, v1) in zip(pts, pts[1:]) if (v0 - target) * (v1 - target) < 0]
        angles = {"2027_angle": s.steer_arm_angle_deg}
        if br:
            angles["angle_for_ackermann"] = brentq(lambda a: acker(x_iso, a) - target, *br[0], xtol=0.01)
        for how, angle in angles.items():
            tro = tro_rule(lbj, ubj, s, angle)
            try:
                z = z_for_zero_bump(x_iso, tro)
            except ValueError as exc:
                res["candidates"][f"{name}/{how}"] = {"rack_x_mm": rack_x, "error": str(exc)}
                continue
            p = with_steering(base, (x_iso, half, z), tro)
            ks = K.compute_all(G.resolve(p), groups=["bump_steer", "steer", "ackermann", "rod_end"])
            keep = {k.key: {"label": k.label, "value": k.value, "unit": k.unit, "band": k.band}
                    for k in ks.items.values()
                    if k.key.startswith(("front.", "steering.")) and not k.key.endswith("_R")
                    and any(w in k.key for w in KEEP)}
            tri = (x_iso, half, z)
            res["candidates"][f"{name}/{how}"] = {
                "rack_x_mm": rack_x, "rack_z_mm": round(z, 3), "steer_arm_angle_deg": round(angle, 3),
                "tri_iso": [round(v, 4) for v in tri], "tro_iso": [round(float(v), 4) for v in tro],
                "tie_rod_mm": round(float(np.linalg.norm(np.array(tri) - tro)), 2),
                "ackermann_grid": grid, "kpis": keep}
            print(f"{name}/{how}: angle {angle:.2f}, rack z {z:.1f}, tie rod "
                  f"{res['candidates'][f'{name}/{how}']['tie_rod_mm']}", flush=True)
    if out:
        json.dump(res, open(out, "w", encoding="utf-8", newline="\n"), indent=1, ensure_ascii=False)
    return res


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
