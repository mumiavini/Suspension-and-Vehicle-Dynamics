r"""
A new front rocker plate for Xasis 35: the team's pivot and coil-over kept, the plate redrawn,
by the method of the earlier stages (``scripts/rocker_concepts.py``).

The team's rocker (SUSP_DIA ``balancim``) cannot drive its coil-over from the PDF suspension:
a pullrod from the UCA to its rod eye toggles (the rod line passes almost through the pivot)
and turns the wrong way at mid-stroke, and a pushrod from the LCA is nearly horizontal
(MR 0.12-0.19 for a 0.506 target). Kept from the team: the pivot (the tab holes, axis
fore-aft) and the coil-over's chassis end (its support). Redrawn: the plate's two pickups.

Method (``rocker_concepts.make_spec``): a pullrod on the UCA (the rocker swings in the plane of
the upper ball joint), its rod end ``CLEVIS_MM`` below the UCA at a distance s inboard of the
ball joint, in the rocker plane; for a chosen rod arm, the damper arm is solved for the
earlier stages' target MR 0.506 at ride, both arms tangential at ride, the coil-over's line
through the team's chassis end, its ride length set for equal droop / bump margins. Each layout
is then swept over +-``TRAVEL_MM`` and measured against the earlier stages' evaluator limits
(``rocker_concepts.THRESHOLDS``: transmission angles <= 30 deg, rocker rotation <= 35 deg).
Every layout is reported; the table does not pick one.

Frames: ISO 8855 (``x35geo``: the hardpoints from CAD, 2026-12-20); chassis frame for the CAD,
converted by ``x35geo.iso_to_ch`` / ``ch_to_iso``. The pivot and the coil-over's chassis end are
chassis-fixed, so they do not move with the geometry; the UCA (and so the rod mount) does.

The chosen layout (see the README) is written for the CAD by ``--write S ROD_ARM CLOCK``:
``BALANCIM
ocker.json``, both front corners in the chassis frame (the right is the mirror,
x -> -x), with the team's plate thickness, spacing and hole sizes.

Usage:  python rocker_plate_study.py [out.json]
        python rocker_plate_study.py --write 50 75 -10
"""
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
FOLDER = REPO / "Xasis 35"
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import x35geo  # noqa: E402

import rocker_concepts as RC  # noqa: E402
from apps.vdstudio.engine import geometry as G  # noqa: E402
from apps.vdstudio.engine import suspension as S  # noqa: E402
from apps.vdstudio.engine.project import load_project  # noqa: E402
from vdcore.analysis.rocker import rocker_sweep  # noqa: E402

PROJECT = x35geo.PROJECT
TARGET_MR = 0.506
CLEVIS_MM = 25.0
TRAVEL_MM = 36.0
ROD_ARMS = (30.0, 40.0, 50.0, 60.0, 75.0, 90.0, 110.0)
MOUNT_S = (30.0, 50.0, 70.0)
HOLE_A, HOLE_B = (0.0, 0.0), (4.41, -42.33)          # balancim.SLDPRT: damper eye, pivot


def ch_to_iso(p):
    return x35geo.ch_to_iso(p)


def iso_to_ch(p):
    return [round(float(v), 4) for v in x35geo.iso_to_ch(p)]


def team_points():
    pl = json.load(open(FOLDER / "SUSP_DIA" / "placement.json", encoding="utf-8"))
    comps = {c["name"]: c for c in pl["components"]}
    kids = {c["name"]: c for c in pl["check_children"]}

    def world(c, p):
        return np.array(p) @ np.array(c["rotation_rows"]) + np.array(c["translation_mm"])

    plates = [comps["balancim-1"], comps["balancim-2"]]
    B = ch_to_iso(np.mean([world(c, (*HOLE_B, 2.38)) for c in plates], axis=0))
    D = ch_to_iso(world(kids["Amortecedor-2"], (0.0, 220.0, 0.0)))
    return B, D


def project_with_steering():
    p = copy.deepcopy(load_project(PROJECT))
    st = json.load(open(FOLDER / "DIRECAO" / "steering.json", encoding="utf-8"))
    tri, tro = ch_to_iso(st["tri"]["FL"]), ch_to_iso(st["tro"]["FL"])
    for cid, sy in (("FL", 1.0), ("FR", -1.0)):
        p.hardpoints.points[cid]["TIE_ROD_IN"] = (float(tri[0]), sy * float(tri[1]), float(tri[2]))
        p.hardpoints.points[cid]["TIE_ROD_OUT"] = (float(tro[0]), sy * float(tro[1]), float(tro[2]))
    return p


def rod_mount(P, xb, s):
    o, f, r = (np.array(P[k], float) for k in ("UCA_OUT", "UCA_IN_FRONT", "UCA_IN_REAR"))
    n = np.cross(f - o, r - o)
    n /= np.linalg.norm(n)
    if n[2] > 0:
        n = -n                                         # below the UCA
    y = o[1] - s
    z = o[2] - (n[0] * (xb - o[0]) + n[1] * (y - o[1])) / n[2]
    return np.array([xb, y, z]) + CLEVIS_MM * n, o


def evaluate(geo, project, B, D, s, arm, clock=0.0):
    P = project.hardpoints.points["FL"]
    M, ubj = rod_mount(P, float(B[0]), s)
    c = RC.AxleConcept(rod_type="pullrod", mount_body="uca", rod_mount=tuple(M), pivot=tuple(B),
                       damper_toward=tuple(D), rod_arm_mm=arm, target_mr=TARGET_MR,
                       damper_end=tuple(D), damper_clock_deg=clock)
    sp = RC.make_spec(geo, project, "front", c)
    zs = np.linspace(-TRAVEL_MM, TRAVEL_MM, 25)
    sw = rocker_sweep(geo.corner("FL"), S.layout_for(sp, "FL"), zs)
    i0 = int(np.argmin(np.abs(zs)))
    L = sw.damper_length_mm
    d = project.damper
    A, C, Dc = (np.array(getattr(sp, k), float) for k in ("rocker_damper", "rocker_rod", "damper_chassis"))
    mr = sw.motion_ratio
    return {
        "mount_s_mm": s, "rod_arm_mm": arm, "damper_clock_deg": clock,
        "damper_arm_mm": round(float(np.linalg.norm(A - B)), 2),
        "arms_apart_deg": round(math.degrees(math.acos(float(
            np.dot(A - B, C - B) / np.linalg.norm(A - B) / np.linalg.norm(C - B)))), 1),
        "eye_to_eye_on_plate_mm": round(float(np.linalg.norm(A - C)), 2),
        "rod_mm": round(float(np.linalg.norm(M - C)), 2),
        "mr_droop_ride_bump": [round(float(mr[0]), 4), round(float(mr[i0]), 4), round(float(mr[-1]), 4)],
        "mr_change_pct": round(100.0 * (float(mr[-1]) - float(mr[0])) / float(mr[i0]), 1),
        "damper_ride_mm": round(float(L[i0]), 2),
        "droop_margin_mm": round(d.eye_to_eye_extended_mm - float(L.max()), 2),
        "bump_margin_mm": round(float(L.min()) - (d.eye_to_eye_extended_mm - d.stroke_mm), 2),
        "rod_angle_max_deg": round(float(sw.rod_angle_deg.max()), 1),
        "damper_angle_max_deg": round(float(sw.damper_angle_deg.max()), 1),
        "psi_abs_max_deg": round(float(np.abs(sw.psi_deg).max()), 1),
        "rod_per_damper_ride": round(float(sw.rod_per_damper[i0]), 3),
        "damper_end_moved_mm": round(float(np.linalg.norm(Dc - D)), 2),
        "rocker_axis": [round(float(v), 4) for v in sp.rocker_axis],
        "iso": {k: [round(float(v), 4) for v in p] for k, p in
                (("rod_mount", M), ("rocker_pivot", B), ("rocker_rod", C), ("rocker_damper", A),
                 ("damper_chassis", Dc))},
        "chassis": {k: iso_to_ch(p) for k, p in
                    (("rod_mount", M), ("rocker_pivot", B), ("rocker_rod", C), ("rocker_damper", A),
                     ("damper_chassis", Dc))},
    }


def main(out=None):
    project = project_with_steering()
    geo = G.resolve(project)
    B, D = team_points()
    rows = []
    for s in MOUNT_S:
        for arm in ROD_ARMS:
            try:
                r = evaluate(geo, project, B, D, s, arm)
            except (ValueError, RuntimeError) as exc:
                r = {"mount_s_mm": s, "rod_arm_mm": arm, "error": str(exc)[:200]}
            rows.append(r)
            print(json.dumps({k: v for k, v in r.items() if k not in ("iso", "chassis", "rocker_axis")}), flush=True)
    res = {"target_mr": TARGET_MR, "travel_mm": TRAVEL_MM, "clevis_mm": CLEVIS_MM,
           "limits": {"rod_angle_max_deg": 30.0, "damper_angle_max_deg": 30.0, "psi_abs_max_deg": 35.0},
           "team_pivot_iso": B.round(4).tolist(), "team_damper_end_iso": D.round(4).tolist(), "rows": rows}
    if out:
        json.dump(res, open(out, "w", encoding="utf-8", newline="\n"), indent=1)
    return res


# the team's plates (balancim.SLDPRT, placed): 4.76 mm thick, mid-planes at chassis y
PLATE_T_MM = 4.76
PLATE_MID_Y = (-94.70, -124.94)
HOLES_MM = {"pivot": 6.0, "rod": 6.0, "damper": 8.0}     # the team's plate holes


def write(s, arm, clock):
    project = project_with_steering()
    geo = G.resolve(project)
    B, D = team_points()
    r = evaluate(geo, project, B, D, s, arm, clock)
    left = r["chassis"]
    right = {k: [-v[0], v[1], v[2]] for k, v in left.items()}
    out = {"source": f"rocker_plate_study.py --write {s:g} {arm:g} {clock:g} (earlier stages' make_spec; "
                     "team pivot and coil-over line kept)",
           "frame": "Xasis 35 chassis frame, mm",
           "layout": {k: v for k, v in r.items() if k not in ("iso", "chassis")},
           "corners": {"FL": left, "FR": right},
           "plate_t_mm": PLATE_T_MM, "plate_mid_y": list(PLATE_MID_Y), "holes_mm": HOLES_MM,
           "outline_r_mm": 10.0, "rod_od_mm": 16.0,
           "coilover_mm": {"body_od": 55.0, "body_len": 110.0, "shaft_od": 14.0},
           "placeholders": "outline radius, rod OD and the coil-over body / shaft are display "
                           "placeholders; plate thickness, spacing and hole sizes are the team's"}
    path = FOLDER / "BALANCIM" / "rocker.json"
    path.parent.mkdir(exist_ok=True)
    json.dump(out, open(path, "w", encoding="utf-8", newline="\n"), indent=1)
    print(json.dumps(out["layout"], indent=1))
    return out


if __name__ == "__main__":
    if sys.argv[1:2] == ["--write"]:
        write(*(float(v) for v in sys.argv[2:5]))
    else:
        main(sys.argv[1] if len(sys.argv) > 1 else None)
