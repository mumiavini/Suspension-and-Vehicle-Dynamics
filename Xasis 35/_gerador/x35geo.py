r"""
The Xasis 35 suspension geometry, in one place: the hardpoints from CAD, the frames, the tyre
and the static camber. Every Xasis 35 study and builder reads its geometry from here.

Sources (designer's rule, 2026-12-20: "everything from CAD"):

* **Inboard wishbone pivots:** the chassis CAD's pickup nodes (``Xasis 35.SLDPRT``, sketches PSD
  and PST, from ``projects/cad/Xasis 35_survey.json``), the node nearest each of the PDF's pivots
  as placed by the team.
* **Ball joints and wheel centres:** the PDF's points (``pdf_points.json``) as the team placed them
  in their assembly ``Mont_SuspDia.SLDASM`` (sketch ``sketch susp``):
  (x, y, z)_chassis = (-x, y + 9.1935, -z + 1.1976)_PDF.
* **Loaded radius 252.6 mm** (the tyre CAD's radius) and **static camber -1.5 deg** built into the
  upright, front and rear (designer's choices). Track at the contact patches; negative camber
  moves the patch outboard by R tan(1.5 deg).
* Tie rods, toe links, rockers: not in the CAD; the studies (rack_study, toe_link_study,
  rocker_plate_study) solve them.

Frames: the chassis CAD frame (X+ right, Y+ rearward, Z+ down, mm) for the CAD; ISO 8855 for the
engine (VD Studio, DWSolver): x_iso = -y_ch - X0, y_iso = -x_ch, z_iso = GROUND_Z - z_ch, with
the front wheel centres at x_iso = 0 and the ground at z_iso = 0.

Usage:  python x35geo.py     (writes ..\cad_points.json and the project
                              projects\FSAE_2027_xasis35_cad.vdproj.json)
"""
import copy
import json
import math
from pathlib import Path

import numpy as np

FOLDER = Path(__file__).resolve().parents[1]
REPO = FOLDER.parent
POINTS = FOLDER / "cad_points.json"
PROJECT = REPO / "projects" / "FSAE_2027_xasis35_cad.vdproj.json"
TEMPLATE = REPO / "projects" / "FSAE_2027_pdf_report_points.vdproj.json"

TEAM_SKETCH_T = (0.0, 9.1935, 1.1976)        # Mont_SuspDia: sketch susp in the chassis frame
LOADED_RADIUS_MM = 252.6
STATIC_CAMBER_DEG = -1.5
PICKUP_SKETCHES = ("PSD", "PST")


def pdf_to_ch(p):
    """A PDF point as the team placed it, chassis frame."""
    return np.array([-p[0], p[1] + TEAM_SKETCH_T[1], -p[2] + TEAM_SKETCH_T[2]], float)


def _nodes():
    sv = json.load(open(REPO / "projects" / "cad" / "Xasis 35_survey.json", encoding="utf-8"))
    out = []
    for s in sv["sketches"]:
        if s["name"] not in PICKUP_SKETCHES:
            continue
        pts = [l["a"] for l in s["lines"]] + [l["b"] for l in s["lines"]] + list(s["points"])
        for p in pts:
            p = np.array(p, float)
            if not any(np.linalg.norm(p - q) < 0.01 for q, _ in out):
                out.append((p, s["name"]))
    return out


def build_points():
    """cad_points.json: chassis-frame hardpoints of FL and RL (the right corners mirror X)."""
    pdf = json.load(open(FOLDER / "pdf_points.json", encoding="utf-8"))
    nodes = _nodes()
    corners, notes = {}, []
    for cid, ax in (("FL", "F"), ("RL", "R")):
        pts, src = {}, {}
        for arm in ("UCA", "LCA"):
            a = pdf["arms"][f"{ax}L_{arm}"]
            pts[f"{arm}_OUT"] = pdf_to_ch(a["tip"])
            src[f"{arm}_OUT"] = "cad: team assembly (PDF point, Mont_SuspDia sketch susp)"
            piv = []
            for k in ("pivot_1", "pivot_2"):
                q = pdf_to_ch(a[k])
                d = sorted(((float(np.linalg.norm(q - n)), n, sn) for n, sn in nodes), key=lambda t: t[0])
                piv.append(d[0][1])
                notes.append(f"{cid} {arm} {k}: node {d[0][2]} {np.round(d[0][1], 2).tolist()} "
                             f"{d[0][0]:.1f} mm from the team-placed PDF pivot (next node {d[1][0]:.1f} mm)")
            front, rear = sorted(piv, key=lambda p: p[1])     # forward = more negative chassis y
            pts[f"{arm}_IN_FRONT"], pts[f"{arm}_IN_REAR"] = front, rear
            src[f"{arm}_IN_FRONT"] = src[f"{arm}_IN_REAR"] = "cad: chassis pickup node (PSD / PST)"
        pts["WHEEL_CENTER"] = pdf_to_ch(pdf["wheel_centres"][f"{ax}L"])
        src["WHEEL_CENTER"] = "cad: team assembly (PDF wheel centre)"
        corners[cid] = {"points": {k: np.round(v, 4).tolist() for k, v in pts.items()}, "sources": src}
    data = {"frame": "Xasis 35 chassis CAD frame (X+ right, Y+ rearward, Z+ down), mm; left corners, "
                     "the right ones mirror X",
            "rule": "everything from CAD (designer, 2026-12-20)", "team_sketch_translation_mm": TEAM_SKETCH_T,
            "loaded_radius_mm": LOADED_RADIUS_MM, "static_camber_deg": STATIC_CAMBER_DEG,
            "corners": corners, "notes": notes}
    json.dump(data, open(POINTS, "w", encoding="utf-8", newline="\n"), indent=1, ensure_ascii=False)
    return data


def points():
    return json.load(open(POINTS, encoding="utf-8"))


def P(cid, name):
    """A chassis-frame hardpoint of any corner (right corners mirrored)."""
    base = "FL" if cid[0] == "F" else "RL"
    p = np.array(points()["corners"][base]["points"][name], float)
    return p if cid.endswith("L") else p * np.array([-1.0, 1.0, 1.0])


# ---------------------------------------------------------------- frames
def _wc_front():
    return np.array(points()["corners"]["FL"]["points"]["WHEEL_CENTER"], float)


def X0():
    """ISO x origin: the front wheel centres (chassis y)."""
    return -_wc_front()[1]


def GROUND_Z():
    """The ground plane, chassis z (Z+ down): the loaded radius below the front wheel centre."""
    return float(_wc_front()[2] + LOADED_RADIUS_MM)


def ch_to_iso(p):
    x, y, z = p
    return np.array([-y - X0(), -x, GROUND_Z() - z], float)


def iso_to_ch(p):
    x, y, z = p
    return np.array([-y, -x - X0(), GROUND_Z() - z], float)


def ch_to_iso_vec(v):
    return np.array([-v[1], -v[0], -v[2]], float)


def iso_to_ch_vec(v):
    return np.array([-v[1], -v[0], -v[2]], float)


# ---------------------------------------------------------------- wheel
def outboard(cid):
    """Unit spin axis pointing outboard, chassis frame, with the static camber (negative = top
    inboard: the outboard axis tilts up, i.e. toward -Z)."""
    g = math.radians(abs(STATIC_CAMBER_DEG)) * (1 if STATIC_CAMBER_DEG < 0 else -1)
    sx = -1.0 if cid.endswith("L") else 1.0
    return np.array([sx * math.cos(g), 0.0, -math.sin(g)])


def spin_axis(cid):
    """The spin axis oriented toward chassis +X (the brake-torque sign convention of
    upright_loads_study / brake_study: torque about this axis, on the upright)."""
    o = outboard(cid)
    return -o if o[0] < 0 else o


def wheel_up(cid):
    """Unit 'up' in the wheel plane (perpendicular to the spin axis, in the car's X-Z plane)."""
    o = outboard(cid)
    up = np.array([0.0, 0.0, -1.0])
    u = up - (up @ o) * o
    return u / np.linalg.norm(u)


def contact_patch(cid):
    """Contact patch, chassis frame: in the wheel plane, on the ground (as the engine:
    the loaded radius vertically below the wheel centre, shifted outboard by R tan|camber|)."""
    wc = P(cid, "WHEEL_CENTER")
    down = -wheel_up(cid)
    t = (GROUND_Z() - wc[2]) / down[2]
    return wc + t * down


def along_axis(cid, s_mm):
    """The point s mm along the spin axis from the wheel centre (+ outboard)."""
    return P(cid, "WHEEL_CENTER") + s_mm * outboard(cid)


# ---------------------------------------------------------------- the engine's project
def build_project():
    """projects/FSAE_2027_xasis35_cad.vdproj.json: the template project with these hardpoints
    (ISO), the tie rods / toe links of DIRECAO (when present), the 252.6 mm loaded radius and the
    cad_frame of this file. Studies overwrite the steering points they solve."""
    d = json.load(open(TEMPLATE, encoding="utf-8"))
    hp = d["hardpoints"]
    st_path, tl_path = FOLDER / "DIRECAO" / "steering.json", FOLDER / "DIRECAO" / "toe_link.json"
    st = json.load(open(st_path, encoding="utf-8")) if st_path.exists() else None
    tl = json.load(open(tl_path, encoding="utf-8"))["chassis"] if tl_path.exists() else None
    for cid in ("FL", "FR", "RL", "RR"):
        for name in ("UCA_IN_FRONT", "UCA_IN_REAR", "UCA_OUT", "LCA_IN_FRONT", "LCA_IN_REAR", "LCA_OUT",
                     "WHEEL_CENTER"):
            hp["points"][cid][name] = [round(float(v), 4) for v in ch_to_iso(P(cid, name))]
            hp["sources"][cid][name] = "cad"
            hp["tols"][cid][name] = 0.5
        left = cid.endswith("L")
        if cid[0] == "F" and st is not None:
            tri = np.array(st["tri"]["FL"]) * ([1, 1, 1] if left else [-1, 1, 1])
            tro = np.array(st["tro"]["FL"]) * ([1, 1, 1] if left else [-1, 1, 1])
        elif cid[0] == "R" and tl is not None:
            tri = np.array(tl["tli"]["RL"]) * ([1, 1, 1] if left else [-1, 1, 1])
            tro = np.array(tl["tlo"]["RL"]) * ([1, 1, 1] if left else [-1, 1, 1])
        else:
            continue
        hp["points"][cid]["TIE_ROD_IN"] = [round(float(v), 4) for v in ch_to_iso(tri)]
        hp["points"][cid]["TIE_ROD_OUT"] = [round(float(v), 4) for v in ch_to_iso(tro)]
    for ax in ("front", "rear"):
        hp[ax]["loaded_radius_mm"] = LOADED_RADIUS_MM
        hp[ax]["static_camber_deg"] = STATIC_CAMBER_DEG
        d[ax]["loaded_radius_mm"] = LOADED_RADIUS_MM
        d[ax]["static_camber_deg"] = STATIC_CAMBER_DEG
    d["cad_frame"] = {"forward": "-Y", "left": "-X", "origin_x_mm": 0.0, "origin_y_mm": round(-X0(), 4),
                      "origin_z_mm": round(GROUND_Z(), 4)}
    d["name"] = "FSAE 2027 -- Xasis 35, hardpoints from CAD"
    d["notes"] = ("Xasis 35 geometry from CAD (designer's rule 2026-12-20): inboard pivots at the chassis "
                  "PSD/PST pickup nodes; ball joints and wheel centres from the PDF report as placed in the "
                  "team's Mont_SuspDia assembly; loaded radius 252.6 mm, static camber -1.5 deg built into the "
                  "uprights. Generated by Xasis 35/_gerador/x35geo.py; the studies there solve the tie rods, "
                  "toe links and rockers.")
    json.dump(d, open(PROJECT, "w", encoding="utf-8", newline="\n"), indent=1, ensure_ascii=False)
    return d


if __name__ == "__main__":
    data = build_points()
    build_project()
    for n in data["notes"]:
        print(n)
    print("X0", round(X0(), 4), "ground z (chassis)", round(GROUND_Z(), 4))
    for cid in ("FL", "RL"):
        print(cid, "patch", contact_patch(cid).round(2), "outboard axis", outboard(cid).round(5))
