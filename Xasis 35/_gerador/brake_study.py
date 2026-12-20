r"""
Brake disc and caliper on the Xasis 35 corners: where they go, for the uprights' design space.

Inputs: the team's ``FREIO 2027`` parts (``BRAKES\Disco_de_freio.SLDPRT``: Ø 200 x 5 mm,
4 x Ø 9 on a 75 mm PCD; ``BRAKES\pinça <front|rear> <side> 2027.SLDPRT``: floating calipers,
axially mounted by two Ø 7 holes).

* **Caliper on the disc** (found by fitting a test disc into each caliper's pad slot in
  SolidWorks, the deepest position that touches nothing, minus 1 mm): ``CALIPER_FIT``, in each
  caliper part's own frame (z = disc normal, + outboard; y = radial, + out from the disc centre).
* **Disc's lateral position:** its mid-plane ``DISC_S_MM`` outboard of the wheel-centre plane, the
  furthest outboard that keeps the caliper 5 mm inboard of the wheel's spokes (they start at
  s = +43.4 mm): it keeps the hub short and the caliper out of the upright's way. A design
  value; the hub is not designed yet.
* **Caliper's clock around the disc** (``--scan``): every 15 deg, the caliper (as temporary
  SolidWorks bodies) is checked against the rim, the joint and link keep-outs of
  ``TO\design_space.json`` (hard), and "corridors" from the bearing to each joint (soft: a
  caliper between the bearing and a ball joint blocks the upright's load path). Reported, not
  picked.

Clock angle theta: in the wheel plane, from FORWARD toward UP (0 = ahead of the axle, 90 = above,
180 = behind, 270 = below).

Frame: Xasis 35 chassis frame (X+ right, Y+ rearward, Z+ down), mm. Left corners.

Usage:  python -I brake_study.py --scan     (needs SolidWorks)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FOLDER = os.path.dirname(HERE)
BRAKES = os.path.join(FOLDER, "BRAKES")
TO = os.path.join(FOLDER, "TO")
sys.path.insert(0, HERE)
import x35geo  # noqa: E402

DISC_FILE = "Disco_de_freio.SLDPRT"
DISC = {"od": 200.0, "t": 5.0, "bore": 57.5, "pcd": 75.0, "bolts": 4, "bolt_hole": 9.0}
CALIPERS = {"F": "pinça dianteira esquerda 2027.SLDPRT", "R": "pinça traseira esquerda 2027.SLDPRT"}
# disc centre and mid-plane in each caliper's frame (fit), pad effective radius (piston centre),
# the bracket's mounting holes (axial, Ø 7) and its back face (the upright's mounting face)
CALIPER_FIT = {
    "F": {"disc_centre": (0.0, -87.0, -89.0), "pistons": [(17.5, 0.0), (-17.5, 0.0)],
          "bolts": [(12.0, -39.0), (-45.0, -39.0)], "bolt_hole": 7.0, "bracket_back_z": -99.0},
    "R": {"disc_centre": (0.0, -85.0, -62.0), "pistons": [(0.0, 0.0)],
          "bolts": [(33.5, -22.5), (-33.5, -22.5)], "bolt_hole": 7.0, "bracket_back_z": -80.0},
}
DISC_S_MM = 15.0
# the 3208 A wheel bearing's centre, s from the wheel-centre plane (design_space_study.BEARING:
# outboard face +2 front / +5 rear, 30.2 mm wide)
BEARING_CENTRE_S = {"F": 2.0 - 15.1, "R": 5.0 - 15.1}
SPOKES_S_MM = 43.4


def pdf_wc():
    """The wheel centres (x35geo: from CAD), chassis frame, left corners."""
    return {"F": x35geo.P("FL", "WHEEL_CENTER"), "R": x35geo.P("RL", "WHEEL_CENTER")}


def OUT(ax):
    """Outboard spin axis of the left corner, with the static camber."""
    return x35geo.outboard("FL" if ax == "F" else "RL")


def caliper_pose(ax, theta_deg, wc):
    """Rows (images of the caliper's x, y, z) and origin, chassis frame, left corner. theta from
    forward toward up, in the wheel plane (tilted with the static camber)."""
    out = OUT(ax)
    up = x35geo.wheel_up("FL" if ax == "F" else "RL")
    t = math.radians(theta_deg)
    er = math.cos(t) * np.array([0.0, -1.0, 0.0]) + math.sin(t) * up
    y, z = er, out
    x = np.cross(y, z)
    dc = np.array(CALIPER_FIT[ax]["disc_centre"])
    centre = wc + DISC_S_MM * out
    origin = centre - (dc[0] * x + dc[1] * y + dc[2] * z)
    return np.array([x, y, z]), origin


def to_world(rows, origin, p):
    return np.asarray(p, float) @ rows + origin


def scan():
    import pythoncom
    import win32com.client as wc_
    from win32com.client import VARIANT

    def C(o, n, *a):
        o._FlagAsMethod(n)
        return getattr(o, n)(*a)

    def BL():
        return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)

    def arr(v):
        return VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, [float(x) for x in v])

    sw = wc_.GetActiveObject("SldWorks.Application")
    mu = C(sw, "GetMathUtility")
    mod = C(sw, "GetModeler")

    def bodies_of(path):
        d = C(sw, "GetOpenDocumentByName", path) or C(sw, "OpenDoc6", path, 1, 1 | 2, "", BL(), BL())
        return [C(b, "Copy") for b in (C(d, "GetBodies2", 0, False) or [])], d

    def placed(bodies, rows, origin):
        xf = C(mu, "CreateTransform", arr(list(rows.flatten()) + [v / 1000 for v in origin] + [1, 0, 0, 0]))
        out = []
        for b in bodies:
            c = C(b, "Copy")
            C(c, "ApplyTransform", xf)
            out.append(c)
        return out

    def cyl(a, b, r):
        a, b = np.asarray(a, float), np.asarray(b, float)
        L = float(np.linalg.norm(b - a))
        u = (b - a) / L
        return C(mod, "CreateBodyFromCyl", arr(list(a / 1000) + list(u) + [r / 1000, L / 1000]))

    def overlap(A, B):
        v = 0.0
        for a in A:
            for b in B:
                res = C(C(a, "Copy"), "Operations2", 15901, C(b, "Copy"), BL())   # SWBODYINTERSECT
                for rb in res or []:
                    v += C(rb, "GetMassProperties", 1.0)[3] * 1e9
        return v

    ds = json.load(open(os.path.join(TO, "design_space.json"), encoding="utf-8"))
    wcs = pdf_wc()
    wheel, wdoc = bodies_of(os.path.join(FOLDER, "RODA_ESTRELA.SLDPRT"))
    res = {"disc_s_mm": DISC_S_MM, "corners": {}}
    for ax, cid in (("F", "FL"), ("R", "RL")):
        cal, cdoc = bodies_of(os.path.join(BRAKES, CALIPERS[ax]))
        wc = wcs[ax]
        # the wheel at the corner (as build_pdf_suspension.add_wheel: part +Y outboard, +Z up)
        y = OUT(ax); z = x35geo.wheel_up(cid); x = np.cross(y, z)
        rim = placed(wheel, np.array([x, y, z]), wc + 77.39 * y)
        c = ds["corners"][cid]
        hard = [cyl(k["a"], k["b"], k["r"]) for k in c["keepouts"]]
        hard += [cyl(j["rod_end_keepout"]["a"], j["rod_end_keepout"]["b"], j["rod_end_keepout"]["r"]) for j in c["joints"].values()]
        corridors = {jn: cyl(wc + 0.0 * y, j["centre"], 15.0) for jn, j in c["joints"].items()}
        rows_out = []
        for theta in range(0, 360, 15):
            R, o = caliper_pose(ax, theta, wc)
            body = placed(cal, R, o)
            row = {"theta": theta, "rim_mm3": round(overlap(body, rim), 1),
                   "keepout_mm3": round(overlap(body, hard), 1),
                   "corridor_mm3": {jn: round(overlap(body, [b]), 1) for jn, b in corridors.items()}}
            rows_out.append(row)
            print(cid, row, flush=True)
        res["corners"][cid] = rows_out
        C(sw, "CloseDoc", C(cdoc, "GetTitle"))
    C(sw, "CloseDoc", C(wdoc, "GetTitle"))
    json.dump(res, open(os.path.join(TO, "brake_clock_scan.json"), "w", encoding="utf-8", newline="\n"), indent=1)
    return res


def brake_loads(theta):
    """Per load case: the caliper's reaction on the upright (the brake torque about the spin axis
    from LOADS\\upright_loads.json, as the pad friction force at the piston centre), split into the
    two bracket bolts; and the bearing seat's force and moment. ``theta``: {"F": deg, "R": deg}."""
    loads = json.load(open(os.path.join(FOLDER, "LOADS", "upright_loads.json"), encoding="utf-8"))
    wcs = pdf_wc()
    out = {}
    for ax, cid in (("F", "FL"), ("R", "RL")):
        spin = x35geo.spin_axis(cid)                              # toward +X, as upright_loads
        fit = CALIPER_FIT[ax]
        R, o = caliper_pose(ax, theta[ax], wcs[ax])
        z_disc = fit["disc_centre"][2]
        pad = np.mean([to_world(R, o, (px, py, z_disc)) for px, py in fit["pistons"]], axis=0)
        bolts = [to_world(R, o, (bx, by, fit["bracket_back_z"])) for bx, by in fit["bolts"]]
        centre = wcs[ax] + DISC_S_MM * OUT(ax)
        r = pad - centre
        r_perp = r - (r @ spin) * spin
        r_eff = float(np.linalg.norm(r_perp))
        bc = np.mean(bolts, axis=0)
        u_b = (bolts[1] - bolts[0]) / np.linalg.norm(bolts[1] - bolts[0])
        d_b = float(np.linalg.norm(bolts[1] - bolts[0]))
        rows = {}
        for name, row in loads["cases"][cid].items():
            T = row["hub"]["caliper_torque_Nmm"]                 # about the spin axis (~+X), on the upright
            F = T * np.cross(spin, r_perp) / r_eff ** 2           # friction force on the caliper
            M = np.cross(pad - bc, F)                             # moment of F about the bolt centroid
            # two bolts: each takes F/2; the moment's components perpendicular to the bolt line
            # become equal and opposite bolt forces (shear for the in-plane part, axial for the
            # out-of-plane part); the part along the bolt line is left to the bracket's clamping
            m_perp = M - (M @ u_b) * u_b
            couple = np.cross(m_perp, u_b) / d_b                   # +: bolt 1 (the +u_b end)
            per_bolt = [F / 2 - couple, F / 2 + couple]
            chk = sum(np.cross(b - bc, f) for b, f in zip(bolts, per_bolt))
            assert np.linalg.norm(chk - m_perp) < 1e-6 * max(1.0, float(np.linalg.norm(M)))
            # the hub's equilibrium: the tyre force, the pads' pull on the disc (-F) and the
            # bearings' reaction; so the bearings pass the tyre force MINUS the caliper force to
            # the upright, and the tyre's moment about the wheel centre minus the pads' moment
            # (its spin component, the brake torque, is then zero: it goes through the caliper)
            wc = wcs[ax]
            F_t = np.array(row["hub"]["bearing_force_N"])
            m_full = np.array(row["hub"]["bearing_moment_Nmm"]) + T * spin
            Fb = F_t - F
            Mb = m_full - np.cross(pad - wc, F)
            rows[name] = {"brake_torque_Nm": round(T / 1000, 1),
                          "caliper_force_N": F.round(1).tolist(),
                          "moment_at_bolt_centroid_Nmm": M.round(0).tolist(),
                          "bolt_forces_N": [b.round(1).tolist() for b in per_bolt],
                          "moment_about_bolt_line_Nmm": round(float(M @ u_b), 0),
                          "bearing_force_N": Fb.round(1).tolist(),
                          "bearing_moment_Nmm": Mb.round(0).tolist(),
                          "bearing_spin_moment_check_Nmm": round(float(Mb @ spin), 3),
                          # the same load at the bearing's centre (for the bearing check)
                          "bearing_moment_at_bearing_centre_Nmm": (
                              Mb + np.cross(wc - (wc + BEARING_CENTRE_S[ax] * OUT(ax)), Fb)
                          ).round(0).tolist()}
        out[cid] = {"theta_deg": theta[ax], "pad_centre": pad.round(2).tolist(), "r_eff_mm": round(r_eff, 2),
                    "bolts": [b.round(2).tolist() for b in bolts], "bolt_spacing_mm": round(d_b, 2),
                    "disc_centre": centre.round(2).tolist(), "cases": rows}
    return out


THETA_DEG = {"F": 150.0, "R": 150.0}   # chosen in the README: behind and above the axle


def write():
    """BRAKES\\brakes.json (poses for the CAD) and LOADS\\brake_loads.json / .md."""
    wcs = pdf_wc()
    place = {"theta_deg": THETA_DEG, "disc_s_mm": DISC_S_MM, "disc": DISC, "caliper_fit": CALIPER_FIT,
             "frame": "chassis frame, mm; rows = images of the part's X, Y, Z", "corners": {}}
    for ax, cid in (("F", "FL"), ("R", "RL")):
        out = OUT(ax)
        R, o = caliper_pose(ax, THETA_DEG[ax], wcs[ax])
        centre = wcs[ax] + DISC_S_MM * out
        y = np.array([0.0, 1.0, 0.0])                          # disc part: its axis is part Z
        x = np.cross(y, out)
        place["corners"][cid] = {
            "caliper_file": CALIPERS[ax], "caliper_rows": R.round(9).tolist(), "caliper_origin": o.round(4).tolist(),
            "disc_rows": np.array([x, y, out]).round(9).tolist(), "disc_origin": centre.round(4).tolist(),
            "disc_inboard_face_s_mm": DISC_S_MM - DISC["t"] / 2,
            "bracket_back_s_mm": DISC_S_MM + (CALIPER_FIT[ax]["bracket_back_z"] - CALIPER_FIT[ax]["disc_centre"][2]),
            "bolts": [to_world(R, o, (bx, by, CALIPER_FIT[ax]["bracket_back_z"])).round(3).tolist()
                      for bx, by in CALIPER_FIT[ax]["bolts"]],
            "bolt_axis": out.tolist()}
    json.dump(place, open(os.path.join(BRAKES, "brakes.json"), "w", encoding="utf-8", newline="\n"), indent=1,
              ensure_ascii=False)
    loads = brake_loads(THETA_DEG)
    json.dump(loads, open(os.path.join(FOLDER, "LOADS", "brake_loads.json"), "w", encoding="utf-8", newline="\n"),
              indent=1)
    L = ["# Caliper and bearing loads on the uprights\n",
         "Generated by `_gerador/brake_study.py`. Chassis CAD frame (X+ right, Y+ rearward, Z+ down), "
         "mm, N, N·m; left corners (right: negate X). Forces act ON the upright. The brake torque "
         "(about the spin axis, from `upright_loads.json`) reaches the upright through the caliper's "
         "two bracket bolts (axial, along the spin axis); the bearing seat takes the tyre force and "
         "the rest of its moment. With the joint forces of `upright_loads.md` the set is in "
         "equilibrium. No safety factor.\n"]
    for cid, c in loads.items():
        L.append(f"## {cid}: caliper at {c['theta_deg']:g} deg (behind and above the axle)\n")
        L.append(f"Pad centre {c['pad_centre']} (r_eff {c['r_eff_mm']} mm); bolts {c['bolts'][0]} and "
                 f"{c['bolts'][1]} ({c['bolt_spacing_mm']} mm apart, Ø 7 holes, M6); disc centre {c['disc_centre']}.\n")
        L.append("Bearing force and moment: on the upright, the moment about the wheel centre, and (last column) "
                 f"about the 3208 bearing's centre (s = {BEARING_CENTRE_S[cid[0]]:+.1f} mm), for the bearing check.\n")
        L.append("| Case | Brake torque (N·m) | Caliper force (X, Y, Z) | Bolt 1 | Bolt 2 | Bearing force | Bearing moment (N·m) | at the bearing centre (N·m) |")
        L.append("|---|---|---|---|---|---|---|---|")
        for n, row in c["cases"].items():
            f3 = lambda v: "(" + ", ".join(f"{x:.0f}" for x in v) + ")"
            bm = "(" + ", ".join(f"{x / 1000:.1f}" for x in row["bearing_moment_Nmm"]) + ")"
            bc = "(" + ", ".join(f"{x / 1000:.1f}" for x in row["bearing_moment_at_bearing_centre_Nmm"]) + ")"
            L.append(f"| {n} | {row['brake_torque_Nm']:.1f} | {f3(row['caliper_force_N'])} | {f3(row['bolt_forces_N'][0])} | "
                     f"{f3(row['bolt_forces_N'][1])} | {f3(row['bearing_force_N'])} | {bm} | {bc} |")
        L.append("")
    open(os.path.join(FOLDER, "LOADS", "brake_loads.md"), "w", encoding="utf-8", newline="\n").write("\n".join(L) + "\n")
    # equilibrium check: joints + bearing + caliper bolts balance on the upright, every case
    up = json.load(open(os.path.join(FOLDER, "LOADS", "upright_loads.json"), encoding="utf-8"))
    worst = 0.0
    for cid, c in loads.items():
        g = up["geometry"][cid]
        for n, row in c["cases"].items():
            u = up["cases"][cid][n]["on_upright_N"]
            wc = np.array(g["WC"])
            pts = [(np.array(g["UBJ"]), np.array(u["UBJ"])), (np.array(g["LBJ"]), np.array(u["LBJ"])),
                   (np.array(g["LINK_OUT"]), np.array(u["LINK"]))]
            pts += [(np.array(b), np.array(f)) for b, f in zip(c["bolts"], row["bolt_forces_N"])]
            Fb = np.array(row["bearing_force_N"])
            sF = sum(f for _, f in pts) + Fb
            sM = sum(np.cross(p - wc, f) for p, f in pts) + np.array(row["bearing_moment_Nmm"])
            worst = max(worst, float(np.linalg.norm(sF)), float(np.linalg.norm(sM)) / 100.0)
    print(f"equilibrium check (joints + bearing + caliper): worst residual {worst:.3g} (N, N·m/0.1m)")
    return place, loads


if __name__ == "__main__":
    if "--scan" in sys.argv:
        scan()
    if "--write" in sys.argv:
        write()
