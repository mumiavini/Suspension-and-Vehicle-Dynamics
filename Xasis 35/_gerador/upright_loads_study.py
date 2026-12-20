r"""
Forces at the upright's connections, front and rear, for quasi-static load cases: the input
for the upright's topology optimisation.

Why not ``vdcore.analysis.upright_loads.upright_link_forces``: that solver holds the upright
with six TWO-FORCE links, the spring rod acting on the upright itself. Here the front pullrod is
mounted on the UCA (``BALANCIM\rocker.json``), so the UCA's legs are not two-force members and
the upper ball joint carries a general 3D force. The upright is then held by:

    upper ball joint (UBJ)        3D force               3 unknowns
    LCA front and rear legs       axial (two-force)      2
    tie rod / toe link            axial (two-force)      1

6 unknowns, 6 equations: exact, and independent of the rod's geometry. The rear has no rocker
yet; ASSUMED here: its rod also goes on the UCA (as the 2027 rear, concept H), which gives the
same structure. If the rear rod goes on the LCA instead, swap the roles of the ball joints.
The front pullrod force follows from the UCA's balance about its pivot axis.

Load cases are typical FSAE quasi-static values (``design_intent``), applied with the project's
vehicle data (``projects/FSAE_2027_pdf_report_points.vdproj.json``: mass, CG, wheelbase, LLTD,
all estimates or design intent). Tyre forces: braking at the contact patch (outboard brakes:
the caliper on the upright reacts the brake torque); traction at the rear wheel centre
(inboard drive: the shaft couple goes to the chassis). 0 camber, 0 toe, ground at the loaded
radius below the wheel centre. Inertia of the unsprung mass is left out.

Frame: Xasis 35 chassis CAD frame, mm, N: X+ to the car's RIGHT, Y+ REARWARD, Z+ DOWN (the
frame the CAD and the optimisation use). Left corners are computed; the right mirror X.

Usage:  python upright_loads_study.py
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
FOLDER = REPO / "Xasis 35"
OUT = FOLDER / "LOADS"
G = 9.81

V = json.load(open(REPO / "projects" / "FSAE_2027_pdf_report_points.vdproj.json", encoding="utf-8"))["vehicle"]
M_KG, H_MM, L_MM = V["total_mass_kg"], V["cg_height_mm"], V["wheelbase_mm"]
A_MM = V["cg_from_front_axle_mm"]
LLTD_F = V["lltd_front"]
MU_X = V["mu_longitudinal"]
GROUND_Z = 75.0          # chassis z of the ground (75 mm below the PDF's Z = 0; loaded radius 246)


def to_ch(p):
    """PDF frame -> chassis frame."""
    return np.array([-p[0], p[1], -p[2]], float)


def iso_force_to_ch(fx, fy, fz):
    """Road-on-tyre force in ISO 8855 (x fwd, y left, z up) -> chassis frame vector."""
    return np.array([-fy, -fx, -fz], float)


def corners():
    pdf = json.load(open(FOLDER / "pdf_points.json", encoding="utf-8"))
    st = json.load(open(FOLDER / "DIRECAO" / "steering.json", encoding="utf-8"))
    tl = json.load(open(FOLDER / "DIRECAO" / "toe_link.json", encoding="utf-8"))["chassis"]
    out = {}
    for cid, ax, link in (("FL", "F", (st["tri"]["FL"], st["tro"]["FL"])),
                          ("RL", "R", (tl["tli"]["RL"], tl["tlo"]["RL"]))):
        u = pdf["arms"][f"{ax}L_UCA"]
        l = pdf["arms"][f"{ax}L_LCA"]
        wc = to_ch(pdf["wheel_centres"][f"{ax}L"])
        # LCA pivots: label front / rear by chassis y (forward = more negative y)
        p1, p2 = to_ch(l["pivot_1"]), to_ch(l["pivot_2"])
        lf, lr = (p1, p2) if p1[1] < p2[1] else (p2, p1)
        q1, q2 = to_ch(u["pivot_1"]), to_ch(u["pivot_2"])
        uf, ur = (q1, q2) if q1[1] < q2[1] else (q2, q1)
        out[cid] = {"UBJ": to_ch(u["tip"]), "LBJ": to_ch(l["tip"]), "LCA_IN_FRONT": lf, "LCA_IN_REAR": lr,
                    "UCA_IN_FRONT": uf, "UCA_IN_REAR": ur,
                    "LINK_IN": np.array(link[0], float), "LINK_OUT": np.array(link[1], float),
                    "WC": wc, "PATCH": np.array([wc[0], wc[1], GROUND_Z])}
    return out


def wheel_loads():
    """Per-wheel road forces (ISO components, N) for the LEFT front and rear wheel, per case."""
    W = M_KG * G
    tf, tr = 1240.0, 1192.0                     # tracks at the PDF's wheel centres
    st_f = W * (L_MM - A_MM) / L_MM / 2         # static per wheel
    st_r = W * A_MM / L_MM / 2

    def long_dz(ax_g):                          # per-wheel transfer, + onto the front
        return M_KG * ax_g * G * H_MM / L_MM / 2

    def lat_dz(ay_g):                           # per-wheel transfer to the outer wheel
        m = M_KG * ay_g * G * H_MM
        return LLTD_F * m / tf, (1 - LLTD_F) * m / tr

    cases = {}
    cases["static_1g"] = {"F": (0, 0, st_f), "R": (0, 0, st_r), "desc": "1 g static"}
    cases["bump_3g"] = {"F": (0, 0, 3 * st_f), "R": (0, 0, 3 * st_r), "desc": "3 g vertical at the wheel"}
    a = 1.5
    fz_f, fz_r = st_f + long_dz(a), st_r - long_dz(a)
    cases["braking_1.5g"] = {"F": (-a * fz_f, 0, fz_f), "R": (-a * fz_r, 0, fz_r),
                             "desc": "1.5 g braking, every wheel Fx = 1.5 Fz (outboard brakes: at the patch)"}
    # rear-wheel drive at the traction limit: a = mu Fz_r_axle / m, Fz_r grows with a
    a_acc = MU_X * (A_MM / L_MM) / (1 - MU_X * H_MM / L_MM)
    fz_f, fz_r = st_f - long_dz(a_acc), st_r + long_dz(a_acc)
    cases["acceleration"] = {"F": (0, 0, fz_f), "R": (MU_X * fz_r, 0, fz_r), "ax_g": round(a_acc, 3),
                             "desc": f"{a_acc:.2f} g acceleration, rear traction limit mu {MU_X} (at the rear wheel centre)"}
    ay = 1.5
    dzf, dzr = lat_dz(ay)
    for side, sgn, s_y in (("outer", 1, -1), ("inner", -1, 1)):
        fzf, fzr = st_f + sgn * dzf, st_r + sgn * dzr
        cases[f"cornering_1.5g_{side}"] = {"F": (0, s_y * ay * fzf, fzf), "R": (0, s_y * ay * fzr, fzr),
                                           "desc": f"1.5 g cornering, {side} wheel, Fy = 1.5 Fz"}
    ax_, ay_ = 1.0, 1.0
    dzf, dzr = lat_dz(ay_)
    fzf, fzr = st_f + long_dz(ax_) + dzf, st_r - long_dz(ax_) + dzr
    cases["brake1g_corner1g_outer"] = {"F": (-ax_ * fzf, -ay_ * fzf, fzf), "R": (-ax_ * fzr, -ay_ * fzr, fzr),
                                       "desc": "1.0 g braking + 1.0 g cornering, outer wheel"}
    ax_, ay_ = 0.8, 1.0
    dzf, dzr = lat_dz(ay_)
    fzf, fzr = st_f - long_dz(ax_) + dzf, st_r + long_dz(ax_) + dzr
    cases["accel0.8g_corner1g_outer"] = {"F": (0, -ay_ * fzf, fzf), "R": (ax_ * fzr, -ay_ * fzr, fzr),
                                         "desc": "0.8 g acceleration + 1.0 g cornering, outer wheel"}
    return cases


def unit(v):
    return v / np.linalg.norm(v)


def solve(c, parts):
    """``parts``: [(force, point), ...], the tyre's forces on the upright and where each acts."""
    F = sum(f for f, _ in parts)
    """Forces ON the upright at its joints (chassis frame) balancing tyre force F applied at `at`."""
    o = c["LBJ"]
    cols, names = [], []
    for i in range(3):                                   # UBJ: a free 3D force
        e = np.zeros(3)
        e[i] = 1.0
        cols.append(np.concatenate([e, np.cross(c["UBJ"] - o, e)]))
        names.append(f"UBJ_{'xyz'[i]}")
    for nm, p, q in (("LCA_front", c["LBJ"], c["LCA_IN_FRONT"]), ("LCA_rear", c["LBJ"], c["LCA_IN_REAR"]),
                     ("link", c["LINK_OUT"], c["LINK_IN"])):
        u = unit(q - p)                                  # tension pulls the upright toward the chassis
        cols.append(np.concatenate([u, np.cross(p - o, u)]))
        names.append(nm)
    A = np.array(cols).T
    rhs = -np.concatenate([F, sum(np.cross(p - o, f) for f, p in parts)])
    cond = float(np.linalg.cond(A @ np.diag([1, 1, 1, 1, 1, 1])))
    x = np.linalg.solve(A, rhs)
    res = float(np.linalg.norm(A @ x - rhs))
    ubj = x[:3]
    lf, lr, link = x[3], x[4], x[5]
    lbj = lf * unit(c["LCA_IN_FRONT"] - c["LBJ"]) + lr * unit(c["LCA_IN_REAR"] - c["LBJ"])
    link_v = link * unit(c["LINK_IN"] - c["LINK_OUT"])
    return {"UBJ": ubj, "LBJ": lbj, "LINK": link_v, "LCA_front_axial": lf, "LCA_rear_axial": lr,
            "link_axial": link, "residual": res, "cond": cond}


def pullrod_force(c, ubj_on_upright):
    """Front: the pullrod tension that balances the UCA about its pivot axis (the UCA gets
    -UBJ from the upright)."""
    rk = json.load(open(FOLDER / "BALANCIM" / "rocker.json", encoding="utf-8"))["corners"]["FL"]
    m, ce = np.array(rk["rod_mount"]), np.array(rk["rocker_rod"])
    axis = unit(c["UCA_IN_REAR"] - c["UCA_IN_FRONT"])
    o = c["UCA_IN_FRONT"]
    u = unit(ce - m)
    t_ubj = np.dot(np.cross(c["UBJ"] - o, -ubj_on_upright), axis)
    t_rod = np.dot(np.cross(m - o, u), axis)
    return -t_ubj / t_rod                                # + = tension


def best_bolt_axis(forces):
    """Bolt axis (unit) that keeps the peak AXIAL (thrust) share of the joint forces lowest."""
    best = None
    for th in np.radians(np.arange(0, 181, 2)):
        for ph in np.radians(np.arange(0, 360, 2)):
            a = np.array([math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th)])
            worst = max(abs(float(np.dot(f, a))) for f in forces)
            if best is None or worst < best[0]:
                best = (worst, a)
    return best


def main():
    C = corners()
    cases = wheel_loads()
    rows = {}
    for cid, ax in (("FL", "F"), ("RL", "R")):
        c = C[cid]
        rows[cid] = {}
        for name, cs in cases.items():
            fx, fy, fz = cs[ax]
            F = iso_force_to_ch(fx, fy, fz)
            # traction (rear, inboard drive: the shaft couple goes to the chassis) acts at the
            # wheel centre; every other component (and braking: outboard brakes) at the patch
            traction = ax == "R" and fx > 0
            if traction:
                f_wc = iso_force_to_ch(fx, 0.0, 0.0)
                parts = [(f_wc, c["WC"]), (F - f_wc, c["PATCH"])]
            else:
                parts = [(F, c["PATCH"])]
            r = solve(c, parts)
            # what the hub brings to the upright: tyre force moved to the wheel centre; with
            # outboard brakes the brake torque (moment about the spin axis) goes to the caliper
            m_wc = sum(np.cross(pt - c["WC"], f) for f, pt in parts)
            spin = np.array([1.0, 0.0, 0.0])
            braking = fx < 0
            caliper_T = float(np.dot(m_wc, spin)) if braking else 0.0
            m_bearing = m_wc - caliper_T * spin
            row = {"desc": cs["desc"], "tyre_force_N": F.round(1).tolist(), "applied_at": "traction at the wheel centre, the rest at the patch" if traction else "contact patch",
                   "on_upright_N": {k: r[k].round(1).tolist() for k in ("UBJ", "LBJ", "LINK")},
                   "magnitude_N": {k: round(float(np.linalg.norm(r[k])), 1) for k in ("UBJ", "LBJ", "LINK")},
                   "axial_N": {"LCA_front": round(r["LCA_front_axial"], 1), "LCA_rear": round(r["LCA_rear_axial"], 1),
                               "link": round(r["link_axial"], 1)},
                   "hub": {"bearing_force_N": F.round(1).tolist(), "bearing_moment_Nmm": m_bearing.round(0).tolist(),
                           "caliper_torque_Nmm": round(caliper_T, 0)},
                   "check_residual": r["residual"]}
            if cid == "FL":
                row["pullrod_tension_N"] = round(float(pullrod_force(c, r["UBJ"])), 1)
            rows[cid][name] = row
    joints = {}
    for cid in rows:
        joints[cid] = {}
        for j in ("UBJ", "LBJ", "LINK"):
            fs = [np.array(rows[cid][n]["on_upright_N"][j]) for n in rows[cid]]
            peak = max(rows[cid], key=lambda n: rows[cid][n]["magnitude_N"][j])
            worst, axis = best_bolt_axis(fs)
            joints[cid][j] = {"peak_N": rows[cid][peak]["magnitude_N"][j], "peak_case": peak,
                              "bolt_axis_min_thrust": axis.round(3).tolist(), "max_thrust_N_on_that_axis": round(worst, 1)}
    geo = {cid: {k: v.round(3).tolist() for k, v in C[cid].items()} for cid in C}
    OUT.mkdir(exist_ok=True)
    res = {"frame": "Xasis 35 chassis CAD frame: X+ right, Y+ rearward, Z+ down; mm, N, N·mm. Left corners; "
                    "right corners mirror X (forces: negate the X component).",
           "vehicle": {k: V[k] for k in ("total_mass_kg", "cg_height_mm", "wheelbase_mm", "cg_from_front_axle_mm",
                                         "lltd_front", "mu_longitudinal", "mu_lateral")},
           "sources": "load cases: design_intent (typical FSAE quasi-static); vehicle data: project estimates",
           "geometry": geo, "cases": rows, "joints": joints}
    json.dump(res, open(OUT / "upright_loads.json", "w", encoding="utf-8", newline="\n"), indent=1, ensure_ascii=False)
    return res


def _vec(v):
    return "(" + ", ".join(f"{x:.0f}" for x in v) + f") = {math.sqrt(sum(x * x for x in v)):.0f}"


def write_md(r):
    """LOADS/upright_loads.md: the tables to set up the optimisation from."""
    L = []
    add = L.append
    add("# Upright loads, Xasis 35 (quasi-static, for the topology optimisation)\n")
    add("Generated by `_gerador/upright_loads_study.py` (data: `upright_loads.json`). Frame: the "
        "chassis CAD frame (X+ right, Y+ rearward, Z+ down), mm, N, N·m. Left corners; for the "
        "right ones negate every X (points and forces). Forces act ON the upright. Load cases are "
        "design_intent values (typical FSAE); the vehicle data are project estimates "
        f"({r['vehicle']}). No dynamic or safety factor is included.\n")
    for cid, title in (("FL", "Front (left)"), ("RL", "Rear (left)")):
        g = r["geometry"][cid]
        add(f"## {title}\n")
        add("| Point | X | Y | Z |")
        add("|---|---|---|---|")
        for k in ("UBJ", "LBJ", "LINK_OUT", "WC", "PATCH"):
            add(f"| {k} | {g[k][0]:.1f} | {g[k][1]:.1f} | {g[k][2]:.1f} |")
        add("\n`LINK_OUT`: the tie-rod (front) or toe-link (rear) point on the upright. "
            "`PATCH`: the contact patch.\n")
        add("| Case | UBJ (X, Y, Z) = abs | LBJ | Link | Bearing force (= tyre force) | "
            "Bearing moment (N·m) | Caliper torque (N·m) |")
        add("|---|---|---|---|---|---|---|")
        for n, row in r["cases"][cid].items():
            f = row["on_upright_N"]
            hb = row["hub"]
            mb = "(" + ", ".join(f"{x / 1000:.1f}" for x in hb["bearing_moment_Nmm"]) + ")"
            add(f"| {n} | {_vec(f['UBJ'])} | {_vec(f['LBJ'])} | {_vec(f['LINK'])} | "
                f"{_vec(hb['bearing_force_N'])} | {mb} | {hb['caliper_torque_Nmm'] / 1000:.1f} |")
        add("")
        add("| Joint | Peak (N) | Case | Bolt axis with the lowest thrust (X, Y, Z) | Max thrust on it (N) |")
        add("|---|---|---|---|---|")
        for j, v in r["joints"][cid].items():
            add(f"| {j} | {v['peak_N']:.0f} | {v['peak_case']} | {tuple(v['bolt_axis_min_thrust'])} | "
                f"{v['max_thrust_N_on_that_axis']:.0f} |")
        if cid == "FL":
            add("\nFront pullrod tension (N): " + ", ".join(
                f"{n} {row['pullrod_tension_N']:.0f}" for n, row in r["cases"][cid].items()) + "\n")
        add("")
    (OUT / "upright_loads.md").write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    r = main()
    write_md(r)
    for cid in r["cases"]:
        print(f"== {cid}")
        for n, row in r["cases"][cid].items():
            mg = row["magnitude_N"]
            ex = f" pullrod {row['pullrod_tension_N']:+.0f}" if "pullrod_tension_N" in row else ""
            print(f"  {n:26s} UBJ {mg['UBJ']:7.0f}  LBJ {mg['LBJ']:7.0f}  link {mg['LINK']:6.0f}  caliper T {row['hub']['caliper_torque_Nmm']/1000:7.1f} N·m{ex}  res {row['check_residual']:.1e}")
        for j, v in r["joints"][cid].items():
            print(f"  {j}: peak {v['peak_N']:.0f} N ({v['peak_case']}); bolt axis {v['bolt_axis_min_thrust']} keeps thrust <= {v['max_thrust_N_on_that_axis']:.0f} N")
