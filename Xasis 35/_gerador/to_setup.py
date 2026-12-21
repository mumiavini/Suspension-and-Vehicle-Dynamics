r"""
The topology-optimisation setup sheet for the Xasis 35 uprights: ``TO\TO_SETUP.md`` and
``TO\to_setup.json``, generated from the design space and the load files so they stay in step.

Designer's inputs (query arguments, design_intent): safety factor ``SAFETY_FACTOR`` on the
quasi-static loads; material: welded AISI 1020 (``MATERIAL``, designer 2026-12-20; typical
handbook values to confirm against the supplier's certificates; 4130 kept for comparison);
stiffness: camber change at most ``CAMBER_MAX_DEG`` under the 1.5 g cornering case (unfactored
loads). Solver: Altair OptiStruct (HyperMesh / HyperWorks), so the sheet uses its terms (SPC,
RBE2 / RBE3, DRESP1, DESVAR-free topology via TOPVAR, MINDIM).

Supports: the real joints, which hold the upright with exactly six constraints (statically
determinate): the upper ball joint in all three directions (the spring rod is on the UCA), the
two LCA legs each along its own line, and the tie rod / toe link along its line. The solver's
reactions are then the joint forces of ``LOADS\upright_loads.json``. Applied loads: the bearing
seat's force and moment and the two caliper bolts' forces (``LOADS\brake_loads.json``).

Frame: Xasis 35 chassis frame (X+ right, Y+ rearward, Z+ down), mm, N, N·m. Left corners; the
right ones mirror X.

Usage:  python to_setup.py
"""
import json
import math
from pathlib import Path

import numpy as np

FOLDER = Path(__file__).resolve().parents[1]
TO = FOLDER / "TO"
SAFETY_FACTOR = 1.5
CAMBER_MAX_DEG = 0.10
STIFFNESS_CASE = "cornering_1.5g_outer"
# typical handbook values (MPa, GPa, kg/m3): confirm with the supplier's certificates
MATERIALS = {
    "AISI 4130 (normalised)": {"E_GPa": 205.0, "nu": 0.29, "rho": 7850, "Sy_MPa": 460.0, "Su_MPa": 670.0},
    "AISI 1020 (hot rolled)": {"E_GPa": 205.0, "nu": 0.29, "rho": 7850, "Sy_MPa": 210.0, "Su_MPa": 380.0},
}
MATERIAL = "AISI 1020 (hot rolled)"
STRESS_LIMIT_MPa = MATERIALS[MATERIAL]["Sy_MPa"]          # von Mises under the factored loads


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def main():
    ds = json.load(open(TO / "design_space.json", encoding="utf-8"))
    up = json.load(open(FOLDER / "LOADS" / "upright_loads.json", encoding="utf-8"))
    br = json.load(open(FOLDER / "LOADS" / "brake_loads.json", encoding="utf-8"))
    out = {"safety_factor": SAFETY_FACTOR, "camber_max_deg": CAMBER_MAX_DEG, "stiffness_case": STIFFNESS_CASE,
           "material": MATERIAL, "stress_limit_MPa": STRESS_LIMIT_MPa, "materials": MATERIALS,
           "solver": "Altair OptiStruct", "frame": ds["frame"],
           "parts": ds["params"].get("parts", {}), "joint_part": ds["params"].get("joint_part", {}), "corners": {}}
    for cid in ("FL", "RL"):
        g = up["geometry"][cid]
        c = ds["corners"][cid]
        b = br[cid]
        supports = [
            {"name": "UBJ", "point": g["UBJ"], "fix": "X, Y, Z translations (ball joint; rotations free)"},
            {"name": "LBJ, LCA front leg", "point": g["LBJ"],
             "fix": "translation along the leg", "direction": unit(np.array(g["LCA_IN_FRONT"]) - g["LBJ"]).round(5).tolist()},
            {"name": "LBJ, LCA rear leg", "point": g["LBJ"],
             "fix": "translation along the leg", "direction": unit(np.array(g["LCA_IN_REAR"]) - g["LBJ"]).round(5).tolist()},
            {"name": "LINK (tie rod / toe link)", "point": g["LINK_OUT"],
             "fix": "translation along the link", "direction": unit(np.array(g["LINK_IN"]) - g["LINK_OUT"]).round(5).tolist()},
        ]
        bearing_c = (np.array(c["bearing"]["inner_face"]) + np.array(c["bearing"]["outer_face"])) / 2
        cases = {}
        for n in up["cases"][cid]:
            row = b["cases"][n]
            joints = up["cases"][cid][n]["on_upright_N"]
            m_bc = row["bearing_moment_at_bearing_centre_Nmm"]
            cases[n] = {
                "desc": up["cases"][cid][n]["desc"],
                "applied_unfactored": {
                    "bearing_seat": {"point": bearing_c.round(2).tolist(), "force_N": row["bearing_force_N"],
                                     "moment_Nmm": m_bc},
                    "caliper_bolt_1": {"point": b["bolts"][0], "force_N": row["bolt_forces_N"][0]},
                    "caliper_bolt_2": {"point": b["bolts"][1], "force_N": row["bolt_forces_N"][1]}},
                "expected_reactions_unfactored_N": joints,
            }
        out["corners"][cid] = {"supports": supports, "bearing_centre": bearing_c.round(2).tolist(),
                               "bearing_axis_outboard": c["outboard"], "cases": cases,
                               "joint_parts": {k: v.get("part", "") for k, v in c["joints"].items()},
                               "joint_thrust_N": {k: v["max_thrust_N"] for k, v in c["joints"].items()},
                               "joint_misalignment_deg": {k: v["misalignment_deg"] for k, v in c["joints"].items()},
                               "non_design": {"clevis_ears": {k: v["ears"] for k, v in c["joints"].items()},
                                              "bolt_axes": {k: v["bolt_axis"] for k, v in c["joints"].items()},
                                              "caliper_lugs": c["brake"]["lugs"], "bearing_ring": c["bearing"]}}
    json.dump(out, open(TO / "to_setup.json", "w", encoding="utf-8", newline="\n"), indent=1, ensure_ascii=False)
    write_md(out)
    return out


def _v(v, k=1.0, nd=0):
    return "(" + ", ".join(f"{x * k + 0.0:.{nd}f}" for x in v) + ")"


def write_md(o):
    sf = o["safety_factor"]
    L = []
    a = L.append
    lim = o["stress_limit_MPa"]
    prox = 30.2 * math.tan(math.radians(o["camber_max_deg"]))
    a("# Topology optimisation setup: Xasis 35 uprights (Altair OptiStruct)\n")
    a("Generated by `_gerador/to_setup.py` from `design_space.json`, `LOADS/upright_loads.json` and "
      "`LOADS/brake_loads.json`. Frame: the chassis CAD frame (X+ right, Y+ rearward, Z+ down), mm, N, N·m. "
      "Left front (FL) and left rear (RL); the right uprights mirror X. Geometry: hardpoints from CAD "
      "(`cad_points.json`), loaded radius 252.6 mm, **-1.5° static camber built into the upright** (the "
      "bearing bore's axis is tilted: `bearing_axis_outboard`). Every target and factor here is a "
      "designer's input (design_intent).\n")
    a("## 1. Files and import\n")
    a("- **Already run:** `_gerador/to_run.py` runs this whole set-up in OptiStruct headless (voxel mesh) and "
      "writes `TO_RESULT.md`, `RESULT_<FL|RL>.stl` / `.png`. The sections below are the same model, to rebuild "
      "it in HyperMesh with a finer tetra mesh.")
    a("- Design space: `ESPACO_PROJETO_FL.STEP`, `ESPACO_PROJETO_RL.STEP` (one body each); the same as "
      "Parasolid `.x_t` and STL (mm, untranslated).")
    a("- Non-design regions: `NAO_PROJETO_FL.STEP`, `NAO_PROJETO_RL.STEP` (and `.x_t`, `.STL`): the clevis ears "
      "at each joint (at the front UBJ: the ball joint's stud boss), the caliper's two M6 lugs and the 3208 "
      "bearing's seat ring.")
    a("- In HyperMesh: import both in the chassis frame without moving them (units mm, N, t, s; "
      "E in MPa). Tetra-mesh both bodies with shared nodes on the common faces (element size 2-3 mm, "
      "1.5 mm in the ears and lugs), two property collectors: `DESIGN` (PSOLID, the design space) and "
      "`NONDESIGN` (PSOLID, the ears, lugs and bearing ring).\n")
    a("## 2. Material: welded AISI 1020 (designer's choice)\n")
    a("| | E (GPa) | ν | ρ (kg/m³) | Sy (MPa) | Su (MPa) |")
    a("|---|---|---|---|---|---|")
    for k, m in o["materials"].items():
        tag = " **(chosen)**" if k == o["material"] else " (comparison)"
        a(f"| {k}{tag} | {m['E_GPa']:.0f} | {m['nu']} | {m['rho']} | {m['Sy_MPa']:.0f} | {m['Su_MPa']:.0f} |")
    a(f"\nMAT1: E = {o['materials'][o['material']]['E_GPa'] * 1000:.0f} MPa, NU = "
      f"{o['materials'][o['material']]['nu']}, RHO = 7.85e-9 t/mm³. Typical handbook values: confirm with "
      "the supplier's certificates. 1020 loses little strength at the welds, so its Sy holds there "
      "(a 4130 upright would need a reduced allowable at the welds unless heat-treated). The result is a "
      "guide to the load paths, to be rebuilt as plates and tubes: no draw direction; MINDIM at least two "
      "plate thicknesses (e.g. 6 mm for 3 mm plate).\n")
    a("## 3. Optimisation (OptiStruct cards)\n")
    a("- **Design variable:** `DTPL` (topology) on `DESIGN`, with `MINDIM` as above (and `MAXDIM` ≈ 3×MINDIM "
      "if you want members rather than lumps).")
    a(f"- **Objective:** minimise the weighted compliance (`WCOMP`) of all the load cases (the eight factored by "
      f"**{sf}**, weight 1 each), with the design volume fraction ≤ a budget (`VOLFRAC`; `to_run.py` uses 2 %, "
      "about 1.2 kg of steel: a design-intent mass budget, not a computed value). Minimising `MASS` was tried first "
      "and left a grey truss (1.2 % of the space, no element above density 0.6) thinner than 4 mm voxels resolve.")
    a(f"- **Stress:** `STRESS=` on the DTPL card (von Mises ≤ **{lim:.0f} MPa**, the 1020 Sy, under the loads × {sf}). "
      "OptiStruct's topology stress constraint is global and approximate: verify the rebuilt part with a "
      "normal linear static run.")
    a(f"- **Stiffness:** camber change ≤ **{o['camber_max_deg']:.2f}°** under `{o['stiffness_case']}` at the "
      "UNFACTORED loads (its own subcase). The bearing seat's axis must not rotate more than that about the car's "
      "fore-aft axis (chassis Y). In OptiStruct: two DRESP1 DISP responses on nodes of the seat's outboard and inboard "
      "faces, in the wheel's 'up' direction (chassis -Z tilted 1.5° by the camber; Z is within 0.03 %), and a "
      f"DRESP2 for their difference, |Δ_out − Δ_in| ≤ L·tan({o['camber_max_deg']:.2f}°) = **{prox:.3f} mm** "
      "(L = 30.2 mm, the 3208's width).\n")
    for cid, c in o["corners"].items():
        a(f"## 4{'a' if cid == 'FL' else 'b'}. {cid}: supports and loads\n")
        a("**Supports (SPC at the real joints, six constraints, statically determinate):**\n")
        a("| Support | Point (X, Y, Z) | Constrain |")
        a("|---|---|---|")
        for s_ in c["supports"]:
            d = f" along ({', '.join(f'{x:.4f}' for x in s_['direction'])})" if "direction" in s_ else ""
            a(f"| {s_['name']} | {_v(s_['point'], nd=1)} | {s_['fix']}{d} |")
        a("\nEach joint: a node at the joint centre tied by an RBE2 (the bolt) to the bolt hole's faces in the "
          "ears, or for the front UBJ (a stud ball joint) to the stud boss's bore, which you cut as the stud's "
          "taper (Ø 12 at the top) before meshing. UBJ: SPC 123 on that node. The leg and link supports constrain one direction that "
          "is not a global axis: give the node a local coordinate system (CORD2R) whose first axis is that "
          "direction and SPC 1 in it (the LBJ node takes two such constraints: put the two legs' directions in "
          "one system's 1-2 plane, or use two nodes on the same RBE2). The joints' parts and bolt axes: "
          + ", ".join(f"{k}: {v}" for k, v in c["joint_parts"].items()) + " (`design_space.json`).\n")
        a(f"**Loads per case, × {sf} (the stiffness subcase unfactored).** Bearing seat: FORCE and MOMENT on a "
          f"node at the bearing's centre {_v(c['bearing_centre'], nd=1)}, spread to the Ø 80 bore by an RBE3 "
          "(so it does not stiffen the bore). Caliper bolts: FORCE on a node in each M6 hole, RBE3 to the hole. "
          "Forces in N, moments in N·m (×1000 in the deck: N·mm).\n")
        a("| Case | Bearing seat force | Bearing seat moment (N·m) | Caliper bolt 1 | Caliper bolt 2 |")
        a("|---|---|---|---|---|")
        for n, cs in c["cases"].items():
            ap = cs["applied_unfactored"]
            a(f"| {n} | {_v(ap['bearing_seat']['force_N'], sf)} | {_v(ap['bearing_seat']['moment_Nmm'], sf / 1000, 1)} | "
              f"{_v(ap['caliper_bolt_1']['force_N'], sf)} | {_v(ap['caliper_bolt_2']['force_N'], sf)} |")
        sc = c["cases"][o["stiffness_case"]]["applied_unfactored"]
        a(f"\nStiffness subcase `{o['stiffness_case']}`, unfactored: bearing seat force {_v(sc['bearing_seat']['force_N'])} N, "
          f"moment {_v(sc['bearing_seat']['moment_Nmm'], 0.001, 1)} N·m; caliper bolts "
          f"{_v(sc['caliper_bolt_1']['force_N'])} / {_v(sc['caliper_bolt_2']['force_N'])} N.\n")
        a(f"**Check the model:** the SPC forces (SPCFORCE output), for a factored case, should equal the joint "
          f"forces of `LOADS/upright_loads.md` × {sf} with the opposite sign (those are the forces on the upright).\n")
    a("## 5. Parts the geometry assumes (designer's choices, 2026-12-20)\n")
    for k, v in o["parts"].items():
        a(f"- **{k}:** {v['name']}; " + ", ".join(f"{kk} {vv}" for kk, vv in v.items()
                                               if kk not in ("name", "source") and not isinstance(vv, dict)) +
          f". Source: {v['source']}.")
    a("- **Wheel bearing:** SKF 3208 A-2RS1 (sealed double-row angular contact, 40 × 80 × 30.2; C 48 kN, "
      "C0 36.5 kN per distributor listings).")
    a("- **Hub nut (front):** an SKF KM 8 lock nut (M40 × 1.5) with an MB 8 tab washer on the hub's 40 mm "
      "journal; its Ø 60 zone is cut from the space (size from memory of the SKF table: confirm).")
    a("- **Rear drive:** the outboard CV joint's bell, Ø 90 cut from the space inboard of the bearing (estimate "
      "until the drivetrain picks the joint).")
    a("- **Wheel:** the rim's hub face at s = +77.4 mm (RODA_ESTRELA.SLDPRT), on the hub's flange: 4 M12 × 1.5 "
      "studs (estimate; the hub is not part of this optimisation).\n")
    a("## 6. After the optimisation\n")
    a("- Rebuild the result as a weldment (plates, tubes), then verify it with a normal static analysis "
      "under the same factored cases, and the camber under the unfactored cornering case.")
    a("- Check fatigue at the welds, which the quasi-static cases do not cover.")
    fl, rl = o["corners"]["FL"], o["corners"]["RL"]
    a(f"- Buy the front upper ball joint and replace its estimated sizes: it must take "
      f"{fl['joint_thrust_N']['UBJ']:.0f} N along the stud ({fl['joint_thrust_N']['UBJ'] * sf:.0f} N × {sf}) and swing "
      f"{fl['joint_misalignment_deg']['UBJ']:.1f}° (a 1/2\" spherical bearing in a clevis was rejected: its 25.4 mm ball "
      "puts the top ear into the rim at every axis within its misalignment). Ask SKF for the SIKAC 8 M's "
      f"permissible axial load: the rear UBJ pushes up to {rl['joint_thrust_N']['UBJ']:.0f} N along its bolt.\n")
    (TO / "TO_SETUP.md").write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
