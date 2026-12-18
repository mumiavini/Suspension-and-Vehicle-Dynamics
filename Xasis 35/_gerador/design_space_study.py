r"""
Design space for the uprights' topology optimisation: where the upright may be, and where it
may not, for the left front and left rear corners (the right ones mirror X).

* **Envelope:** stepped cylinders on the spin axis (0 camber), ``RIM_CLEAR_MM`` inside the rim's
  inner profile (``RIM_PROFILE``, from RODA_ESTRELA.SLDPRT's revolve sketch "Esboço60"), from
  ``S_INBOARD`` (inboard of the wheel centre, past the inboard-most joint and its rod end) to
  ``S_OUTBOARD``: the brake disc's inboard face less ``DISC_CLEAR_MM`` (``BRAKESrakes.json``).
* **Brakes:** the caliper's body is cut from the space (by ``build_design_space.py``, at its pose
  from ``brakes.json``); its two mounting lugs are non-design regions.
* **Wheel bearing (designer's choice): one SKF 3208 A double-row angular contact bearing**
  (40 x 80 x 30.2), ``BEARING``: its seat (Ø 80 bore, a 3 mm inboard shoulder, a non-design ring
  around it) as far outboard as the disc allows; inboard of it, the hub's nut at the front and
  the drive shaft's CV joint at the rear (placeholder sizes), both cut from the space.
* **Keep-outs (cut from it):** at each joint the M8 rod end with swing clearance, and along each
  link the zone it sweeps RELATIVE TO THE UPRIGHT over wheel travel +-``TRAVEL_MM`` and, at the
  front, rack +-``RACK_MM`` (the earlier stages' packaging ranges). The poses come from VD
  Studio's engine (DWSolver); the upright's motion is a rigid (Kabsch) fit of UBJ/LBJ/TRO/WC.
  For each link, the static direction and the four extremes of its directions' spread (two
  principal axes) are kept.
* **Non-design regions:** M8 clevis ears at each joint, along the bolt axes suggested by the
  loads (``LOADS/upright_loads.json``: the axis keeping the rod end's thrust lowest).

Rod-end and clevis sizes are placeholders for an M8 rod end (``M8``) until parts are chosen.

Frame: Xasis 35 chassis frame (X+ right, Y+ rearward, Z+ down), mm. Output:
``TO/design_space.json``, read by ``build_design_space.py``.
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

from apps.vdstudio.engine import geometry as G  # noqa: E402
from apps.vdstudio.engine.kpis import _rigid_fit, _upright, _xyz  # noqa: E402
from apps.vdstudio.engine.project import load_project  # noqa: E402
from vdcore.geometry.solver import DWSolver  # noqa: E402

PROJECT = REPO / "projects" / "FSAE_2027_pdf_report_points.vdproj.json"
TRAVEL_MM = 36.0
RACK_MM = 38.0
MISALIGN_MAX_DEG = 12.0      # rod-end misalignment limit (earlier stages' rod_end_misalignment_deg)
RIM_CLEAR_MM = 5.0
S_INBOARD = -110.0           # mm from the wheel-centre plane, + outboard
BRAKES = json.load(open(FOLDER / "BRAKES" / "brakes.json", encoding="utf-8"))
DISC_CLEAR_MM = 3.0
S_OUTBOARD = min(c["disc_inboard_face_s_mm"] for c in BRAKES["corners"].values()) - DISC_CLEAR_MM
# the wheel bearing: SKF 3208 A (double-row angular contact, d 40, D 80, B 30.2), outboard face
# s_out_face from the wheel-centre plane (+ outboard), a shoulder inboard of it, a ring around it
BEARING = {"name": "SKF 3208 A (double-row angular contact)", "d": 40.0, "D": 80.0, "B": 30.2,
           "wall": 6.0, "shoulder_d": 72.0, "shoulder_t": 3.0,
           # per axle: the bearing's outboard face and the ring's outboard end (s, mm). The front
           # caliper's bracket (back face at s +5) reaches down to ~40 mm from the axle, so the front
           # ring stops 0.5 mm short of it and the bearing moves 3 mm inboard; the rear has room
           "s_out_face": {"F": 2.0, "R": 5.0}, "ring_end": {"F": 4.5, "R": S_OUTBOARD}}
_S_IN_FACE = {ax: BEARING["s_out_face"][ax] - BEARING["B"] for ax in "FR"}
_S_SHOULDER = {ax: _S_IN_FACE[ax] - BEARING["shoulder_t"] for ax in "FR"}
# inboard of the bearing (placeholders until the hub and drive shaft are drawn)
HUB_END = {"F": {"d": 60.0, "s": (-45.0, _S_SHOULDER["F"]), "what": "hub nut and washer"},
           "R": {"d": 90.0, "s": (S_INBOARD - 1.0, _S_SHOULDER["R"]), "what": "drive shaft CV joint"}}
CALIPER_LUG = {"d": 16.0, "t": 10.0}
# rim inner radius vs s (mm from the wheel-centre plane, + outboard), RODA_ESTRELA "Esboço60"
RIM_PROFILE = [(43.4, 143.0), (-1.6, 146.0), (-28.8, 157.0), (-68.8, 160.0), (-74.8, 160.0)]
M8 = {"housing_od": 24.0, "ball_w": 12.0, "gap": 3.0, "swing_clear": 2.0, "ear_t": 6.0,
      "ear_od": 24.0, "link_r": 14.0, "link_len": 160.0}


def iso_to_ch_pt(p):
    x, y, z = p
    return np.array([-y, -x - 120.4, 75.0 - z])


def iso_to_ch_vec(v):
    return np.array([-v[1], -v[0], -v[2]])


def ch_to_iso_vec(v):
    return np.array([-v[1], -v[0], -v[2]])


def ch_to_iso_pt(p):
    x, y, z = p
    return np.array([-y - 120.4, -x, 75.0 - z])


def project():
    p = copy.deepcopy(load_project(PROJECT))
    st = json.load(open(FOLDER / "DIRECAO" / "steering.json", encoding="utf-8"))
    tl = json.load(open(FOLDER / "DIRECAO" / "toe_link.json", encoding="utf-8"))["chassis"]
    for cid, sy, tri, tro in (("FL", 1, st["tri"]["FL"], st["tro"]["FL"]), ("FR", -1, st["tri"]["FL"], st["tro"]["FL"]),
                              ("RL", 1, tl["tli"]["RL"], tl["tlo"]["RL"]), ("RR", -1, tl["tli"]["RL"], tl["tlo"]["RL"])):
        a, b = ch_to_iso_pt(tri), ch_to_iso_pt(tro)
        p.hardpoints.points[cid]["TIE_ROD_IN"] = (float(a[0]), sy * float(a[1]), float(a[2]))
        p.hardpoints.points[cid]["TIE_ROD_OUT"] = (float(b[0]), sy * float(b[1]), float(b[2]))
    return p


def rim_r(s):
    """Rim inner radius at s (mm from the wheel-centre plane), linear between profile points."""
    pts = sorted(RIM_PROFILE)
    if s <= pts[0][0]:
        return pts[0][1]
    for (s0, r0), (s1, r1) in zip(pts, pts[1:]):
        if s0 <= s <= s1:
            return r0 + (r1 - r0) * (s - s0) / (s1 - s0)
    return pts[-1][1]


def envelope(wc, outboard):
    """Stepped cylinders (chassis frame): each step takes the smallest rim radius over it."""
    breaks = sorted({S_INBOARD, S_OUTBOARD, *[s for s, _ in RIM_PROFILE if S_INBOARD < s < S_OUTBOARD]})
    steps = []
    for s0, s1 in zip(breaks, breaks[1:]):
        r = min(rim_r(s) for s in np.linspace(s0, s1, 21)) - RIM_CLEAR_MM
        p0 = wc + s0 * outboard
        p1 = wc + s1 * outboard
        steps.append({"s": [s0, s1], "a": p0.round(3).tolist(), "b": p1.round(3).tolist(), "r": round(r, 2)})
    return steps


def link_directions(geo, cid, links, rack_on):
    """Each link's direction from its upright joint, in the STATIC upright frame (chassis
    frame at ride), over the travel x rack grid."""
    solver = DWSolver(geo.corner(cid))
    s0 = solver.solve()
    a0 = _upright(s0)
    zs = np.linspace(-TRAVEL_MM, TRAVEL_MM, 7)
    racks = np.linspace(-RACK_MM, RACK_MM, 5) if rack_on else [0.0]
    dirs = {k: [] for k in links}
    for z in zs:
        for rk in racks:
            r = solver.solve(wheel_travel_mm=float(z), rack_mm=float(rk))
            if not r.converged:
                raise RuntimeError(f"{cid}: no solve at travel {z}, rack {rk}")
            rot, t = _rigid_fit(a0, _upright(r))
            lift = np.array([0.0, 0.0, z])                   # chassis displaced by -travel
            for k, (joint_iso, chassis_iso, racked) in links.items():
                j = rot @ joint_iso + t + lift                 # joint, chassis frame (ISO)
                c = chassis_iso + (np.array([0.0, rk, 0.0]) if racked else 0.0)
                d = rot.T @ (c - j)                            # back into the static upright frame
                dirs[k].append(d / np.linalg.norm(d))
    ride_idx = (len(zs) // 2) * len(racks) + len(racks) // 2
    out = {"_raw": {k: np.array(v) for k, v in dirs.items()}}
    for k, ds in dirs.items():
        D = np.array(ds)
        d0 = D.mean(axis=0)
        d0 /= np.linalg.norm(d0)
        # spread about the mean direction: principal axes of the tangential components
        T = D - np.outer(D @ d0, d0)
        _, _, vt = np.linalg.svd(T, full_matrices=False)
        spread = max(math.degrees(math.acos(min(1.0, float(abs(d @ d0))))) for d in D)
        keep = [d0, D[ride_idx]]              # the mean and the ride direction
        # along the main spread (steering fans the front links ~30 deg): enough directions that
        # neighbouring keep-out cylinders overlap at the end of their length
        n = max(2, int(math.ceil(2 * spread / 6.0)) + 1)
        p1 = T @ vt[0]
        order = np.argsort(p1)
        for q in np.linspace(0, len(order) - 1, n):
            keep.append(D[int(order[int(round(q))])])
        p2 = T @ vt[1]
        keep += [D[int(np.argmax(p2))], D[int(np.argmin(p2))]]
        out[k] = {"dirs_iso": [list(map(float, d)) for d in keep], "spread_deg": round(spread, 2)}
    return out


def main():
    p = project()
    geo = G.resolve(p)
    loads = json.load(open(FOLDER / "LOADS" / "upright_loads.json", encoding="utf-8"))
    res = {"frame": "Xasis 35 chassis frame (X+ right, Y+ rearward, Z+ down), mm; left corners",
           "params": {"travel_mm": TRAVEL_MM, "rack_mm": RACK_MM, "rim_clear_mm": RIM_CLEAR_MM,
                      "s_inboard": S_INBOARD, "s_outboard": S_OUTBOARD, "m8": M8,
                      "rim_profile_s_r": RIM_PROFILE},
           "corners": {}}
    for cid, lc in (("FL", "FL"), ("RL", "RL")):
        P = p.hardpoints.points[cid]
        v = {k: np.array(P[k], float) for k in P}
        links = {"UCA_front": (v["UCA_OUT"], v["UCA_IN_FRONT"], False),
                 "UCA_rear": (v["UCA_OUT"], v["UCA_IN_REAR"], False),
                 "LCA_front": (v["LCA_OUT"], v["LCA_IN_FRONT"], False),
                 "LCA_rear": (v["LCA_OUT"], v["LCA_IN_REAR"], False),
                 "link": (v["TIE_ROD_OUT"], v["TIE_ROD_IN"], cid == "FL")}
        dirs = link_directions(geo, cid, links, rack_on=(cid == "FL"))
        raw = dirs.pop("_raw")
        joint_of = {"UCA_front": "UBJ", "UCA_rear": "UBJ", "LCA_front": "LBJ", "LCA_rear": "LBJ", "link": "LINK"}
        joint_pt = {"UBJ": iso_to_ch_pt(v["UCA_OUT"]), "LBJ": iso_to_ch_pt(v["LCA_OUT"]),
                    "LINK": iso_to_ch_pt(v["TIE_ROD_OUT"])}
        wc = iso_to_ch_pt(v["WHEEL_CENTER"])
        outboard = np.array([-1.0, 0.0, 0.0])                  # left corner: outboard is -X
        keepouts = []
        for k, d in dirs.items():
            for i, di in enumerate(d["dirs_iso"]):
                u = iso_to_ch_vec(di)
                j = joint_pt[joint_of[k]]
                keepouts.append({"name": f"{k}_{i}", "a": (j + 0.5 * M8["housing_od"] * u).round(3).tolist(),
                                 "b": (j + M8["link_len"] * u).round(3).tolist(), "r": M8["link_r"]})
        # bolt axes from the KINEMATICS: a wishbone's ball joint turns with the wishbone's
        # plane (steering turns the front upright ~30 deg under it), so its bolt is the mean
        # plane normal and the misalignment is the normal's swing; a single link's rod end
        # takes the axis that keeps the link's out-of-plane angle lowest
        def axes_grid():
            for th in np.radians(np.arange(0, 91, 1.5)):
                for ph in np.radians(np.arange(0, 360, 3)):
                    yield np.array([math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th)])

        def rotvec(R):
            c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
            ang = math.acos(c)
            if ang < 1e-9:
                return np.zeros(3)
            w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(ang))
            return w * ang

        def plane_axis(a_dirs, b_dirs, forces):
            """Ball joint of a wishbone: its relative rotation to the upright, per pose, as a
            rotation vector (from the ride pose). A rod end turns freely about its bolt; the
            rest is misalignment. Pick the axis with the lowest thrust among those keeping
            the misalignment <= MISALIGN_MAX_DEG (else the lowest misalignment)."""
            frames = []
            for da, db in zip(a_dirs, b_dirs):
                e1 = da / np.linalg.norm(da)
                n = np.cross(da, db)
                n /= np.linalg.norm(n)
                frames.append(np.column_stack([e1, np.cross(n, e1), n]))
            F0 = frames[ride]
            ws = [rotvec(F @ F0.T) for F in frames]
            best = None
            for ax_ in axes_grid():
                mis = max(math.degrees(np.linalg.norm(w - (w @ ax_) * ax_)) for w in ws)
                thr = max(abs(float(f @ ax_)) for f in forces)
                key = (0 if mis <= MISALIGN_MAX_DEG else 1, thr if mis <= MISALIGN_MAX_DEG else mis)
                if best is None or key < best[0]:
                    best = (key, ax_, mis, thr)
            return best[1], best[2]

        def link_axis(d_dirs, forces):
            """A single link's rod end: its out-of-plane swing is the misalignment. The link's
            rod ends are already built with a vertical bolt (DIRECAO/BARRAS, the earlier
            stages' RodEndBolts default): keep it when it is within the limit."""
            built = np.array([0.0, 0.0, 1.0])
            mis_b = math.degrees(math.asin(min(1.0, max(abs(float(d @ built)) for d in d_dirs))))
            if mis_b <= MISALIGN_MAX_DEG:
                return built, mis_b
            best = None
            for ax_ in axes_grid():
                mis = math.degrees(math.asin(min(1.0, max(abs(float(d @ ax_)) for d in d_dirs))))
                thr = max(abs(float(f @ ax_)) for f in forces)
                key = (0 if mis <= MISALIGN_MAX_DEG else 1, thr if mis <= MISALIGN_MAX_DEG else mis)
                if best is None or key < best[0]:
                    best = (key, ax_, mis, thr)
            return best[1], best[2]

        ride = len(raw["link"]) // 2
        f_iso = {jn: [ch_to_iso_vec(np.array(row["on_upright_N"][jn])) for row in loads["cases"][lc].values()]
                 for jn in ("UBJ", "LBJ", "LINK")}

        kin = {"UBJ": plane_axis(raw["UCA_front"], raw["UCA_rear"], f_iso["UBJ"]),
               "LBJ": plane_axis(raw["LCA_front"], raw["LCA_rear"], f_iso["LBJ"]),
               "LINK": link_axis(raw["link"], f_iso["LINK"])}
        joints = {}
        for jn, pt in joint_pt.items():
            ax_iso, mis = kin[jn]
            ax = iso_to_ch_vec(ax_iso)
            ax /= np.linalg.norm(ax)
            fs = [np.array(row["on_upright_N"][jn]) for row in loads["cases"][lc].values()]
            thrust = max(abs(float(f @ ax)) for f in fs)
            peak = max(float(np.linalg.norm(f)) for f in fs)
            hw = 0.5 * M8["ball_w"] + M8["gap"]
            joints[jn] = {"centre": pt.round(3).tolist(), "bolt_axis": ax.round(4).tolist(),
                          "misalignment_deg": round(mis, 2), "max_thrust_N": round(thrust, 1),
                          "peak_force_N": round(peak, 1),
                          "rod_end_keepout": {"a": (pt - hw * ax).round(3).tolist(), "b": (pt + hw * ax).round(3).tolist(),
                                              "r": 0.5 * M8["housing_od"] + M8["swing_clear"]},
                          "ears": [{"a": (pt + sg * hw * ax).round(3).tolist(),
                                    "b": (pt + sg * (hw + M8["ear_t"]) * ax).round(3).tolist(),
                                    "r": 0.5 * M8["ear_od"]} for sg in (-1, 1)]}
        ax = cid[0]
        br = BRAKES["corners"][cid]
        inb = -outboard
        lugs = [{"a": list(np.round(b, 3)), "b": list(np.round(np.array(b) + CALIPER_LUG["t"] * inb, 3)),
                 "r": CALIPER_LUG["d"] / 2} for b in br["bolts"]]
        bearing = {"name": BEARING["name"], "bore_r": BEARING["D"] / 2, "ring_r": BEARING["D"] / 2 + BEARING["wall"],
                   "shoulder_r": BEARING["shoulder_d"] / 2,
                   "inner_face": (wc + _S_IN_FACE[ax] * outboard).round(3).tolist(),
                   "outer_face": (wc + BEARING["s_out_face"][ax] * outboard).round(3).tolist(),
                   "a": (wc + _S_SHOULDER[ax] * outboard).round(3).tolist(),
                   "b": (wc + BEARING["ring_end"][ax] * outboard).round(3).tolist(),
                   # the Ø 80 bore is kept clear out to the outboard limit (the hub passes there)
                   "bore_end": (wc + S_OUTBOARD * outboard).round(3).tolist()}
        he = HUB_END[ax]
        hub_end = {"a": (wc + he["s"][0] * outboard).round(3).tolist(), "b": (wc + he["s"][1] * outboard).round(3).tolist(),
                   "r": he["d"] / 2, "what": he["what"]}
        res["corners"][cid] = {"wheel_centre": wc.round(3).tolist(), "outboard": outboard.tolist(),
                               "brake": {"caliper_file": br["caliper_file"], "caliper_rows": br["caliper_rows"],
                                         "caliper_origin": br["caliper_origin"], "lugs": lugs},
                               "bearing": bearing, "hub_end": hub_end,
                               "envelope": envelope(wc, outboard), "keepouts": keepouts, "joints": joints,
                               "link_spread_deg": {k: d["spread_deg"] for k, d in dirs.items()}}
    out = FOLDER / "TO"
    out.mkdir(exist_ok=True)
    json.dump(res, open(out / "design_space.json", "w", encoding="utf-8", newline="\n"), indent=1, ensure_ascii=False)
    for cid, c in res["corners"].items():
        print(cid, "envelope", [(e["s"], e["r"]) for e in c["envelope"]])
        print("   link spread (deg)", c["link_spread_deg"])
    return res


if __name__ == "__main__":
    main()
