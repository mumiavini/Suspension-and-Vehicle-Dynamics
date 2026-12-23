"""Linear static check of the rockers (HyperMesh second-order tetras, OptiStruct SOL 101).

Load: 3 g at the wheel at ride, half and full bump (``rocker_weldment.loads``) x SF 1.5, each also
with a side load on the rod eye (5 % of the rod force, estimate). Every force goes in as a bearing
pressure (cosine over the loaded half of the hole), the pivot's through the two bushings, so the
part is in balance and the supports only stop it drifting (their reaction is reported).

Reported apart: the plates away from holes and welds, and all their free edges; the weld toes by the hot-spot method (read
0.4 t and 1.0 t from the toe, extrapolated: a sharp corner's own peak grows with a finer mesh).
The plates are tied at the eyes by the clamped bolt stacks (``rocker_weldment``: rod-end ring and
sleeve; the bolts must be tightened for this), and the forces go in through them.
Fatigue: swings from 0 to the 3 g load without the factor, FAT 90, gamma 1.25 (as the uprights).

Usage (project venv, HyperWorks): python check_rockers.py [front|rear] [--size 1.8] [--nt 6]
       python check_rockers.py --report     (BALANCIM/ROCKERS.md and the pictures, from the last runs)
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check_upright as CU  # noqa: E402
import rocker_weldment as W  # noqa: E402
import to_run as T  # noqa: E402
from build_rockers import PART  # noqa: E402

RUN = os.path.join(CU.TO, "run")
E, NU, SY = 205000.0, 0.29, 210.0
FAT, GAMMA = 90.0, 1.25
WELD_LEG = 3.0
PAIRS = np.array([(0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3)])


def surface(X, el):
    """Outer triangles (corner nodes), their mid-side nodes, outward normals x area, centroids."""
    F = np.array([(0, 2, 1), (0, 1, 3), (1, 2, 3), (0, 3, 2)])
    mid = {tuple(p): 4 + i for i, p in enumerate(PAIRS)}
    M = np.array([[mid[tuple(sorted((f[i], f[(i + 1) % 3])))] for i in range(3)] for f in F])
    tri = np.vstack([el[:, f] for f in F])
    m = np.vstack([el[:, f] for f in M])
    _, first, cnt = np.unique(np.sort(tri, 1), axis=0, return_index=True, return_counts=True)
    k = first[cnt == 1]
    tri, m = tri[k], m[k]
    p = X[tri]
    return tri, m, np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]) / 2, p.mean(1)


def bearing(srf, c, r, z, f, n):
    """Nodal forces of a cosine bearing pressure on the hole (centre c, radius r, z range), whose
    resultant is the in-plane force ``f``."""
    tri, m, A, g = srf[:4]
    d = g[:, :2] - c
    a = np.linalg.norm(A, axis=1)
    wall = (np.abs(np.linalg.norm(d, axis=1) - r) < 0.12 * r) & (g[:, 2] > z[0]) & (g[:, 2] < z[1]) & (np.abs(A[:, 2]) < 0.2 * a)
    u = np.asarray(f, float) / np.linalg.norm(f)
    p = np.maximum(d @ u / r, 0) * wall
    F = np.zeros((n, 3))
    for i in range(3):
        np.add.at(F, m[:, i], np.c_[(p * a / 3)[:, None] * d / r, 0 * p])
    # scale along f, then even out the small cross component left by the uneven mesh
    F *= np.linalg.norm(f) / (F[:, :2].sum(0) @ u)
    w = np.linalg.norm(F, axis=1)
    F[:, :2] += np.outer(w / w.sum(), np.asarray(f) - F[:, :2].sum(0))
    return F


def axial(srf, sel, fz, n):
    tri, m, A, g = srf[:4]
    a = np.linalg.norm(A, axis=1) * sel
    F = np.zeros((n, 3))
    for i in range(3):
        np.add.at(F[:, 2], m[:, i], a / 3 * fz / a.sum())
    return F


def case_forces(srf, axle, c, side, n):
    """One load case, unfactored: rod and coil-over on their holes (half per plate), the pivot's
    reaction shared by the two bushings so that forces and moments balance."""
    P = W.points(axle)
    rod, dam = np.array(c["rod_N"]), np.array(c["damper_N"])
    fz = side * W.SIDE * float(np.linalg.norm(rod))
    # through the clamped stacks: the rod end's ring (middle 12 mm) and the coil-over's 24 mm eye
    F = bearing(srf, P["rod"], W.ROD_STACK_OD / 2, (-W.ROD_END_W / 2, W.ROD_END_W / 2), rod[:2], n)
    F += bearing(srf, P["damper"], W.EYE_SLEEVE_OD / 2, (-12.0, 12.0), dam[:2], n)
    if fz:
        g = srf[3]
        on = (np.abs(np.linalg.norm(g[:, :2] - P["rod"], axis=1) - W.ROD_STACK_OD / 2) < 0.4) & (np.abs(g[:, 2]) < W.ROD_END_W / 2)
        F += axial(srf, on, fz, n)
    # bushings: centred at +-zb; the side load's moment is a couple between them, its thrust goes to a hub end
    zb = W.HUB_LEN / 2 - W.BUSH_LEN / 2
    if fz:
        g = srf[3]
        end = (g[:, 2] * -np.sign(fz) < -W.HUB_LEN / 2 + 0.05) & (np.linalg.norm(g[:, :2], axis=1) < W.HUB_OD[axle] / 2)
        F += axial(srf, end, -fz, n)
    X = srf[4]
    R = F.sum(0)
    M = np.cross(X, F).sum(0)
    for s in (1, -1):
        # forces f1 (at +zb), f2 (at -zb): f1 + f2 = -R; moments x: -zb (f1y - f2y) = -Mx; y: zb (f1x - f2x) = -My
        d = np.array([-M[1] / zb, M[0] / zb])
        f = (-R[:2] + s * d) / 2
        F += bearing(srf, np.zeros(2), W.HUB_ID / 2, sorted((s * (W.HUB_LEN / 2 - W.BUSH_LEN), s * W.HUB_LEN / 2)), f, n)
    return F


def deck(path, axle, X, el, cases, names, spc=None):
    L = ["SOL 101", "CEND", "SPC=1", "DISPLACEMENT(OPTI)=ALL", "SPCFORCE(OPTI)=ALL"]
    for i, k in enumerate(names, 1):
        L += [f"SUBCASE {i}", f"  LABEL={k}", f"  LOAD={100 + i}"]
    L.append("BEGIN BULK")
    L += [f"GRID,{i},,{p[0]:.5f},{p[1]:.5f},{p[2]:.5f}" for i, p in enumerate(X, 1)]
    L += ["CTETRA,%d,1,%d,%d,%d,%d,%d,%d,+\n+,%d,%d,%d,%d" % (i, *e) for i, e in enumerate(el + 1, 1)]
    L += ["PARAM,CHECKEL,NO", "PSOLID,1,1", T.card("MAT1", [1, E, None, NU, 7.85e-9])]
    # 3-2-1 supports on the hub's outer surface at mid-length (no load there): x y z / y z / z
    nc = el[:, :4].max() + 1
    q = X[:nc]
    pick = [int(np.argmin(np.linalg.norm(q - t, axis=1))) + 1 for t in
            ((-W.HUB_OD[axle] / 2, 0, 0), (W.HUB_OD[axle] / 2, 0, 0), (0, -W.HUB_OD[axle] / 2, 0))]
    L += spc or [f"SPC1,1,123,{pick[0]}", f"SPC1,1,23,{pick[1]}", f"SPC1,1,3,{pick[2]}"]
    for i, F in enumerate(cases, 1):
        for k in np.nonzero(np.abs(F).max(1) > 1e-6)[0]:
            L.append(f"FORCE,{100 + i},{k + 1},,1.0,{F[k, 0]:.5f},{F[k, 1]:.5f},{F[k, 2]:.5f}")
    L.append("ENDDATA")
    with open(path, "w") as f:
        f.write("\n".join(L) + "\n")
    return pick


def hot_spots(axle, X, S, srf):
    """Largest extrapolated principal stress at the weld toes round the hub and the rod bosses."""
    from scipy.spatial import cKDTree
    P, poly = W.points(axle), W.polyline(W.outline(axle))
    win = [W.polyline(w) for w in W.window(axle)]
    ns = np.unique(srf[0])
    h0, h1, t = W.GAP / 2, W.GAP / 2 + W.T_PLATE, W.T_PLATE
    out = {}
    for name, c, r, z in (("hub, outer weld", P["pivot"], W.HUB_OD[axle] / 2, h1), ("hub, inner side", P["pivot"], W.HUB_OD[axle] / 2, h0),
                          ("rod boss", P["rod"], W.BOSS_OD[axle] / 2, h0)):
        best = (0.0, 0.0, 0)
        for s in (1, -1):
            q = ns[np.abs(X[ns, 2] - s * z) < 0.02]
            tree = cKDTree(X[q, :2])
            for th in np.radians(np.arange(0, 360, 4)):
                e = np.array([np.cos(th), np.sin(th)])
                v = []
                for d in (0.4 * t, 1.0 * t):
                    p = c + (r + WELD_LEG + d) * e
                    if not W.inside(p, poly) or any(W.inside(p, w) for w in win):
                        break
                    dist, k = tree.query(p, k=4)
                    w = 1 / np.maximum(dist, 1e-3)
                    v.append(np.einsum("k,ckj->cj", w / w.sum(), S[:, q[k]]))
                if len(v) < 2:
                    continue
                hs = 1.67 * v[0] - 0.67 * v[1]
                # in-plane stress square to the toe (radial) and the largest in-plane principal within 60 deg of it
                rr = hs[:, 0] * e[0] ** 2 + hs[:, 1] * e[1] ** 2 + 2 * hs[:, 3] * e[0] * e[1]
                vm = np.sqrt(hs[:, 0] ** 2 - hs[:, 0] * hs[:, 1] + hs[:, 1] ** 2 + 3 * hs[:, 3] ** 2)
                i = int(vm.argmax())
                if vm[i] > best[0]:
                    best = (float(vm[i]), max(best[1], float(np.abs(rr).max())), int(np.degrees(th)))
                else:
                    best = (best[0], max(best[1], float(np.abs(rr).max())), best[2])
        out[name] = {"vm_MPa": round(best[0], 1), "across_toe_MPa": round(best[1], 1), "at_deg": best[2]}
    return out


def away(axle: str, X):
    """The nodes the plate figure covers, and every node's distance to the three eyes."""
    from scipy.spatial import cKDTree
    P = W.points(axle)
    r = {k: np.linalg.norm(X[:, :2] - P[k], axis=1) for k in P}
    far = (r["rod"] > W.BOLT / 2 + 3) & (r["damper"] > W.BOLT / 2 + 3) & (r["pivot"] > W.HUB_OD[axle] / 2 + WELD_LEG) & \
        ((r["rod"] > W.BOSS_OD[axle] / 2 + WELD_LEG) | (np.abs(X[:, 2]) > W.GAP / 2 + 1))
    # and the plates' free edge right up to the welds: a narrow or notched edge there is a real peak
    poly = W.polyline(W.outline(axle), 48)
    edge = (np.abs(X[:, 2]) > W.GAP / 2 - 0.02) & (np.abs(X[:, 2]) < W.GAP / 2 + W.T_PLATE + 0.02)
    edge[edge] = cKDTree(poly).query(X[edge, :2])[0] < 0.25
    far |= edge
    return far, r


def run(axle: str, size: float, nt: int):
    rd = os.path.join(RUN, f"ROCKER_{axle}_{size:g}")
    os.makedirs(rd, exist_ok=True)
    t0 = time.time()
    X, el = CU.mesh(axle, size, rd, os.path.join(W.BALANCIM, PART[axle] + ".STEP"))
    srf = (*surface(X, el), X)
    Ld = W.loads(axle)
    names, F = [], []
    for c in Ld["cases"]:
        for s in (0, 1, -1):
            names.append(f"z{c['travel_mm']:+.0f}{['', '_side+', '_side-'][s]}")
            F.append(W.SF * case_forces(srf, axle, c, s, len(X)))
    err = max(float(np.abs(f.sum(0)).max()) for f in F), max(float(np.abs(np.cross(X, f).sum(0)).max()) for f in F)
    path = os.path.join(rd, "rocker.fem")
    pick = deck(path, axle, X, el, F, names)
    t1 = time.time()
    T.run_optistruct(path, nt)
    disp = CU.read_disp(path[:-4] + ".disp", len(X))
    spc = T.read_opti(path[:-4] + ".spcf")
    react = max(float(np.abs(np.array(spc[i + 1].get(k, [0, 0, 0])[:3])).max()) for i in range(len(names)) for k in pick)
    S = np.array([CU.nodal_tensor(X, el, d[:, :3], E, NU) for d in disp])
    a, b, c_, d, e, f = np.moveaxis(S, 2, 0)
    VM = np.sqrt(0.5 * ((a - b) ** 2 + (b - c_) ** 2 + (c_ - a) ** 2) + 3 * (d * d + e * e + f * f))
    far, r = away(axle, X)
    hub = r["pivot"] < W.HUB_OD[axle] / 2 - 0.5
    corner = np.zeros(len(X), bool)
    corner[np.unique(el[:, :4])] = True
    vol = np.abs(np.einsum("ei,ei->e", X[el[:, 1]] - X[el[:, 0]], np.cross(X[el[:, 2]] - X[el[:, 0]], X[el[:, 3]] - X[el[:, 0]]))).sum() / 6

    def top(mask, cases=slice(None)):
        v = np.where(mask & corner, VM[cases].max(0), 0)
        k = int(v.argmax())
        return {"MPa": round(float(v[k]), 1), "at": X[k].round(1).tolist(), "case": names[int(VM[:, k].argmax())]}
    res = {"size_mm": size, "nodes": len(X), "tetras": len(el), "mass_with_stacks_kg": round(vol * 7.85e-6, 3), "loads": Ld, "SF": W.SF,
           "balance_error_N_Nmm": [round(v, 3) for v in err], "support_reaction_N": round(react, 2),
           "plates": top(far), "plates_no_side_load": top(far, slice(0, None, 3)), "hub_wall": top(hub), "weld_hot_spot": hot_spots(axle, X, S, srf),
           "peak_anywhere": top(corner), "max_displacement_mm": round(float(np.linalg.norm(disp[:, :, :3], axis=2).max()), 3)}
    rng = max(v["across_toe_MPa"] for v in res["weld_hot_spot"].values()) / W.SF
    res["fatigue"] = {"range_MPa": round(rng, 1), "FAT": FAT, "gamma": GAMMA, "swings_0_to_3g": int(round(2e6 * (FAT / (GAMMA * rng)) ** 3, -3))}
    np.savez_compressed(os.path.join(rd, "result.npz"), X=X, el=el, VM=VM)
    with open(os.path.join(rd, "result.json"), "w", encoding="utf-8") as fh:
        json.dump(res, fh, indent=1)
    print(f"{axle} {size:g} mm: {len(X)} nodes, mesh+loads {t1 - t0:.0f} s, rest {time.time() - t1:.0f} s")
    print(json.dumps({k: v for k, v in res.items() if k not in ("loads",)}))
    return res


def picture(axle: str, size: float, top: float = 210.0):
    """The highest von Mises of the cases (x SF) on the surface, the bolt stand-ins left grey."""
    z = np.load(os.path.join(RUN, f"ROCKER_{axle}_{size:g}", "result.npz"))
    X, el, vm = z["X"], z["el"], z["VM"].max(0)
    tri = surface(X, el)[0]
    x = np.clip(vm[tri].mean(1) / top, 0, 1)
    ramp = np.array([[40, 70, 160], [60, 160, 200], [120, 200, 110], [245, 210, 70], [215, 50, 40]], float)
    col = np.stack([np.interp(x, np.linspace(0, 1, 5), ramp[:, i]) for i in range(3)], 1)
    P, g = W.points(axle), X[tri].mean(1)
    stand_in = (np.abs(g[:, 2]) < W.GAP / 2) & ((np.linalg.norm(g[:, :2] - P["damper"], axis=1) < W.EYE_SLEEVE_OD / 2 + 0.2) |
                                                ((np.linalg.norm(g[:, :2] - P["rod"], axis=1) < W.ROD_STACK_OD / 2 + 0.2) &
                                                 (np.abs(g[:, 2]) < W.GAP / 2 - W.BOSS_LEN)))
    col[stand_in] = 170

    def R(right, up):
        r, u = T.unit(right), T.unit(up)
        return np.array([r, u, np.cross(r, u)])
    T.render(os.path.join(W.BALANCIM, f"{PART[axle]}_stress.png"), X, tri, col,
             [("side", R([1, 0, 0], [0, 1, 0])), ("isometric", R([0.8, 0.1, -0.6], [0.05, 1, 0.3])), ("from below", R([1, 0, 0], [0, 0, 1]))],
             f"{axle} rocker: highest von Mises, 3 g bump x {W.SF:g}; blue 0, green {top / 2:.0f}, red >= {top:.0f} MPa (yield)", px=0.22)


def bracket() -> dict:
    """The rear pivot bracket's results (``check_bracket.py``): the highest of its two meshes."""
    rs = [json.load(open(os.path.join(RUN, f"BRACKET_{s}", "result.json"), encoding="utf-8")) for s in ("3", "2.2")]
    out = {k: json.load(open(os.path.join(RUN, f"bracket_{k}.json"), encoding="utf-8")) for k in ("clearance", "frame", "joints")}
    out["mesh"] = [{k: r[k] for k in ("size_mm", "nodes", "tetras")} for r in rs]
    out["stress"] = {v: {n: [r["variants"][v]["pieces"][n]["MPa"] for r in rs] for n in q["pieces"]} for v, q in rs[0]["variants"].items()}
    out["toe"] = {v: {n: [r["variants"][v]["pieces"][n]["weld_toe_MPa"] for r in rs] for n in q["pieces"]} for v, q in rs[0]["variants"].items()}
    out["swings"] = {v: {n: min(r["variants"][v]["pieces"][n]["weld_swings"] for r in rs) for n in q["pieces"]} for v, q in rs[0]["variants"].items()}
    out["pivot_moves_mm"] = {v: q["pivot_moves_mm"] for v, q in rs[1]["variants"].items()}
    return out


def bracket_report(L: list):
    import rocker_bracket as K
    b = bracket()
    st, own = b["stress"], [n for n in b["stress"]["alone"] if not n.startswith("tube")]
    cols = ("alone", "one wheel, cross", "cross")

    def top(v, names):
        return max(max(st[v][n]) for n in names)
    names = {"Tabs": ["tab_rear", "tab_front"], "Boss": ["boss"], "Webs and end caps": [n for n in own if n[:3] in ("web", "cap")],
             "Saddle on tube V": ["saddle V"], "Saddle on tube T1": ["saddle T1"], "Frame tube V, 1.9 mm wall": ["tube V"],
             "Frame tube T1, 1.9 mm wall": ["tube T1"], "Frame tube D, 1.9 mm wall": ["tube D"]}
    od, wall, _ = K.CROSS
    lim = W.SY[K.FRAME_STEEL]
    L += ["", "## Rear pivot bracket", "",
          "`SUPORTE_BALANCIM_TRASEIRO_ESQ` (left) and `_DIR` (right: its mirror image, except that the frame's tube T1 leans 2.35° differently there, so its boss and saddle follow that tube; only the left one was simulated). Shape: `_gerador/rocker_bracket.py` (design_intent); "
          "checks: `_gerador/check_bracket.py`. AISI 1020, 0.57 kg each.", "",
          f"**The frame tubes at this node are taken as {K.FRAME_STEEL}** (yield {lim:.0f} MPa, handbook): the designer's choice of 2026-12-23 (design_intent), "
          "provisional until the whole geometry is done.", "",
          f"- **Two {K.T_TAB:g} mm tabs** hold the clamped sleeve. The rear one stands on a closed box of {K.T:g} mm webs and end caps, because the frame has "
          "no tube behind the node there.",
          f"- **Saddles** ({K.SADDLES['V'][0]:g} mm on tube V, {K.SADDLES['T1'][0]:g} mm on T1) spread the load. Without them the webs and the boss dented the 1.9 mm "
          "tube walls (741 MPa in V, 470 MPa in T1 on early runs).",
          "- **Pivot bolt:** M8 x 60 8.8 from the rear, two 1.6 mm washers under the head, into the front tab and boss, tapped M8 together (8.6 mm of thread).",
          "- **Welding order:** saddles, then the tabs, then the webs (bevelled, or 4 mm fillets), the two end caps last. Ream the tabs in line after welding.", "",
          "Tubes at the node: V runs down to the lower wishbone's node, T1 inboard and up, T2 to the main hoop, D forward.", "",
          "Highest von Mises stress, 3 g x 1.5, 3 mm or more from every joint line, highest of two meshes "
          f"({b['mesh'][0]['size_mm']:g} and {b['mesh'][1]['size_mm']:g} mm, OptiStruct):", "",
          "| | Limit | Bracket alone | With a cross tube, one wheel in bump | With a cross tube, both wheels |", "|---|---|---|---|---|"]

    def cell(v, limit=SY):
        return f"**{v:.0f}**" if v > limit else f"{v:.0f}"
    for k, n in names.items():
        q = lim if k.startswith("Frame") else SY
        L.append(f"| {k} | {q:.0f} | " + " | ".join(cell(top(v, n), q) for v in cols) + " |")
    toe, others = b["toe"], [n for n in own if n not in ("boss", "saddle T1")]
    L += ["| *Weld toes, hot spot:* boss to T1 saddle | 210 | " + " | ".join(" / ".join(cell(x) for x in toe[v]["saddle T1"]) for v in cols) + " |",
          "| *Weld toes, hot spot:* the bracket's other welds | 210 | " + " | ".join(cell(max(max(toe[v][n]) for n in others)) for v in cols) + " |",
          "| Full 0 to 3 g hits before a weld cracks (FAT 90, gamma 1.25) | - | " + " | ".join(f"{min(b['swings'][v][n] for n in own):,}" for v in cols) + " |"]
    fr = b["frame"]
    L += ["", "Bold: over the limit. **The bracket's plates pass on their own. The weld between boss and T1 saddle does not yet:** the two meshes "
          "disagree (both values shown), and the finer one is over the limit because tube T1 bends there. 4130 tubes do not help this weld (same stiffness). Settle it when the whole geometry is done. The hot "
          "spots on the tube walls are left out: the mesh is too coarse for 1.9 mm.", "",
          f"**The cross tube** (Ø {od:g} x {wall:g}) would join the left and right rear tabs behind the rockers. It is not drawn and, with 4130 tubes, not needed for "
          "the tubes; it would still relieve the weld and the node,"
          " and whether it fits depends on the differential, which has no CAD here.", "",
          "**In 1020 (210 MPa) the frame tubes would be over the limit whatever the bracket's shape.** The pivot sits 60 mm from the node, so the "
          "rocker's force bends the node. A beam model of all five tubes (far ends fixed / pinned) gives the same picture:", "",
          "| Tube, MPa (x 1.5) | Bracket alone | Cross tube, one wheel | Cross tube, both wheels |", "|---|---|---|---|"]
    L += [f"| {n} | " + " | ".join(" / ".join(cell(x, lim) for x in fr[v][n]) for v in cols) + " |" for n in fr["alone"]]
    L += ["", "The solid model leaves out tube T2 and D2, holds V, T1 and D near their next nodes, and does not draw the weld fillets. "
          "So its T1 figures at the node are probably high, and the beam model's low. Beside a weld 4130 can be softer than "
          f"its {lim:.0f} MPa, and that is where the tubes peak: confirm the value for the filler and process used.", "",
          "| Hand check, x 1.5 | Value | Limit |", "|---|---|---|"]
    L += [f"| {k} | {v[0]:.0f} {v[2]} | {v[1]:.0f} |" for k, v in b["joints"].items()]
    L += ["", "Smallest gaps over the full travel, mm (in brackets: the wheel travel): "
          + "; ".join(f"{k} {v[0]:g}" + (f" ({v[1]:+.0f})" if "frame" not in k and "leg" not in k else "") for k, v in b["clearance"]["gaps"].items())
          + ". The hub's gap is the bushing flange. The wishbone leg is taken as Ø 16, from 25 mm off its pivot; its own bracket sits on the same node and is not drawn yet.", "",
          "![rear pivot bracket](SUPORTE_BALANCIM_TRASEIRO_ESQ_stress.png)"]


def data(res, clr, J):
    """Everything ``build_rocker_deck.js`` needs, in one file."""
    out = {}
    for a in res:
        z = np.load(os.path.join(RUN, f"ROCKER_{a}_1.7", "result.npz"))
        X, nc = z["X"], z["el"][:, :4].max() + 1
        far, _ = away(a, X)
        far &= np.arange(len(X)) < nc
        R, o = W.frame(a)
        P = W.points(a)
        zb, cases = W.HUB_LEN / 2 - W.BUSH_LEN / 2, []
        for c in res[a]["1.7"]["loads"]["cases"]:
            rod, dam = np.array(c["rod_N"]) * W.SF, np.array(c["damper_N"]) * W.SF
            for s in (0, 1, -1):                                 # as case_forces, forces on the two bushings
                fz = s * W.SIDE * float(np.linalg.norm(rod))
                M = np.cross([*P["rod"], 0], [0, 0, fz])
                d = np.array([-M[1], M[0]]) / zb
                f = [((-(rod + dam)[:2] + k * d) / 2).round(0).tolist() for k in (1, -1)]
                cases.append({"travel": c["travel_mm"], "side": s, "rod": rod[:2].round(0).tolist(), "damper": dam[:2].round(0).tolist(),
                              "side_N": round(fz), "bush_plus_z": f[0], "bush_minus_z": f[1],
                              "plates_MPa": round(float(z["VM"][len(cases)][far].max()), 1)})
        out[a] = {"mesh": [{k: v for k, v in r.items() if k != "loads"} for r in res[a].values()], "loads": res[a]["1.7"]["loads"], "cases": cases,
                  "clearance": clr[a], "joints": J[a], "points": {k: v.round(3).tolist() for k, v in P.items()},
                  "eyes": {k: v.round(2).tolist() for k, v in W.eyes(a).items()}, "frame_rows": R.round(5).tolist(), "origin": o.round(3).tolist(),
                  "hub_od": W.HUB_OD[a], "boss_od": W.BOSS_OD[a], "rod_tube": W.ROD[a], "r_out": W.R_OUT[a]}
    out["bracket"] = bracket()
    with open(os.path.join(RUN, "rockers_report.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)


def report():
    sizes = ("3", "2.4", "1.7")
    L = ["# Suspension rockers: Xasis 35, front and rear", "",
         "Generated by `_gerador/check_rockers.py --report`. Shapes and joints: `_gerador/rocker_weldment.py` (every size is a "
         "design choice, design_intent); drawn by `_gerador/build_rockers.py`.", "",
         f"One construction for both axles: two {W.T_PLATE:g} mm laser-cut plates {W.GAP:g} mm apart, a welded hub tube with a flanged "
         "bushing in each end, two weld-on bosses at the rod eye; the rear also has a 3 mm web between the plates. AISI 1020. "
         "Left and right are the same part turned over.", "",
         "**Load:** 3 g at the wheel, anywhere from ride height to full bump, x 1.5, with 5 % of the rod force sideways (estimate). "
         "It is the worst of the eight load cases for both axles. Yield 210 MPa.", "",
         "| | Front | Rear |", "|---|---|---|"]
    res = {ax: {s: json.load(open(os.path.join(RUN, f"ROCKER_{ax}_{s}", "result.json"), encoding="utf-8")) for s in sizes} for ax in ("front", "rear")}
    clr = {ax: json.load(open(os.path.join(RUN, "clearance", ax + ".json"), encoding="utf-8")) for ax in res}
    J = {ax: W.joints(ax) for ax in res}
    ld = {ax: W.loads(ax) for ax in res}

    def row(name, f):
        L.append(f"| {name} | {f('front')} | {f('rear')} |")

    def worst(ax, f):
        return max(f(r) for r in res[ax].values())
    P = {ax: W.points(ax) for ax in res}
    row("Rod", lambda a: "pullrod on the UCA" if a == "front" else "pushrod on the UCA")
    row("Rod arm / damper arm, mm", lambda a: f"{np.linalg.norm(P[a]['rod']):.1f} / {np.linalg.norm(P[a]['damper']):.1f}")
    row("Motion ratio at ride / +18 / +36 mm", lambda a: " / ".join(f"{c['motion_ratio']:.3f}" for c in ld[a]["cases"]))
    for k, n in (("rod", "Rod"), ("damper", "Coil-over"), ("pivot", "Pivot")):
        row(f"{n} force, 3 g, no factor, N", lambda a, k=k: f"{J[a]['forces_with_SF_N'][k] / W.SF:.0f}")
    stack = (np.pi / 4 * ((W.ROD_STACK_OD ** 2 - W.BOLT ** 2) * (W.GAP - 2 * W.BOSS_LEN) + (W.EYE_SLEEVE_OD ** 2 - W.BOLT ** 2) * W.GAP)) * 7.85e-6
    row("Mass, kg", lambda a: f"{res[a]['1.7']['mass_with_stacks_kg'] - stack:.2f}")
    row("Highest stress in the plates, MPa (limit 210)", lambda a: f"**{worst(a, lambda r: r['plates']['MPa']):.0f}**")
    row("In the hub tube, MPa (210)", lambda a: f"{worst(a, lambda r: r['hub_wall']['MPa']):.0f}")
    row("At the weld toes, hot spot, MPa (210)", lambda a: f"{worst(a, lambda r: max(max(v['vm_MPa'], v['across_toe_MPa']) for v in r['weld_hot_spot'].values())):.0f}")
    row("Swings 0 to 3 g before a weld crack (FAT 90, gamma 1.25)", lambda a: f"{min(r['fatigue']['swings_0_to_3g'] for r in res[a].values()):,}")
    L += ["", "The plate figure covers all free edges, but not the bolt holes: there the plates reach 162 MPa (front) and 203 MPa (rear, "
          "coil-over eye) on the runs of 2026-12-23. Red inside the eyes in the pictures is the stand-in for the clamped bolt; the "
          "bolts are checked by hand below."]
    L += ["", "Three mesh sizes (3.0 / 2.4 / 1.7 mm); the table has the highest of the three. Plates: "
          + "; ".join(f"{a} {' / '.join(format(r['plates']['MPa'], '.0f') for r in res[a].values())} MPa" for a in res) + ".", "",
          f"![front]({PART['front']}_stress.png)", "", f"![rear]({PART['rear']}_stress.png)", "", "## Joints (hand checks, x 1.5)", ""]
    for a in res:
        L += [f"**{a.capitalize()}** (rod {J[a]['rod_length_mm']} mm between eyes)", "", "| | Value | Limit | Used |", "|---|---|---|---|"]
        L += [f"| {k} | {v['value']:g} {v['unit']} | {v['limit']:g} | {v['use_pct']} % |" for k, v in J[a]["checks"].items()] + [""]
    L += ["4130N yield, bushing pressure and FAT class are handbook / catalogue values: confirm on the supplier's sheet. The rod-end "
          f"itself must be rated for at least {max(J[a]['forces_with_SF_N']['rod'] for a in J) / 1000:.1f} kN static.", "",
          "## Clearances (mm, smallest over the travel, real CAD surfaces)", "",
          "From the coil-over fully extended (wheel hanging) to fully compressed. In brackets: the wheel travel where it happens.", "",
          "| | Front | Rear |", "|---|---|---|"]
    row("Coil-over end stops at wheel travel", lambda a: f"{clr[a]['stops_mm'][0]:+.0f} / {clr[a]['stops_mm'][1]:+.0f}")
    for k in clr["front"]:
        if k != "stops_mm":
            row(k.capitalize(), lambda a, k=k: f"{clr[a][k][0]:g} ({clr[a][k][1]:+.0f})" if k in clr[a] else "-")
    bracket_report(L)
    R, _ = W.frame("rear")
    q = max((c for c in ld["rear"]["cases"]), key=lambda c: np.linalg.norm(c["pivot_N"]))
    fp = -np.array(q["pivot_N"]) @ R
    e = W.eyes("rear")
    fd = float(np.linalg.norm(q["damper_N"])) * W.unit(e["damper_chassis"] - e["rocker_damper"])
    L += ["", "## What the frame must take at the rear", "",
          "Left side, 3 g, no factor, chassis frame (X right, Y rearward, Z down):", "",
          "| Point | At (mm) | Force on the frame (N) |", "|---|---|---|",
          f"| Rocker pivot | {', '.join(f'{v:.1f}' for v in e['rocker_pivot'])} | {', '.join(f'{v:.0f}' for v in fp)} |",
          f"| Coil-over chassis eye | {', '.join(f'{v:.1f}' for v in e['damper_chassis'])} | {', '.join(f'{v:.0f}' for v in fd)} |", ""]
    L += ["## Not designed or not checked", "",
          "- **The rear frame node** is provisional: tubes in 4130, no cross tube. The weld from the bracket's boss to tube T1 is not shown to pass yet.",
          "- Both axles' coil-over chassis brackets. The team's front support no "
          "longer meets the coil-over: its eye is 30 mm further outboard.",
          "- The front tabs need 25 mm between the plates, so they are new (`ABA_BALANCIM_4MM`), wider apart than the team's; trim them "
          "to the tube at welding.",
          "- The rear coil-over against the differential and chain: no CAD of them exists here. With the repo's estimated box it "
          "clashes by 96 mm.",
          "- The upper wishbone under the rod force, and the rod's bracket on it.",
          "- The front frame tubes, and the shock load when the coil-over bottoms out.", ""]
    with open(os.path.join(W.BALANCIM, "ROCKERS.md"), "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(L))
    for a in res:
        picture(a, 1.7)
    data(res, clr, J)
    print("wrote BALANCIM/ROCKERS.md")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("axle", nargs="*")
    ap.add_argument("--size", type=float, default=1.8)
    ap.add_argument("--nt", type=int, default=6)
    ap.add_argument("--report", action="store_true")
    a = ap.parse_args()
    if a.report:
        report()
        sys.exit(0)
    for ax in a.axle or ("front", "rear"):
        run(ax, a.size, a.nt)
