r"""
Check the fabricated uprights drawn by ``build_upright.py``.

``--fit``  the joined solid (``MANGAS\UPRIGHT_<cid>.STL``) must stay inside the space the topology
           optimisation was allowed to use (``TO\ESPACO_PROJETO`` + ``TO\NAO_PROJETO``: rim, link
           sweeps, rod ends, caliper, hub nut / CV joint), sampled on a fine grid; lists what sticks
           out, and draws ``MANGAS\UPRIGHT_<cid>.png``.
``--fea``  linear static run in OptiStruct on a second-order tetra mesh of the same solid
           (HyperMesh batch), all nine cases, with the supports and loads of ``to_run.py``.

Usage:  python check_upright.py [--fit] [--fea] [--report] [--corners FL RL] [--size 3.0] [--nt 8]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import to_run as T  # noqa: E402
import upright_weldment as U  # noqa: E402

FOLDER = os.path.dirname(HERE)
MANGAS = os.path.join(FOLDER, "MANGAS")
TO = os.path.join(FOLDER, "TO")
RUN = os.path.join(TO, "run")                 # solver files: git-ignored
HMBATCH = r"C:\Program Files\Altair\2026.1\hwdesktop\hw\bin\win64\hmbatch.exe"
HM_TEMPLATE = "C:/Program Files/Altair/2026.1/hwdesktop/templates/feoutput/optistruct/optistruct"


def part_stl(cid):
    """The part's triangles in the chassis frame."""
    t = T.read_stl(os.path.join(MANGAS, f"UPRIGHT_{cid}.STL"))
    return U.Frame(cid).to_chassis(t.reshape(-1, 3)).reshape(-1, 3, 3)


def fit(cid: str, h: float = 1.0) -> list[dict]:
    p = part_stl(cid)
    lo = np.floor(p.reshape(-1, 3).min(0)) - 2 * h
    shape = tuple(int(v) for v in np.ceil((p.reshape(-1, 3).max(0) + 2 * h - lo) / h))
    a = T.voxelize(p, lo, shape, h)
    ok = T.voxelize(T.read_stl(os.path.join(TO, f"ESPACO_PROJETO_{cid}.STL")), lo, shape, h)
    ok |= T.voxelize(T.read_stl(os.path.join(TO, f"NAO_PROJETO_{cid}.STL")), lo, shape, h)
    depth = ndimage.distance_transform_edt(~ok) * h
    out = a & ~ok
    lab, n = ndimage.label(out, np.ones((3, 3, 3)))
    rows = []
    for i in range(1, n + 1):
        idx = np.argwhere(lab == i)
        q = U.Frame(cid).to_local(lo + (idx + 0.5) * h)
        rows.append({"vol_mm3": len(idx) * h ** 3, "depth_mm": float(depth[lab == i].max()),
                     "min": q.min(0).round(1).tolist(), "max": q.max(0).round(1).tolist()})
    rows.sort(key=lambda r: -r["vol_mm3"])
    # how near the metal comes to each link's axis, over its whole sweep (the space kept 14 mm)
    c = U.DS["corners"][cid]
    P = lo + (np.argwhere(a & ~ndimage.binary_erosion(a)) + 0.5) * h
    gaps = {}
    for k in c["keepouts"]:
        t, r, L = T.axis_coords(P, k["a"], k["b"])
        m = (t > 0) & (t < L)
        n = k["name"].rsplit("_", 1)[0]
        gaps[n] = min(gaps.get(n, 99.0), float(r[m].min()) if m.any() else 99.0)
    ears = lo + (np.argwhere(T.voxelize(T.read_stl(os.path.join(TO, f"NAO_PROJETO_{cid}.STL")), lo, shape, h)) + 0.5) * h
    base = {}
    for k in c["keepouts"]:
        t, r, L = T.axis_coords(ears, k["a"], k["b"])
        m = (t > 0) & (t < L)
        n = k["name"].rsplit("_", 1)[0]
        base[n] = min(base.get(n, 99.0), float(r[m].min()) if m.any() else 99.0)
    print(f"{cid}: closest to the links' axes over their sweep, mm (the fixed ears alone):",
          {k: (round(v, 1), round(base[k], 1)) for k, v in gaps.items()})
    print(f"{cid}: {a.sum() * h ** 3 / 1000:.1f} cm3, {out.sum() * h ** 3:.0f} mm3 outside the allowed space")
    for r in rows[:14]:
        if r["depth_mm"] > 0.6:
            print(f"   {r['vol_mm3']:7.0f} mm3, {r['depth_mm']:4.1f} deep, s f v {r['min']} .. {r['max']}")
    return rows


def picture(cid: str):
    t = part_stl(cid)
    v = t.reshape(-1, 3)
    tri = np.arange(len(v)).reshape(-1, 3)
    T.render(os.path.join(MANGAS, f"UPRIGHT_{cid}.png"), v, tri, np.tile([165.0, 185, 210], (len(tri), 1)),
             T.views_for(cid), f"Xasis 35 {cid} upright, fabricated", px=0.45)


# ----------------------------------------------------------------------------- static run
def mesh(cid: str, size: float, rd: str, step: str | None = None):
    """Second-order tetra mesh of the joined solid's STEP; nodes (upright frame, mm), elements."""
    import shutil
    shutil.copyfile(step or os.path.join(MANGAS, f"UPRIGHT_{cid}.STEP"), os.path.join(rd, "part.step"))
    tcl = f"""*geomimport "auto_detect" "part.step" "CleanupTol=-0.01" "TargetUnits=Scale: 1.0"
*createmark solids 1 all
puts "SOLIDS [hm_marklength solids 1]"
*createstringarray 3 "pars: post_cln fix_comp_bdr" "tet: 99 1.3 2 0 0.8" "2d: 1 0 1 {size} {size / 5} 25 1"
*tetmesh solids 1 1 elements 0 -1 1 3
*createmark elems 1 "by config" 204
puts "TET4 [hm_marklength elems 1]"
*createstringarray 1 "HMBOMCOMMENTS_XML"
*feoutputwithdata "{HM_TEMPLATE}" "mesh.fem" 1 0 1 1 1
exit
"""
    with open(os.path.join(rd, "mesh.tcl"), "w") as f:
        f.write(tcl)
    if os.path.exists(os.path.join(rd, "mesh.fem")):
        os.remove(os.path.join(rd, "mesh.fem"))
    r = subprocess.run([HMBATCH, "-tcl", "mesh.tcl"], cwd=rd, capture_output=True, text=True, errors="replace")
    print("  HyperMesh:", " ".join(x for x in r.stdout.splitlines() if x.startswith(("SOLIDS", "TET"))), flush=True)
    nid, xyz, el = [], [], []

    def num(t):
        t = t.strip()
        for i in range(1, len(t)):
            if t[i] in "+-" and t[i - 1] not in "eE+-":
                return float(t[:i] + "e" + t[i:])
        return float(t)
    L = open(os.path.join(rd, "mesh.fem"), errors="replace").read().splitlines()
    i = 0
    while i < len(L):
        ln = L[i]
        if ln.startswith("GRID"):
            nid.append(int(ln[8:16]))
            xyz.append([num(ln[24:32]), num(ln[32:40]), num(ln[40:48])])
        elif ln.startswith("CTETRA"):
            el.append([int(ln[k:k + 8]) for k in range(24, 56, 8)])
        i += 1
    if not el:
        raise RuntimeError(f"{cid}: no tetra mesh:\n{r.stdout[-1500:]}")
    nid, xyz, el = np.array(nid), np.array(xyz), np.array(el)
    order = np.argsort(nid)
    el = order[np.searchsorted(nid[order], el)]
    used = np.unique(el)
    m = np.full(len(nid), -1)
    m[used] = np.arange(len(used))
    X, el = xyz[used], m[el]
    # mid-side nodes: second-order elements bend correctly with one element through a plate
    pairs = np.array([(0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3)])
    e = np.sort(el[:, pairs].reshape(-1, 2), 1)
    ue, inv = np.unique(e, axis=0, return_inverse=True)
    return np.vstack([X, X[ue].mean(1)]), np.hstack([el, len(X) + inv.reshape(-1, 6)])


def ties(cid: str, X: np.ndarray) -> dict:
    """Nodes on each hole's wall (upright frame)."""
    d = U.definition(cid)
    J, F = d["joints"], d["frame"]
    dj = U.DS["corners"][cid]["joints"]

    def wall(a, b, r):
        t, rr, L = T.axis_coords(X, a, b)
        return np.nonzero((t > -0.3) & (t < L + 0.3) & (np.abs(rr - r) < 0.25))[0]
    out, ctr = {}, {}
    for jn, vs in (("LBJ", [d["lbj_ears"]["upper"]["v"], d["lbj_ears"]["lower"]["v"]]), ("LINK", d["link_ears_v"])):
        for i, v in enumerate(vs, 1):
            c = np.array([J[jn][0], J[jn][1], v])
            h = np.array([0, 0, U.T_EAR / 2])
            out[f"{jn}_EAR{i}"], ctr[f"{jn}_EAR{i}"] = wall(c - h, c + h, 4.0), c
    if d["ubj"] == "stud":
        e = dj["UBJ"]["ears"][0]
        out["UBJ"] = wall(F.to_local(e["a"]), F.to_local(e["b"]), 5.0)
    else:
        for i, e in enumerate(dj["UBJ"]["ears"], 1):
            a, b = F.to_local(e["a"]), F.to_local(e["b"])
            out[f"UBJ_EAR{i}"], ctr[f"UBJ_EAR{i}"] = wall(a, b, 4.0), (a + b) / 2
    s0, s1 = d["ring"]["seat"]
    out["BEARING"] = wall([s0, 0, 0], [min(s1, d["ring"]["s"][1]), 0, 0], d["ring"]["bore"])
    for i, (f, v) in enumerate(d["lugs"], 1):
        out[f"CALIPER{i}"] = wall([d["lug_s"][0], f, v], [d["lug_s"][1], f, v], 2.5)
    for k, v in out.items():
        if len(v) < 8:
            raise RuntimeError(f"{cid}: only {len(v)} nodes on the wall of {k}")
    return out, ctr


def deck(path, cid, X, el, sets, ctr, setup):
    """SOL 101 deck in the chassis frame: the same supports, bolts and loads as ``to_run.py``."""
    s, c = setup["corners"][cid], U.DS["corners"][cid]
    F = U.Frame(cid)
    XC = F.to_chassis(X)
    mat, sf = setup["materials"][setup["material"]], setup["safety_factor"]
    cases = list(s["cases"])
    n = len(X)
    ids, extra = {}, []

    def node(name, p):
        ids[name] = n + len(extra) + 1
        extra.append(np.asarray(p, float))
    for jn, j in c["joints"].items():
        node(jn, j["centre"])
    for k, p in ctr.items():
        node(k, F.to_chassis(p))
    node("BEARING", s["bearing_centre"])
    a0 = s["cases"][cases[0]]["applied_unfactored"]
    node("CALIPER1", a0["caliper_bolt_1"]["point"])
    node("CALIPER2", a0["caliper_bolt_2"]["point"])
    L = ["SOL 101", "CEND", "SPC=1", "DISPLACEMENT(OPTI)=ALL", "SPCFORCE(OPTI)=ALL"]
    allc = [(k, sf) for k in cases] + [(setup["stiffness_case"], 1.0)]
    for i, (k, f) in enumerate(allc, 1):
        L += [f"SUBCASE {i}", f"  LABEL={k} x{f}", f"  LOAD={100 + i}"]
    L.append("BEGIN BULK")
    grounds = {}
    for sp in s["supports"]:
        if "direction" in sp:
            jn = sp["name"].split(",")[0].split(" ")[0]
            g = f"{jn}_G{len(grounds.setdefault(jn, [])) + 1}"
            node(g, np.asarray(sp["point"]) + T.ROD_MM * T.unit(sp["direction"]))
            grounds[jn].append(ids[g])
    for i, p in enumerate(np.vstack([XC, extra]), 1):
        L.append(f"GRID,{i},,{p[0]:.5f},{p[1]:.5f},{p[2]:.5f}")
    for i, e in enumerate(el + 1, 1):
        L.append("CTETRA,%d,1,%d,%d,%d,%d,%d,%d,+\n+,%d,%d,%d,%d" % (i, *e))
    L += ["PARAM,CHECKEL,NO", "PSOLID,1,1"]           # a few sliver tetras; counted and reported below
    L.append(T.card("MAT1", [1, mat["E_GPa"] * 1000.0, None, float(mat["nu"]), mat["rho"] * 1e-12]))
    rid = 10_000_000
    for jn, j in c["joints"].items():
        ears = [k for k in ctr if k.startswith(jn + "_")]
        if not ears:
            rid += 1
            L.append(T.card("RBE2", [rid, ids[jn], 123, *[int(k) + 1 for k in sets[jn]]]))
            continue
        ax = T.unit(np.asarray(extra[ids[ears[1]] - n - 1]) - extra[ids[ears[0]] - n - 1])
        v = T.unit(np.cross(ax, [1.0, 0, 0] if abs(ax[0]) < 0.9 else [0, 1.0, 0]))
        for k in ears:
            rid += 1
            L.append(T.card("RBE2", [rid, ids[k], 123456, *[int(q) + 1 for q in sets[k]]]))
            rid += 1
            L.append(T.card("CBAR", [rid, 3, ids[k], ids[jn], *[float(x) for x in v]]))
    D = 8.0
    A, I = math.pi * D ** 2 / 4, math.pi * D ** 4 / 64
    L.append(T.card("PBAR", [3, 1, A, I, I, 2 * I]))
    for k in ("BEARING", "CALIPER1", "CALIPER2"):
        rid += 1
        L.append(T.card("RBE3", [rid, None, ids[k], 123456, 1.0, 123, *[int(q) + 1 for q in sets[k]]]))
    L.append(f"SPC1,1,123,{ids['UBJ']}")
    L.append(T.card("PROD", [4, 1, T.ROD_AREA_MM2, 0.0]))
    for jn, gs in grounds.items():
        for g in gs:
            rid += 1
            L += [T.card("CROD", [rid, 4, ids[jn], g]), f"SPC1,1,123456,{g}"]
    for i, (k, f) in enumerate(allc, 1):
        ap = s["cases"][k]["applied_unfactored"]
        b = ap["bearing_seat"]
        L.append(T.card("FORCE", [100 + i, ids["BEARING"], 0, 1.0, *[f * float(x) for x in b["force_N"]]]))
        L.append(T.card("MOMENT", [100 + i, ids["BEARING"], 0, 1.0, *[f * float(x) for x in b["moment_Nmm"]]]))
        for q, nm in (("caliper_bolt_1", "CALIPER1"), ("caliper_bolt_2", "CALIPER2")):
            if any(abs(x) > 1e-9 for x in ap[q]["force_N"]):
                L.append(T.card("FORCE", [100 + i, ids[nm], 0, 1.0, *[f * float(x) for x in ap[q]["force_N"]]]))
    L.append("ENDDATA")
    with open(path, "w", encoding="ascii") as f:
        f.write("\n".join(L) + "\n")
    return ids, grounds, [k + ("" if f != 1.0 else " (unfactored)") for k, f in allc]


def read_disp(path, n):
    """OPTI displacement file -> (subcases, n, 6)."""
    out, cur = [], None
    with open(path) as f:
        for ln in f:
            if ln.startswith("$SUBCASE"):
                cur = np.zeros((n, 6))
                out.append(cur)
            elif cur is not None:
                p = ln.split()
                if len(p) >= 4 and p[0].isdigit():
                    cur[int(p[0]) - 1, :len(p) - 1] = [float(x) for x in p[1:7]]
    return np.array(out)


def quality(c):
    """Inradius / longest edge of tetras with corners c (n, 4, 3); a regular one has 0.204."""
    a, b, d = c[:, 1] - c[:, 0], c[:, 2] - c[:, 0], c[:, 3] - c[:, 0]
    V6 = np.abs(np.einsum("ei,ei->e", a, np.cross(b, d)))
    ar = sum(np.linalg.norm(np.cross(p, q), axis=1) for p, q in ((a, b), (b, d), (a, d), (b - a, d - a)))
    lmax = np.max([np.linalg.norm(c[:, i] - c[:, j], axis=1) for i in range(4) for j in range(i)], 0)
    return V6 / ar / lmax


def nodal_tensor(X, el, u, E, nu):
    """Stress (xx, yy, zz, xy, yz, zx) at the corner nodes (tensors averaged over the elements that meet there),
    from the displacements: surface values, so the bending of a thin plate is not missed."""
    c = X[el]                                                   # ne, 10, 3
    corners = np.eye(4)
    pairs = [(0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3)]
    dL = np.vstack([-np.ones(3), np.eye(3)])                    # dL_i / d(xi)
    lam, mu = E * nu / ((1 + nu) * (1 - 2 * nu)), E / (2 * (1 + nu))
    good = quality(c[:, :4]) > 0.02                              # leave slivers out of the averages
    el, c = el[good], c[good]
    S = np.zeros((len(X), 6))
    cnt = np.zeros(len(X))
    for q in range(4):
        l = corners[q]
        dN = np.zeros((10, 3))
        for i in range(4):
            dN[i] = (4 * l[i] - 1) * dL[i]
        for k, (i, j) in enumerate(pairs):
            dN[4 + k] = 4 * (l[i] * dL[j] + l[j] * dL[i])
        J = np.einsum("nk,enj->ekj", dN, c)
        G = np.linalg.solve(J, np.broadcast_to(dN.T, (len(el), 3, 10)))     # e, 3, 10
        H = np.einsum("ein,enj->eij", G, u[el])
        eps = (H + H.transpose(0, 2, 1)) / 2
        s = 2 * mu * eps + lam * np.trace(eps, axis1=1, axis2=2)[:, None, None] * np.eye(3)
        v = np.stack([s[:, 0, 0], s[:, 1, 1], s[:, 2, 2], s[:, 0, 1], s[:, 1, 2], s[:, 0, 2]], 1)
        np.add.at(S, el[:, q], v)
        np.add.at(cnt, el[:, q], 1)
    ok = cnt > 0
    S[ok] /= cnt[ok, None]
    return S


def nodal_stress(X, el, u, E, nu):
    """Von Mises of ``nodal_tensor``; 0 at the mid-side nodes."""
    a, b, c_, d, e, f = nodal_tensor(X, el, u, E, nu).T
    return np.sqrt(0.5 * ((a - b) ** 2 + (b - c_) ** 2 + (c_ - a) ** 2) + 3 * (d * d + e * e + f * f))


def static(cid: str, size: float, nt: int) -> dict:
    from scipy.spatial import cKDTree
    setup = json.load(open(os.path.join(TO, "to_setup.json"), encoding="utf-8"))
    rd = os.path.join(RUN, f"PART_{cid}")
    os.makedirs(rd, exist_ok=True)
    t0 = time.time()
    X, el = mesh(cid, size, rd)
    t1 = time.time()
    q = quality(X[el[:, :4]])
    if (q < 1e-3).sum() > 5:
        k = X[el[q < 1e-3][:, :4]].mean(1)
        raise RuntimeError(f"{cid}: {(q < 1e-3).sum()} flat tetras (a film in the CAD?), s f v {k.min(0).round(1)} .. "
                           f"{k.max(0).round(1)}")
    sets, ctr = ties(cid, X)
    path = os.path.join(rd, f"part_{cid}.fem")
    ids, grounds, names = deck(path, cid, X, el, sets, ctr, setup)
    T.run_optistruct(path, nt)
    t2 = time.time()
    mat = setup["materials"][setup["material"]]
    XC = U.Frame(cid).to_chassis(X)
    vol = np.abs(np.einsum("ei,ei->e", XC[el[:, 1]] - XC[el[:, 0]],
                           np.cross(XC[el[:, 2]] - XC[el[:, 0]], XC[el[:, 3]] - XC[el[:, 0]]))).sum() / 6
    disp = read_disp(path[:-4] + ".disp", max(ids.values()))
    spcf = T.read_opti(path[:-4] + ".spcf")
    far = cKDTree(X[np.concatenate(list(sets.values()))]).query(X)[0] > 3.0
    res = {"nodes": len(X), "tetras": len(el), "size_mm": size, "slivers": int((q < 0.02).sum()), "mass_kg": round(vol * mat["rho"] * 1e-9, 3), "cases": {}}
    VM = []
    s = setup["corners"][cid]
    for i, nm in enumerate(names):
        vm = nodal_stress(XC, el, disp[i][:len(X), :3], mat["E_GPa"] * 1000.0, mat["nu"])
        VM.append(vm)
        hot = [k for k in np.argsort(-np.where(far, vm, 0))[:400]]
        spots = []
        for k in hot:                                             # the highest separate spots
            if all(np.linalg.norm(X[k] - X[q]) > 12 for q in spots):
                spots.append(k)
            if len(spots) == 4:
                break
        err = 0.0
        if nm in s["cases"]:
            for k in ("UBJ", "LBJ", "LINK"):
                f = sum(np.array(spcf[i + 1].get(g, [0, 0, 0])[:3]) for g in grounds.get(k, [ids[k]]))
                err = max(err, float(np.abs(f - setup["safety_factor"] *
                                            np.array(s["cases"][nm]["expected_reactions_unfactored_N"][k])).max()))
        r = disp[i][ids["BEARING"] - 1][3:]
        res["cases"][nm] = {"vm_max": round(float(vm.max()), 1), "vm_max_away": round(float(vm[far].max()), 1),
                            "vm_p999": round(float(np.percentile(vm[far], 99.9)), 1),
                            "camber_deg": round(math.degrees(r[1]), 4), "toe_deg": round(math.degrees(r[2]), 4),
                            "reaction_error_N": round(err, 1),
                            "spots": [[round(float(vm[k]), 0), *X[k].round(0).tolist()] for k in spots]}
    np.savez_compressed(os.path.join(rd, "result.npz"), X=X, el=el, VM=np.array(VM), names=names)
    json.dump(res, open(os.path.join(rd, "result.json"), "w"), indent=1)
    print(f"{cid}: {len(X)} nodes, {len(el)} tetras ({res['slivers']} slivers), {res['mass_kg']} kg; mesh {t1 - t0:.0f} s, solve {t2 - t1:.0f} s, "
          f"post {time.time() - t2:.0f} s")
    for k, v in res["cases"].items():
        print(f"  {k:38s} vm {v['vm_max']:6.1f}  away {v['vm_max_away']:6.1f}  p99.9 {v['vm_p999']:6.1f}  "
              f"camber {v['camber_deg']:+.4f}  toe {v['toe_deg']:+.4f}  err {v['reaction_error_N']}  "
              + " ".join(str(tuple(int(x) for x in q)) for q in v["spots"]))
    return res


def stress_picture(cid: str, top: float = 210.0):
    """The highest von Mises of the eight factored cases, on the surface."""
    z = np.load(os.path.join(RUN, f"PART_{cid}", "result.npz"))
    X, el, vm = z["X"], z["el"], z["VM"][:8].max(0)
    faces = np.vstack([el[:, k] for k in ([0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2])])
    _, first, cnt = np.unique(np.sort(faces, 1), axis=0, return_index=True, return_counts=True)
    tri = faces[first[cnt == 1]]
    x = np.clip(vm[tri].mean(1) / top, 0, 1)
    ramp = np.array([[40, 70, 160], [60, 160, 200], [120, 200, 110], [245, 210, 70], [215, 50, 40]], float)
    col = np.stack([np.interp(x, np.linspace(0, 1, 5), ramp[:, i]) for i in range(3)], 1)
    T.render(os.path.join(MANGAS, f"UPRIGHT_{cid}_stress.png"), U.Frame(cid).to_chassis(X), tri, col, T.views_for(cid),
             f"{cid}: highest von Mises over the eight cases x 1.5; blue 0, green {top / 2:.0f}, red >= {top:.0f} MPa", px=0.45)


PIECES = {                                                      # stock, by piece
    "web": "3 mm sheet, folded", "flange": "3 mm sheet, folded", "ear": "6 mm plate", "arm": "4 mm sheet",
    "caliper": "10 mm plate", "bearing": "turned ring", "boss": "turned, Ø 30 bar", "ring_plate_1": "4 mm sheet",
    "ring_plate_2": "3 mm sheet"}


def report():
    """``MANGAS\\UPRIGHTS.md`` from the last runs."""
    setup = json.load(open(os.path.join(TO, "to_setup.json"), encoding="utf-8"))
    cuts = json.load(open(os.path.join(MANGAS, "uprights.json"), encoding="utf-8"))
    res = {c: json.load(open(os.path.join(RUN, f"PART_{c}", "result.json"))) for c in ("FL", "RL")}
    top = os.path.join(TO, "run")
    fat = {c: json.load(open(os.path.join(top, f"fatigue_{c}.json"))) for c in res}
    bolt = json.load(open(os.path.join(top, "fasteners.json")))
    ear = json.load(open(os.path.join(top, "ear.json")))["mesh"]
    lim, cam, sf = setup["stress_limit_MPa"], setup["camber_max_deg"], setup["safety_factor"]
    stiff = setup["stiffness_case"] + " (unfactored)"
    L = ["# Fabricated uprights: Xasis 35", "",
         "Generated by `_gerador/check_upright.py --report`. The topology optimisation's shape "
         "(`TO/TO_RESULT.md`) redrawn as folded sheet, plates and turned pieces, to be TIG welded in "
         f"{setup['material']}. Every size is a design choice (design_intent). Definition: "
         "`_gerador/upright_weldment.py`; built in SolidWorks by `build_upright.py`.", "",
         "**Status: a checked design, not a released one.** Pictures of every run: `UPRIGHT_SIMULATIONS.pptx`. See the open points at the end before cutting metal.", "",
         "## Files (`MANGAS/`)", "",
         "- `UPRIGHT_<FL|FR|RL|RR>.SLDPRT`: one body per piece, native features. Part axes: X outboard along the "
         "spindle (the bearing axis), Y rearward (left) / forward (right), Z up; origin at the wheel centre.",
         "- `UPRIGHT_<FL|RL>.STEP` / `.STL`: the pieces joined into one solid, for analysis.",
         "- `MONT_UPRIGHTS.SLDASM`: the four on the car's points, with wheels, wishbones, links and the left brakes.", "",
         "## Result", "",
         "| | Front | Rear | Limit |", "|---|---|---|---|",
         "| Mass, each | " + " | ".join(f"{res[c]['mass_kg']:.2f} kg" for c in res) + " | - |",
         "| Worst von Mises, loads x " + f"{sf} | " + " | ".join(
             "{:.0f} MPa ({})".format(*max((v["vm_max_away"], k) for k, v in res[c]["cases"].items())) for c in res)
         + f" | {lim:.0f} MPa |",
         "| Camber change, 1.5 g cornering, unfactored | " + " | ".join(
             f"{abs(res[c]['cases'][setup['stiffness_case']]['camber_deg']) / sf:.3f}°" for c in res) + f" | {cam:.2f}° |",
         "| Toe change, same case, per side | " + " | ".join(
             f"{abs(res[c]['cases'][stiff]['toe_deg']):.3f}°" for c in res) + " | none set |",
         "| Joint forces vs the load study, worst difference | " + " | ".join(
             f"{max(v['reaction_error_N'] for v in res[c]['cases'].values()):.1f} N" for c in res) + " | - |", ""]
    for c, nm in (("FL", "Front"), ("RL", "Rear")):
        q = res[c]
        L += [f"### {nm}", "", f"![{c}](UPRIGHT_{c}.png)", "", f"![{c} stress](UPRIGHT_{c}_stress.png)", "",
              f"OptiStruct linear static, {q['tetras']:,} second-order tetras ({q['size_mm']} mm). Stress is at the "
              "surface nodes, averaged over the elements meeting there; 'away' leaves out 3 mm round the bolt holes "
              "and the bearing seat, where the load enters through a few nodes and the peak keeps growing as the mesh gets finer. The threads "
              "and holes themselves are therefore not verified by this run.", "",
              "| Case | von Mises, everywhere (MPa) | away from the holes (MPa) | camber (°) | toe (°) |", "|---|---|---|---|---|"]
        L += [f"| {k} | {v['vm_max']:.0f} | {v['vm_max_away']:.0f} | {v['camber_deg']:+.3f} | {v['toe_deg']:+.3f} |"
              for k, v in q["cases"].items()]
        L += ["", "| Piece | Stock | Mass (g) |", "|---|---|---|"]
        L += [f"| `{n}` | {next(t for k, t in PIECES.items() if n.startswith(k))} | {m:.0f} |" for n, m in cuts[c].items()]
        L.append("")
    L += ["## How it goes together", "",
          "- The arm ears pass through slots in the side plate, so they locate themselves. The side plates "
          "stand on the lower ball-joint ear.",
          "- Weld everything first, in a jig on the bearing bore and the joint holes. Then finish the bearing seat, the "
          "Ø 8 holes and the M6 threads in one set-up: welding will move them.",
          "- The three clevis bolts on vertical axes are square to their plates, 1.5° (the camber) off the axis of the "
          "design-space study; the rod ends stay inside their 12° (at most 10.4°, front lower).", "",
          "## Open points", "",
          "1. **Welds need full penetration and an inspected root.** With that, the worst-case swings to failure are "
          f"{fat['FL']['cycles']['one side']:,} front and {fat['RL']['cycles']['one side']:,} rear (target {fat['FL']['target_cycles']:,}, our "
          f"assumption: 20 per km for 5000 km). Without root inspection they drop to {fat['FL']['cycles']['root not inspected']:,} and "
          f"{fat['RL']['cycles']['root not inspected']:,}. The fatigue classes are quoted from secondary sources: check the IIW original.",
          "2. **Front upper ball joint.** The boss has a Ø 10 pilot hole; ream it to the taper of the joint you buy.",
          "3. **Bearing retention.** The housing ends too close to the bearing for a circlip groove. A shoulder holds it "
          "inboard. Outboard, use a retaining compound (such as Loctite 641): the outward push is at most "
          f"{max(bolt[c]['bearing']['push_outboard_N'] for c in bolt)} N with the 1.5 factor, against "
          f"{bolt['FL']['bearing']['compound_holds_N'] / 1000:.0f} kN at room temperature. Its strength when hot was not found.",
          "4. **M6 caliper bolts: class 8.8.** Threads in the shear plane, loads x 1.5: "
          f"{bolt['FL']['bolt']['grades']['8.8']['use']:.0%} of their strength at the front, {bolt['RL']['bolt']['grades']['8.8']['use']:.0%} at the rear. A 10.9 or "
          "12.9 bolt fully tightened would overload the thread in the 1020 plate. In hard braking the joint slips and the "
          "bolts work in shear, so keep the holes close-fitting. Bolt fatigue is not checked.",
          "5. **Purchased-part sizes** (CV joint, hub nut, ball joint, rod-end widths) are still the estimates of "
          "`TO/design_space.json`; the shape is cut to them.",
          "6. **Wishbone ends.** The drawn wishbone bars run to the joint centres; within 16 mm of the upper joints they "
          "overlap the ears (202 mm³ rear, 31 mm³ front). The real wishbone must end in the rod end's shank there.",
          "7. **Sharp weld corners.** The front's highest stress sits where the lower plate meets the housing (1 g braking + "
          f"1 g cornering): {ear[0]['housing']}, {ear[1]['housing']} and {ear[2]['housing']} MPa on 3.0, 2.2 and 1.7 mm meshes. A perfectly sharp corner has no true "
          "peak in this model, so it would go on rising. The welds are therefore judged by the stress extrapolated from 0.4 and "
          f"1.0 plate thicknesses away: at most {fat['FL']['static_weld_stress']['MPa']:.0f} MPa front and {fat['RL']['static_weld_stress']['MPa']:.0f} MPa rear, loads x 1.5.",
          "8. **Changed since the first design** (238 MPa at the front tie-rod arm, 208 MPa at the front caliper plate): the tie-rod "
          "ears flare from 20 to 28 mm into the side plate, the caliper plate's long edges run on as near tangents to the housing, and "
          "the rear side plate is wider at the toe-link ears, where weld fatigue was too short (76,000 swings).",
          "9. **Clearance.** Small areas stand outside the study's allowed space (front 752 mm³, up to 3.6 mm deep; rear "
          "441 mm³, up to 2.8 mm), mostly at the lower ball-joint ear, where the wishbone sweeps. Check them against the "
          "real wishbone ends.",
          "10. **Loads are quasi-static**: no kerb strike or crash case.", ""]
    with open(os.path.join(MANGAS, "UPRIGHTS.md"), "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(L))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fit", action="store_true")
    ap.add_argument("--fea", action="store_true")
    ap.add_argument("--report", action="store_true", help="write MANGAS/UPRIGHTS.md from the last runs")
    ap.add_argument("--size", type=float, default=3.0)
    ap.add_argument("--nt", type=int, default=8)
    ap.add_argument("--corners", nargs="+", default=["FL", "RL"])
    a = ap.parse_args()
    for cid in a.corners:
        if a.fit:
            fit(cid)
            picture(cid)
        if a.fea:
            static(cid, a.size, a.nt)
            stress_picture(cid)
    if a.report:
        report()


if __name__ == "__main__":
    main()
