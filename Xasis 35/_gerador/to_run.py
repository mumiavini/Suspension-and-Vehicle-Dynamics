r"""
Run the uprights' topology optimisation in Altair OptiStruct, headless, from the files the
other scripts write: ``TO\to_setup.json`` (loads, supports, factors, material, camber limit),
``TO\design_space.json`` (joints, lugs, bearing) and the design / non-design solids exported by
``build_design_space.py`` as STL.

Mesh: a uniform voxel (CHEXA) grid in the chassis frame, h mm per side. A cell belongs to the
model when its centre lies inside the design space (PSOLID 1, designable) or inside the
non-design regions (PSOLID 2: the joint ears / stud boss, the caliper lugs, the bearing ring),
which win where the two overlap. Only the largest face-connected piece is kept. Voxels suit a
concept TO: equal elements, no mesh bias, and the result is to be rebuilt as a weldment anyway.

Model (as ``TO_SETUP.md`` describes it):

* Joints: a node at each joint centre, an RBE2 (the bolt) to the ear nodes within the bolt
  radius + 0.75 h of the bolt axis; at a stud ball joint, to the boss nodes. Supports, statically
  determinate: UBJ 123; LBJ along both LCA legs and LINK along the link, each by a stiff pinned
  rod (CROD) along that direction to a grounded node, so every support and reaction is in the
  basic frame. A clevis bolt is a beam (CBAR, its diameter) from each ear to the joint centre.
* Loads: the bearing seat's force and moment on a node at the bearing centre, RBE3 to the
  bore's nodes; each caliper bolt's force on a node in its lug, RBE3 to the hole's nodes.
  The eight cases x the safety factor, plus the stiffness case unfactored (subcase 9).
* Optimisation: DTPL on PSOLID 1 with MEMBSIZ (MINDIM) and STRESS (von Mises <= the
  allowable) under the factored cases; minimise the weighted compliance (all subcases, weight 1)
  with the design region's volume fraction <= --volfrac (a mass budget: design intent, not a
  computed value); camber constraint: the bearing node's rotation about the fore-aft axis
  (chassis Y), which the RBE3 averages over the bore, |RY| <= camber_max under the stiffness case.
  Minimising mass instead (the first attempt) left a 1.2 % grey truss with no element above
  density 0.6, thinner than the voxels resolve, and the rear run lost a load path (ERROR 312).

Then a verification: every cell with density >= the threshold kept at full stiffness, the rest
removed, a linear static run of all nine cases; reports the peak von Mises stress (and the
peak away from the RBE ties, where a point load gives a singular stress), the camber change and
the SPC forces against the expected joint reactions.

Writes ``TO\run\<cid>\`` (decks, solver files, densities) and, kept in git:
``TO\RESULT_<cid>.stl`` (the smoothed iso-surface), ``TO\RESULT_<cid>_*.png`` views,
``TO\to_result.json`` and ``TO\TO_RESULT.md``.

Usage:  python to_run.py [--h 2.5] [--corners FL RL] [--volfrac 0.02] [--threshold 0.3] [--skip-opt | --restart] [--nt 8]
Needs numpy, scipy and Pillow (the project venv). Results are read from OptiStruct's ASCII (OPTI) files.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time

import numpy as np
from scipy import ndimage, sparse

HERE = os.path.dirname(os.path.abspath(__file__))
FOLDER = os.path.dirname(HERE)
TO = os.path.join(FOLDER, "TO")
OPTISTRUCT = r"C:\Program Files\Altair\2026.1\hwsolvers\scripts\optistruct.bat"
NONDES_RGB = (235, 110, 60)
ROD_MM = 50.0            # support rods' length
ROD_AREA_MM2 = 2.0e4     # steel: EA/L = 8e7 N/mm, rigid next to the upright
DESIGN_RGB = (150, 190, 235)


# ----------------------------------------------------------------------------- geometry
def read_stl(path: str) -> np.ndarray:
    """Binary STL -> (n, 3, 3) triangles, mm."""
    with open(path, "rb") as f:
        f.read(80)
        n = int(np.frombuffer(f.read(4), np.uint32)[0])
        rec = np.frombuffer(f.read(50 * n), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(float)


def voxelize(tris: np.ndarray, origin: np.ndarray, shape: tuple[int, int, int], h: float) -> np.ndarray:
    """Cells whose centre is inside the closed surface: parity of ray crossings along +X."""
    nx, ny, nz = shape
    eps = 1.234567e-4  # keeps the rays off vertices and edges
    yc = origin[1] + (np.arange(ny) + 0.5) * h + eps
    zc = origin[2] + (np.arange(nz) + 0.5) * h + eps
    xc = origin[0] + (np.arange(nx) + 0.5) * h
    hits: dict[tuple[int, int], list[float]] = {}
    for t in tris:
        y, z = t[:, 1], t[:, 2]
        j0, j1 = np.searchsorted(yc, y.min()), np.searchsorted(yc, y.max())
        k0, k1 = np.searchsorted(zc, z.min()), np.searchsorted(zc, z.max())
        if j1 <= j0 or k1 <= k0:
            continue
        Y, Z = np.meshgrid(yc[j0:j1], zc[k0:k1], indexing="ij")
        d = (y[1] - y[0]) * (z[2] - z[0]) - (y[2] - y[0]) * (z[1] - z[0])
        if abs(d) < 1e-14:
            continue
        l1 = ((Y - y[0]) * (z[2] - z[0]) - (y[2] - y[0]) * (Z - z[0])) / d
        l2 = ((y[1] - y[0]) * (Z - z[0]) - (Y - y[0]) * (z[1] - z[0])) / d
        l0 = 1 - l1 - l2
        m = (l0 >= 0) & (l1 >= 0) & (l2 >= 0)
        if not m.any():
            continue
        X = l0 * t[0, 0] + l1 * t[1, 0] + l2 * t[2, 0]
        for jj, kk, xx in zip(*np.nonzero(m), X[m]):
            hits.setdefault((j0 + jj, k0 + kk), []).append(xx)
    inside = np.zeros(shape, bool)
    for (j, k), xs in hits.items():
        xs = np.sort(xs)
        inside[:, j, k] = (np.searchsorted(xs, xc) % 2) == 1
    return inside


def axis_coords(p: np.ndarray, a, b):
    """(t along a->b from a, radial distance) of points p, and the length of a->b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    L = np.linalg.norm(b - a)
    u = (b - a) / L
    d = p - a
    t = d @ u
    r = np.linalg.norm(d - np.outer(t, u), axis=1)
    return t, r, L


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


# ----------------------------------------------------------------------------- deck writing
def fr(x: float) -> str:
    return f"{x:.7E}"


def card(name: str, fields: list) -> str:
    """Free-field card with '+' continuations, 8 data fields a line."""
    out, first = [], True
    fs = ["" if f is None else (fr(f) if isinstance(f, float) else str(f)) for f in fields]
    while True:
        chunk, fs = fs[:8], fs[8:]
        line = (name if first else "+") + "," + ",".join(chunk)
        out.append(line + (",+" if fs else ""))
        first = False
        if not fs:
            return "\n".join(out)


def build_model(cid: str, h: float, ds: dict, setup: dict) -> dict:
    sp = read_stl(os.path.join(TO, f"ESPACO_PROJETO_{cid}.STL"))
    nd = read_stl(os.path.join(TO, f"NAO_PROJETO_{cid}.STL"))
    lo = np.minimum(sp.reshape(-1, 3).min(0), nd.reshape(-1, 3).min(0)) - h
    hi = np.maximum(sp.reshape(-1, 3).max(0), nd.reshape(-1, 3).max(0)) + h
    lo = np.floor(lo / h) * h
    shape = tuple(int(v) for v in np.ceil((hi - lo) / h))
    t0 = time.time()
    in_sp = voxelize(sp, lo, shape, h)
    in_nd = voxelize(nd, lo, shape, h)
    prop = np.zeros(shape, np.int8)
    prop[in_sp] = 1
    prop[in_nd] = 2
    lab, n = ndimage.label(prop > 0)
    if n > 1:
        sizes = ndimage.sum(np.ones_like(lab), lab, range(1, n + 1))
        keep = 1 + int(np.argmax(sizes))
        dropped = int((lab > 0).sum() - sizes.max())
        prop[lab != keep] = 0
    else:
        dropped = 0
    print(f"  {cid}: grid {shape}, {int((prop == 1).sum())} design + {int((prop == 2).sum())} non-design cells "
          f"({dropped} in loose pieces dropped), {time.time() - t0:.1f} s", flush=True)
    cells = np.argwhere(prop > 0)
    cprop = prop[prop > 0]
    nx, ny, nz = shape
    off = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    corner = cells[:, None, :] + off[None]
    lin = (corner[..., 0] * (ny + 1) + corner[..., 1]) * (nz + 1) + corner[..., 2]
    ulin, inv = np.unique(lin, return_inverse=True)
    conn = inv.reshape(-1, 8) + 1
    ijk = np.stack([ulin // ((ny + 1) * (nz + 1)), (ulin // (nz + 1)) % (ny + 1), ulin % (nz + 1)], 1)
    xyz = lo + ijk * h
    nd_nodes = np.zeros(len(ulin), bool)
    nd_nodes[conn[cprop == 2].ravel() - 1] = True
    return dict(lo=lo, shape=shape, h=h, prop=prop, cells=cells, cprop=cprop, conn=conn, xyz=xyz,
                nd_nodes=nd_nodes, ijk=ijk)


def tie_sets(cid: str, M: dict, ds: dict, setup: dict) -> dict:
    """Node sets (0-based) the RBEs grab, from the analytic joint / lug / ring geometry."""
    c, s = ds["corners"][cid], setup["corners"][cid]
    xyz, ndn, h = M["xyz"], M["nd_nodes"], M["h"]
    sets = {}
    for jn, j in c["joints"].items():
        rt = j["bolt_d_mm"] / 2 + 0.75 * h
        sel = np.zeros(len(xyz), bool)
        for i, e in enumerate(j["ears"]):
            t, r, L = axis_coords(xyz, e["a"], e["b"])
            ear = (t >= -0.5 * h) & (t <= L + 0.5 * h) & (r <= rt)
            sel |= ear
            if j.get("style") != "stud":
                sets[f"{jn}_EAR{i + 1}"] = np.nonzero(ear & ndn)[0]
        sets[jn] = np.nonzero(sel & ndn)[0]
    bg = c["bearing"]
    t, r, L = axis_coords(xyz, bg["a"], bg["b"])
    sets["BEARING"] = np.nonzero(ndn & (t >= -0.5 * h) & (t <= L + 0.5 * h) & (r <= bg["bore_r"] + 0.8 * h))[0]
    for i, lug in enumerate(c["brake"]["lugs"]):
        t, r, L = axis_coords(xyz, lug["a"], lug["b"])
        sets[f"CALIPER{i + 1}"] = np.nonzero(ndn & (t >= -0.5 * h) & (t <= L + 0.5 * h) & (r <= 3.0 + 0.75 * h))[0]
    for k, v in sets.items():
        if len(v) < 6:
            raise RuntimeError(f"{cid}: tie set {k} has only {len(v)} nodes: the mesh is too coarse there")
    return sets


def nondesign_features(cid: str, M: dict, ds: dict) -> np.ndarray:
    """Which feature each non-design cell belongs to (nearest of the ears, lugs, ring), in the
    order of the non-design cells."""
    c = ds["corners"][cid]
    cen = M["lo"] + (M["cells"][M["cprop"] == 2] + 0.5) * M["h"]
    cyl = []
    for jn, j in c["joints"].items():
        for i, e in enumerate(j["ears"]):
            cyl.append((jn if j.get("style") == "stud" else f"{jn}_EAR{i + 1}", e["a"], e["b"], e["r"]))
    for i, lug in enumerate(c["brake"]["lugs"]):
        cyl.append((f"CALIPER{i + 1}", lug["a"], lug["b"], lug["r"]))
    bg = c["bearing"]
    cyl.append(("BEARING", bg["a"], bg["b"], bg["ring_r"]))
    gap = []
    for _, a_, b_, r_ in cyl:
        t, r, L = axis_coords(cen, a_, b_)
        gap.append(np.maximum(np.maximum(-t, t - L), 0) + np.maximum(r - r_, 0))
    return np.array([cyl[q][0] for q in np.argmin(np.array(gap), 0)])


def write_deck(path: str, cid: str, M: dict, sets: dict, ds: dict, setup: dict, *, optimise: bool,
               keep: np.ndarray | None = None, h: float, mindim: float, volfrac: float = 0.02) -> dict:
    """Write an OptiStruct deck; returns the ids of the special nodes."""
    s = setup["corners"][cid]
    c = ds["corners"][cid]
    mat = setup["materials"][setup["material"]]
    sf = setup["safety_factor"]
    cells, cprop, conn, xyz = M["cells"], M["cprop"], M["conn"], M["xyz"]
    use = np.ones(len(cells), bool) if keep is None else keep
    nn = len(xyz)
    ids = {}
    nid = nn
    special = []  # (name, point)
    for jn, j in c["joints"].items():
        special.append((jn, j["centre"]))
        if j.get("style") != "stud":
            for i, e in enumerate(j["ears"]):
                special.append((f"{jn}_EAR{i + 1}", [(p + q) / 2 for p, q in zip(e["a"], e["b"])]))
    special.append(("BEARING", s["bearing_centre"]))
    cases = list(s["cases"])
    bolts = s["cases"][cases[0]]["applied_unfactored"]
    special.append(("CALIPER1", bolts["caliper_bolt_1"]["point"]))
    special.append(("CALIPER2", bolts["caliper_bolt_2"]["point"]))
    # leg / link supports: a stiff pinned rod along each direction to a grounded node
    grounds = []  # (ground node name, joint name)
    for sp in s["supports"]:
        if "direction" not in sp:
            continue
        jn = sp["name"].split(",")[0].split(" ")[0]
        gname = f"{jn}_G{sum(1 for g in grounds if g[1] == jn) + 1}"
        grounds.append((gname, jn))
        special.append((gname, list(np.asarray(sp["point"], float) + ROD_MM * unit(sp["direction"]))))
    for name, p in special:
        nid += 1
        ids[name] = (nid, p)
    L = []
    w = L.append
    # ---------------------------------------------------------------- case control
    w("$ Xasis 35 upright " + cid + (": topology optimisation" if optimise else ": verification static run"))
    w("$ generated by Xasis 35/_gerador/to_run.py; chassis frame (X+ right, Y+ rear, Z+ down), mm N t s MPa")
    w("SOL 200" if optimise else "SOL 101")
    w("CEND")
    if optimise:
        w("DESOBJ(MIN)=3")
        w("DESGLB=20")
    w("SPC=1")
    if not optimise:
        w("DISPLACEMENT(OPTI)=99")
        w("SPCFORCE(OPTI)=ALL")
        w("STRESS(OPTI,VON,CENTER)=ALL")
    for i, cs in enumerate(cases, 1):
        w(f"SUBCASE {i}")
        w(f"  LABEL={cs} x{sf}")
        w(f"  LOAD={100 + i}")
    stiff = setup["stiffness_case"]
    w(f"SUBCASE {len(cases) + 1}")
    w(f"  LABEL={stiff} unfactored (camber)")
    w(f"  LOAD={100 + len(cases) + 1}")
    if optimise:
        w("  DESSUB=10")
    w("BEGIN BULK")
    # ---------------------------------------------------------------- grids
    for i, p in enumerate(xyz, 1):
        w(f"GRID,{i},,{p[0]:.4f},{p[1]:.4f},{p[2]:.4f}")
    # local systems for the leg / link supports
    sup = {sp["name"].split(",")[0].split(" ")[0]: sp for sp in s["supports"]}
    legs = [sp for sp in s["supports"] if sp["name"].startswith("LBJ")]
    link = [sp for sp in s["supports"] if sp["name"].startswith("LINK")][0]
    for name, (n_, p) in ids.items():
        w(f"GRID,{n_},,{p[0]:.4f},{p[1]:.4f},{p[2]:.4f}")
    # ---------------------------------------------------------------- elements
    eid = 0
    for k in np.nonzero(use)[0]:
        eid += 1
        n8 = conn[k]
        w(f"CHEXA,{eid},{int(cprop[k])},{n8[0]},{n8[1]},{n8[2]},{n8[3]},{n8[4]},{n8[5]},+\n+,{n8[6]},{n8[7]}")
    used_nodes = np.zeros(nn + 1, bool)
    used_nodes[conn[use].ravel()] = True
    w(f"PSOLID,1,1")
    w(f"PSOLID,2,1")
    w(card("MAT1", [1, mat["E_GPa"] * 1000.0, None, float(mat["nu"]), mat["rho"] * 1e-12]))
    # ---------------------------------------------------------------- rigid elements
    rid = 10_000_000
    # a clevis bolt is a beam (CBAR, PBAR 3) from each ear's centre to the rod end's ball at the
    # joint centre, each ear tied to its end by an RBE2; a stud ball joint's taper is rigid (RBE2
    # from the joint centre to the boss)
    bar = 20_000_000
    bolt_d = {}
    for name, j in c["joints"].items():
        if j.get("style") == "stud":
            rid += 1
            dep = [int(i) + 1 for i in sets[name] if used_nodes[int(i) + 1]]
            w(card("RBE2", [rid, ids[name][0], 123, *dep]))
            continue
        bolt_d[name] = j["bolt_d_mm"]
        ax = unit(j["bolt_axis"])
        v = unit(np.cross(ax, [1.0, 0.0, 0.0] if abs(ax[0]) < 0.9 else [0.0, 1.0, 0.0]))
        for i in range(len(j["ears"])):
            en = f"{name}_EAR{i + 1}"
            rid += 1
            dep = [int(k) + 1 for k in sets[en] if used_nodes[int(k) + 1]]
            w(card("RBE2", [rid, ids[en][0], 123456, *dep]))
            bar += 1
            w(card("CBAR", [bar, 3, ids[en][0], ids[name][0], *[float(x) for x in v]]))
    d = max(bolt_d.values()) if bolt_d else 8.0
    A, I = math.pi * d ** 2 / 4, math.pi * d ** 4 / 64
    w(card("PBAR", [3, 1, A, I, I, 2 * I]))
    for name in ["BEARING", "CALIPER1", "CALIPER2"]:
        rid += 1
        ind = [int(i) + 1 for i in sets[name] if used_nodes[int(i) + 1]]
        w(card("RBE3", [rid, None, ids[name][0], 123456, 1.0, 123, *ind]))
    # ---------------------------------------------------------------- supports
    w(f"SPC1,1,123,{ids['UBJ'][0]}")
    w(card("PROD", [4, 1, ROD_AREA_MM2, 0.0]))
    for k, (gname, jn) in enumerate(grounds, 1):
        w(card("CROD", [30_000_000 + k, 4, ids[jn][0], ids[gname][0]]))
        w(f"SPC1,1,123456,{ids[gname][0]}")
    # ---------------------------------------------------------------- loads
    def loads(sid, appl, fac):
        b = appl["bearing_seat"]
        F = [fac * v for v in b["force_N"]]
        Mo = [fac * v for v in b.get("moment_Nmm", [0, 0, 0])]
        w(card("FORCE", [sid, ids["BEARING"][0], 0, 1.0, *[float(v) for v in F]]))
        w(card("MOMENT", [sid, ids["BEARING"][0], 0, 1.0, *[float(v) for v in Mo]]))
        for k, nm in (("caliper_bolt_1", "CALIPER1"), ("caliper_bolt_2", "CALIPER2")):
            F = [fac * v for v in appl[k]["force_N"]]
            if any(abs(v) > 1e-9 for v in F):
                w(card("FORCE", [sid, ids[nm][0], 0, 1.0, *[float(v) for v in F]]))
    for i, cs in enumerate(cases, 1):
        loads(100 + i, s["cases"][cs]["applied_unfactored"], sf)
    loads(100 + len(cases) + 1, s["cases"][stiff]["applied_unfactored"], 1.0)
    # ---------------------------------------------------------------- optimisation
    if optimise:
        w(card("DTPL", [1, "PSOLID", 1, None, None, None, None, None,
                        "MEMBSIZ", float(mindim), None, None, None, None, None, None,
                        "STRESS", float(setup["stress_limit_MPa"])]))
        w(card("DRESP1", [1, "mass", "MASS", "PSOLID", None, None, None, 1]))
        w(card("DRESP1", [3, "wcomp", "WCOMP"]))
        w(card("DRESP1", [4, "volfrac", "VOLFRAC", "PSOLID", None, None, None, 1]))
        w(card("DCONSTR", [20, 4, None, float(volfrac)]))
        w(card("DRESP1", [2, "camber", "DISP", None, None, 5, None, ids["BEARING"][0]]))
        lim = math.radians(setup["camber_max_deg"])
        w(card("DCONSTR", [10, 2, -lim, lim]))
        w("DOPTPRM,DESMAX,100")
        # OptiStruct needs the volume budget >= 3 x MINDENS (default 0.01)
        w(f"DOPTPRM,MINDENS,{min(0.01, volfrac / 4):.4f}")
    w("ENDDATA")
    txt = "\n".join(L) + "\n"
    # the displacement output set (case control) lists the special nodes
    if not optimise:
        nums = [str(v[0]) for v in ids.values()]
        rows = [",".join(nums[k:k + 6]) for k in range(0, len(nums), 6)]
        txt = txt.replace("CEND\n", "CEND\nSET 99 = " + ",\n  ".join(rows) + "\n", 1)
    with open(path, "w", encoding="ascii") as f:
        f.write(txt)
    out = {k: v[0] for k, v in ids.items()}
    out["_grounds"] = {jn: [out[g] for g, j2 in grounds if j2 == jn] for _, jn in grounds}
    return out


# ----------------------------------------------------------------------------- running and reading
def run_optistruct(deck: str, nt: int, restart: str | None = None) -> float:
    t0 = time.time()
    log = os.path.splitext(deck)[0] + ".console.log"
    extra = ["-restart", os.path.basename(restart)] if restart else []
    with open(log, "w") as f:
        subprocess.run(["cmd", "/c", OPTISTRUCT, os.path.basename(deck), "-nt", str(nt), *extra],
                       cwd=os.path.dirname(deck), stdout=f, stderr=subprocess.STDOUT, check=False)
    out = opt_files(os.path.dirname(deck), os.path.splitext(os.path.basename(deck))[0])[0][-1] \
        if restart else os.path.splitext(deck)[0] + ".out"
    txt = open(out, errors="replace").read() if os.path.exists(out) else ""
    if "*** ERROR" in txt or "FATAL" in txt:
        i = txt.find("*** ERROR")
        raise RuntimeError(f"OptiStruct failed on {deck}:\n{txt[i:i + 800]}")
    return time.time() - t0


def opt_files(rd: str, stem: str) -> tuple[list[str], str]:
    """The optimisation's .out files in order (the first run, then each restart, which OptiStruct
    names <stem>_rst<iteration>.out) and the latest .sh."""
    rst = sorted(f for f in os.listdir(rd) if f.startswith(stem + "_rst") and f.endswith(".out"))
    outs = [os.path.join(rd, stem + ".out")] + [os.path.join(rd, f) for f in rst]
    shs = [o[:-4] + ".sh" for o in outs if os.path.exists(o[:-4] + ".sh")]
    return outs, shs[-1]


def read_sh(path: str, n_elements: int) -> np.ndarray:
    """Element densities from an OptiStruct .sh file (designable elements only, by element id);
    elements it does not list (non-design) get 1."""
    dens = np.ones(n_elements)
    with open(path) as f:
        f.readline()
        n = int(f.readline().split()[0])
        for _ in range(n):
            eid = int(f.readline().split()[0])
            dens[eid - 1] = float(f.readline())
    return dens


def read_opti(path: str) -> dict:
    """An OptiStruct OPTI-format ASCII result (.disp, .spcf, .strs): {subcase: {id: [values]}}."""
    res, cur = {}, None
    with open(path) as f:
        for ln in f:
            if ln.startswith("$SUBCASE"):
                cur = res.setdefault(int(ln.split()[1]), {})
                continue
            parts = ln.split()
            if cur is None or not parts or not parts[0].isdigit():
                continue
            cur[int(parts[0])] = [float(v) for v in parts[1:]]
    return res


def objective_history(out_path: str) -> list:
    txt = open(out_path, errors="replace").read()
    hist = []
    for blk in txt.split("ITERATION")[1:]:
        for ln in blk.splitlines():
            if ln.strip().startswith("Objective Function"):
                try:
                    hist.append(float(ln.split("=")[1].split()[0]))
                except (IndexError, ValueError):
                    pass
                break
    return hist


# ----------------------------------------------------------------------------- surfaces and pictures
def iso_surface(keep_grid: np.ndarray, lo: np.ndarray, h: float, smooth: int = 12):
    """Boundary quads of the kept cells -> smoothed triangle mesh (Taubin, no shrinking)."""
    g = np.pad(keep_grid, 1)
    quads = []
    for ax in range(3):
        d = np.diff(g.astype(np.int8), axis=ax)
        for sgn in (1, -1):
            idx = np.argwhere(d == sgn)  # cell idx (padded coords) between i and i+1 along ax
            if not len(idx):
                continue
            base = idx.copy()
            base[:, ax] += 1  # the node plane between the two cells (padded node index)
            o1, o2 = [a for a in range(3) if a != ax]
            e1 = np.zeros(3, int); e1[o1] = 1
            e2 = np.zeros(3, int); e2[o2] = 1
            q = np.stack([base, base + e1, base + e1 + e2, base + e2], 1)
            if sgn == -1:
                q = q[:, ::-1]
            if ax == 1:
                q = q[:, ::-1]
            quads.append(q)
    q = np.concatenate(quads)
    shp = np.array(g.shape) + 1
    lin = (q[..., 0] * shp[1] + q[..., 1]) * shp[2] + q[..., 2]
    u, inv = np.unique(lin, return_inverse=True)
    inv = inv.reshape(-1, 4)
    v = np.stack([u // (shp[1] * shp[2]), (u // shp[2]) % shp[1], u % shp[2]], 1).astype(float)
    v = lo + (v - 1) * h
    tri = np.concatenate([inv[:, [0, 1, 2]], inv[:, [0, 2, 3]]])
    e = np.concatenate([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]])
    A = sparse.coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(v), len(v))).tocsr()
    A = ((A + A.T) > 0).astype(float)
    deg = np.asarray(A.sum(1)).ravel()
    W = sparse.diags(1.0 / deg) @ A
    for _ in range(smooth):
        v = v + 0.5 * (W @ v - v)
        v = v - 0.53 * (W @ v - v)
    return v, tri


def write_stl(path: str, v: np.ndarray, tri: np.ndarray) -> None:
    p = v[tri]
    n = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tri), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = n, p
    with open(path, "wb") as f:
        f.write(b"Xasis 35 upright TO result, chassis frame mm".ljust(80, b" "))
        f.write(np.uint32(len(tri)).tobytes())
        f.write(rec.tobytes())


def render(path: str, v: np.ndarray, tri: np.ndarray, colour: np.ndarray, views: list, title: str, px: float = 0.5):
    """Flat-shaded z-buffer render of a triangle mesh, several orthographic views side by side."""
    from PIL import Image, ImageDraw
    tiles = []
    p = v[tri]
    nrm = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    for name, R in views:
        q = v @ R.T  # view coords: x right, y up, z toward the viewer
        mn, mx = q.min(0), q.max(0)
        W = int((mx[0] - mn[0]) / px) + 20
        H = int((mx[1] - mn[1]) / px) + 20
        zb = np.full((H, W), -np.inf)
        img = np.full((H, W, 3), 255.0)
        sx = (q[:, 0] - mn[0]) / px + 10
        sy = (mx[1] - q[:, 1]) / px + 10
        nv = nrm @ R.T
        light = unit([0.35, 0.5, 1.0])
        shade = 0.35 + 0.65 * np.clip(np.abs(nv @ light), 0, 1)
        T = np.stack([sx[tri], sy[tri], q[:, 2][tri]], -1)
        x0 = np.floor(T[..., 0].min(1)).astype(int); x1 = np.ceil(T[..., 0].max(1)).astype(int)
        y0 = np.floor(T[..., 1].min(1)).astype(int); y1 = np.ceil(T[..., 1].max(1)).astype(int)
        for k in np.argsort(-((x1 - x0) * (y1 - y0)))[::-1]:
            xs = np.arange(max(x0[k], 0), min(x1[k] + 1, W))
            ys = np.arange(max(y0[k], 0), min(y1[k] + 1, H))
            if not len(xs) or not len(ys):
                continue
            X, Y = np.meshgrid(xs + 0.5, ys + 0.5)
            (ax_, ay, az), (bx, by, bz), (cx, cy, cz) = T[k]
            d = (by - cy) * (ax_ - cx) + (cx - bx) * (ay - cy)
            if abs(d) < 1e-12:
                continue
            l1 = ((by - cy) * (X - cx) + (cx - bx) * (Y - cy)) / d
            l2 = ((cy - ay) * (X - cx) + (ax_ - cx) * (Y - cy)) / d
            l3 = 1 - l1 - l2
            m = (l1 >= -1e-6) & (l2 >= -1e-6) & (l3 >= -1e-6)
            if not m.any():
                continue
            Z = l1 * az + l2 * bz + l3 * cz
            yy, xx = (Y[m] - 0.5).astype(int), (X[m] - 0.5).astype(int)
            z = Z[m]
            upd = z > zb[yy, xx]
            zb[yy[upd], xx[upd]] = z[upd]
            img[yy[upd], xx[upd]] = colour[k] * shade[k]
        im = Image.fromarray(img.clip(0, 255).astype(np.uint8))
        ImageDraw.Draw(im).text((8, 4), name, fill=(0, 0, 0))
        tiles.append(im)
    Hm = max(t.height for t in tiles)
    out = Image.new("RGB", (sum(t.width for t in tiles), Hm + 22), (255, 255, 255))
    x = 0
    for t in tiles:
        out.paste(t, (x, 22))
        x += t.width
    ImageDraw.Draw(out).text((8, 4), title, fill=(0, 0, 0))
    out.save(path)


def views_for(cid: str) -> list:
    """Orthographic views in the chassis frame (X+ right, Y+ rear, Z+ down); left corners."""
    def R(right, up):
        r, u = unit(right), unit(up)
        return np.array([r, u, np.cross(r, u)])
    up = [0, 0, -1]
    return [("from outboard (-X), front to the left", R([0, -1, 0], up)),
            ("from inboard (+X), front to the right", R([0, 1, 0], up)),
            ("from the front (-Y), outboard to the left", R([1, 0, 0], up)),
            ("isometric, front-inboard-above", R(unit([0.6, -0.8, 0]), unit([0.3, 0.25, -1])))]


# ----------------------------------------------------------------------------- main
def run_corner(cid: str, a, ds: dict, setup: dict) -> dict:
    rd = os.path.join(TO, "run", cid)
    os.makedirs(rd, exist_ok=True)
    h = a.h
    mindim = a.mindim if a.mindim else max(6.0, 3.0 * h)
    M = build_model(cid, h, ds, setup)
    sets = tie_sets(cid, M, ds, setup)
    print("  tie sets:", {k: len(v) for k, v in sets.items()}, flush=True)
    deck = os.path.join(rd, f"upright_{cid}_to.fem")
    if not a.skip_opt:
        ids = write_deck(deck, cid, M, sets, ds, setup, optimise=True, h=h, mindim=mindim, volfrac=a.volfrac)
        print(f"  {cid}: optimisation deck written ({os.path.getsize(deck) / 1e6:.0f} MB), running OptiStruct...",
              flush=True)
        init = None
        if a.restart:
            # continue an interrupted run from its last densities (OptiStruct writes <stem>_rst<it>.*)
            init = os.path.join(rd, f"upright_{cid}_init.sh")
            shutil.copyfile(opt_files(rd, f"upright_{cid}_to")[1], init)
            print(f"  {cid}: restarting from the last densities", flush=True)
        else:
            for f in os.listdir(rd):
                if f.startswith(f"upright_{cid}_to_rst"):
                    os.remove(os.path.join(rd, f))
        secs = run_optistruct(deck, a.nt, init)
        print(f"  {cid}: optimisation done in {secs / 60:.1f} min", flush=True)
    else:
        secs = None
    outs, sh = opt_files(rd, f"upright_{cid}_to")
    out_txt = open(outs[-1], errors="replace").read()
    converged = "OPTIMIZATION HAS CONVERGED" in out_txt.upper() or "CONVERGED" in out_txt.split("ITERATION")[-1].upper()
    hist = []
    for o in outs:  # a restart re-analyses the iteration it starts from: drop that repeat
        h_ = objective_history(o)
        hist += h_[1:] if hist and h_ else h_
    dens = read_sh(sh, len(M["cells"]))
    dens[M["cprop"] == 2] = 1.0
    # the highest threshold (<= the one asked) at which every non-design feature (each joint, by
    # at least one ear; each caliper lug; the bearing ring) is in the piece that holds the ring;
    # keep that piece and any ear left hanging on its bolt (reported: that joint is in single shear)
    feat = nondesign_features(cid, M, ds)
    nd_idx = np.nonzero(M["cprop"] == 2)[0]
    thr_used = keep = grid = None
    single_ear = []
    for thr in [t for t in (a.threshold, 0.25, 0.2, 0.15, 0.1, 0.05) if t <= a.threshold]:
        g = np.zeros(M["shape"], bool)
        g[tuple(M["cells"][dens >= thr].T)] = True
        lab, _ = ndimage.label(g)
        lc = lab[tuple(M["cells"][nd_idx].T)]
        ring = np.bincount(lc[feat == "BEARING"]).argmax()
        groups = {f.split("_EAR")[0] for f in feat if f}
        ok = all((lc[np.char.startswith(feat.astype(str), gname)] == ring).any() for gname in groups)
        if ok:
            thr_used = thr
            nd_labs = set(lc.tolist())
            grid = np.isin(lab, list(nd_labs | {ring})) & (lab > 0)
            keep = grid[tuple(M["cells"].T)]
            single_ear = sorted({f.split("_EAR")[0] for f in set(feat[lc != ring].tolist()) if "_EAR" in f})
            break
    if keep is None:
        raise RuntimeError(f"{cid}: the non-design features are not connected even at density 0.05")
    if thr_used != a.threshold:
        print(f"  {cid}: non-design features connected only from density {thr_used} (asked {a.threshold})",
              flush=True)
    if single_ear:
        print(f"  {cid}: only one ear connected at {single_ear}", flush=True)
    h3 = h ** 3
    rho = setup["materials"][setup["material"]]["rho"]
    mass_des = float(keep[M["cprop"] == 1].sum() * h3 * rho * 1e-9)
    mass_nd = float((M["cprop"] == 2).sum() * h3 * rho * 1e-9)
    # verification static run of the thresholded part
    vdeck = os.path.join(rd, f"upright_{cid}_verify.fem")
    ids = write_deck(vdeck, cid, M, sets, ds, setup, optimise=False, keep=keep, h=h, mindim=mindim)
    print(f"  {cid}: verification run ({int(keep.sum())} elements)...", flush=True)
    run_optistruct(vdeck, a.nt)
    ver = verify(cid, rd, M, keep, ids, sets, setup)
    # surface, pictures
    v, tri = iso_surface(grid, M["lo"], h)
    stl = os.path.join(TO, f"RESULT_{cid}.stl")
    write_stl(stl, v, tri)
    ndgrid = np.zeros(M["shape"], bool)
    ndgrid[tuple(M["cells"][M["cprop"] == 2].T)] = True
    cen = v[tri].mean(1)
    ci = np.clip(((cen - M["lo"]) / h).astype(int), 0, np.array(M["shape"]) - 1)
    near_nd = ndimage.binary_dilation(ndgrid, iterations=1)[tuple(ci.T)]
    col = np.where(near_nd[:, None], np.array(NONDES_RGB, float), np.array(DESIGN_RGB, float))
    png = os.path.join(TO, f"RESULT_{cid}.png")
    render(png, v, tri, col, views_for(cid),
           f"Xasis 35 {cid} upright: TO result, density >= {thr_used} (orange: non-design ears, lugs, bearing ring)")
    res = dict(h_mm=h, mindim_mm=mindim, elements=int(len(M["cells"])),
               design_elements=int((M["cprop"] == 1).sum()), nondesign_elements=int((M["cprop"] == 2).sum()),
               design_space_volume_cm3=float((M["cprop"] == 1).sum() * h3 / 1e3),
               solver_minutes=None if secs is None else round(secs / 60, 1), iterations=len(hist),
               converged=bool(converged), volfrac_budget=a.volfrac, objective_history=hist,
               threshold=thr_used, single_ear_joints=single_ear, mass_design_kg=round(mass_des, 3), mass_nondesign_kg=round(mass_nd, 3),
               mass_total_kg=round(mass_des + mass_nd, 3), volume_fraction_kept=round(float(keep[M["cprop"] == 1].mean()), 4),
               stl=os.path.relpath(stl, FOLDER), png=os.path.relpath(png, FOLDER), verification=ver)
    return res


def verify(cid: str, rd: str, M: dict, keep: np.ndarray, ids: dict, sets: dict, setup: dict) -> dict:
    from scipy.spatial import cKDTree
    s = setup["corners"][cid]
    cases = list(s["cases"]) + [setup["stiffness_case"] + " (unfactored)"]
    base = os.path.join(rd, f"upright_{cid}_verify")
    strs, disp, spcf = (read_opti(base + e) for e in (".strs", ".disp", ".spcf"))
    # element centres (verification element ids are 1..n over the kept cells), and which lie
    # within 2 h of an RBE tie, where the point-like load gives a singular stress
    used = np.nonzero(keep)[0]
    cen = M["xyz"][M["conn"][used] - 1].mean(1)
    tie_nodes = np.concatenate([v for v in sets.values()])
    dist, _ = cKDTree(M["xyz"][tie_nodes]).query(cen)
    far = dist > 2.0 * M["h"]
    prop = M["cprop"][used]
    out = {"cases": {}}
    for i, name in enumerate(cases, 1):
        st = strs[i]
        vm = np.array([st[e + 1][0] for e in range(len(used))])
        ry = disp[i][ids["BEARING"]][4]
        reac = {}
        for k in ("UBJ", "LBJ", "LINK"):
            f = np.zeros(3)
            for g in ids["_grounds"].get(k, [ids[k]]):
                v = spcf[i].get(g, [0.0, 0.0, 0.0])[:3]
                f[:len(v)] += v
            reac[k] = [round(float(x), 1) for x in f]  # SPC force (basic) = the joint's force ON the upright
        out["cases"][name] = dict(vm_max_MPa=round(float(vm.max()), 1),
                                  vm_max_away_from_ties_MPa=round(float(vm[far].max()), 1),
                                  vm_max_design_away_from_ties_MPa=round(float(vm[far & (prop == 1)].max()), 1),
                                  vm_p99_design_MPa=round(float(np.percentile(vm[prop == 1], 99)), 1),
                                  camber_change_deg=round(math.degrees(ry), 4),
                                  joint_forces_on_upright_N=reac)
    sf = setup["safety_factor"]
    out["expected_joint_forces_factored_N"] = {
        nm: {k: [round(sf * v, 1) for v in vv] for k, vv in s["cases"][nm]["expected_reactions_unfactored_N"].items()}
        for nm in s["cases"]}
    return out


def write_report(res: dict, setup: dict, a) -> None:
    L = []
    w = L.append
    w("# Topology optimisation result: Xasis 35 uprights (OptiStruct, run headless)")
    w("")
    w(f"Generated by `_gerador/to_run.py` on the inputs of `TO_SETUP.md` (`to_setup.json`, `design_space.json`, the "
      f"design / non-design solids). Chassis frame (X+ right, Y+ rearward, Z+ down), mm. Material "
      f"{setup['material']}; loads x {setup['safety_factor']}; stress allowable {setup['stress_limit_MPa']:.0f} MPa; "
      f"camber change <= {setup['camber_max_deg']}° under `{setup['stiffness_case']}` unfactored. Every target and "
      f"factor is a designer's input (design_intent); the loads are quasi-static.")
    w("")
    w("**What this is:** a concept TO on a uniform voxel mesh, to show where the material wants to go. "
      "The thresholded shape below is not a part: rebuild it as a weldment, then check that part with its own "
      "static run (and fatigue at the welds). The verification numbers are for the thresholded voxel shape.")
    w("")
    w("## Set-up")
    w("")
    w("- Mesh: CHEXA voxels, h = %.1f mm, in the chassis frame; design (PSOLID 1) and non-design (PSOLID 2: joint "
      "ears / stud boss, caliper lugs, bearing ring) from the STL of the SolidWorks parts." % a.h)
    w("- Joints: a stud ball joint is an RBE2 from the joint centre to the boss nodes; a clevis bolt is a CBAR "
      "(its diameter, steel) from the joint centre to each ear's centre, which an RBE2 ties to that ear's nodes, so "
      "dropping an ear costs the optimiser bolt bending. Supports statically determinate: UBJ 123 at the joint "
      "centre; LBJ along both LCA legs and LINK along the link, each by a stiff pinned rod (CROD) to a grounded "
      "node, so the reactions come out in the basic frame and can be checked against the load study.")
    w("- Loads: bearing force and moment on the bearing centre, RBE3 to the bore; caliper bolt forces, RBE3 to each "
      "M6 hole. Eight cases x %.1f + the stiffness case unfactored." % setup["safety_factor"])
    w("- Optimisation: DTPL on the design space, MEMBSIZ MINDIM, STRESS (von Mises) <= allowable; minimise the "
      "weighted compliance of all nine subcases with the design volume fraction <= %.1f %% (a mass budget, "
      "design intent); camber = the bearing node's rotation about chassis Y (the RBE3 averages it over the bore) "
      "<= %.2f deg in the unfactored stiffness case." % (100 * a.volfrac, setup["camber_max_deg"]))
    w("- Why not minimum mass: tried first, it left a 1.2 % grey truss (no element above density 0.6) thinner than "
      "the voxels resolve, and the rear run lost a load path (OptiStruct ERROR 312).")
    w("")
    w("## Results")
    w("")
    w(f"The kept volume is below the {100 * a.volfrac:.1f} % budget because the optimum is still partly grey: "
      "the density threshold cuts the thin edges of each member. The kept shape is verified as it is.")
    w("")
    w("| | " + " | ".join(res) + " |")
    w("|---|" + "---|" * len(res))
    rows = [("Elements (design + non-design)", lambda r: f"{r['design_elements']:,} + {r['nondesign_elements']:,}"),
            ("Design space volume (voxels)", lambda r: f"{r['design_space_volume_cm3']:.0f} cm³"),
            ("MINDIM", lambda r: f"{r['mindim_mm']:.1f} mm"),
            ("Iterations / converged", lambda r: f"{r['iterations']} / {'yes' if r['converged'] else 'NO'}"),
            ("Solver time", lambda r: f"{r['solver_minutes']} min" if r['solver_minutes'] is not None else "-"),
            (f"Design volume kept (density >= {a.threshold})", lambda r: f"{100 * r['volume_fraction_kept']:.1f} %"),
            ("Mass, thresholded shape (steel)", lambda r: f"{r['mass_total_kg']:.2f} kg ({r['mass_design_kg']:.2f} design + {r['mass_nondesign_kg']:.2f} non-design)")]
    for lab, f in rows:
        w(f"| {lab} | " + " | ".join(f(r) for r in res.values()) + " |")
    w("")
    for cid, r in res.items():
        w(f"### {cid}")
        w("")
        w(f"![{cid}](RESULT_{cid}.png)")
        w("")
        w(f"Surface: `TO/RESULT_{cid}.stl` (chassis frame, mm; open it in SolidWorks as a reference to sketch the "
          f"weldment over, or in HyperMesh). Full results: `TO/run/{cid}/` (`upright_{cid}_to_des.h3d` in HyperView, "
          f"`.sh` densities; regenerate with `to_run.py`).")
        w("")
        if r.get("single_ear_joints"):
            w(f"**Single ear:** at `{', '.join(r['single_ear_joints'])}` only one ear of the clevis joins the body at "
              f"density {r['threshold']}; the other hangs on the bolt (it joins only at density ~0.1). The optimiser "
              "takes that joint's load through one ear with the bolt in bending. Designer's call: a second ear "
              "(double shear, a little mass) or a single-shear mount sized for it.")
            w("")
        w("Verification (thresholded voxel shape, linear static). A peak at an RBE tie is the point-load "
          "singularity where a bolt or the bearing is coupled to a few nodes (mostly in the non-design lugs and ears, "
          "which the real part replaces with the bolt and its washer); read the columns away from the ties for the "
          "structure:")
        w("")
        w("| Case | von Mises peak (MPa) | peak away from the RBE ties (MPa) | design region, away from ties (MPa) | camber change (°) |")
        w("|---|---|---|---|---|")
        for nm, cv in r["verification"]["cases"].items():
            w(f"| {nm} | {cv['vm_max_MPa']:.0f} | {cv['vm_max_away_from_ties_MPa']:.0f} | "
              f"{cv['vm_max_design_away_from_ties_MPa']:.0f} | {cv['camber_change_deg']:+.4f} |")
        w("")
        w("Joint forces on the upright from the SPC forces vs `LOADS/upright_loads.json` x safety factor (N):")
        w("")
        w("| Case | joint | model | expected |")
        w("|---|---|---|---|")
        for nm, exp in r["verification"]["expected_joint_forces_factored_N"].items():
            got = r["verification"]["cases"][nm]["joint_forces_on_upright_N"]
            for j in ("UBJ", "LBJ", "LINK"):
                w(f"| {nm} | {j} | {tuple(got[j])} | {tuple(exp[j])} |")
        w("")
    with open(os.path.join(TO, "TO_RESULT.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--h", type=float, default=2.5)
    ap.add_argument("--mindim", type=float, default=0.0)
    ap.add_argument("--corners", nargs="+", default=["FL", "RL"])
    ap.add_argument("--threshold", type=float, default=0.3)
    ap.add_argument("--volfrac", type=float, default=0.02, help="design volume fraction budget (design intent)")
    ap.add_argument("--skip-opt", action="store_true", help="reuse the last optimisation's densities")
    ap.add_argument("--restart", action="store_true", help="continue the last (interrupted) optimisation from its densities")
    ap.add_argument("--nt", type=int, default=8)
    a = ap.parse_args()
    ds = json.load(open(os.path.join(TO, "design_space.json"), encoding="utf-8"))
    setup = json.load(open(os.path.join(TO, "to_setup.json"), encoding="utf-8"))
    path = os.path.join(TO, "to_result.json")
    for cid in a.corners:
        r = run_corner(cid, a, ds, setup)
        # re-read just before writing: the corners may run as separate processes
        allres = json.load(open(path, encoding="utf-8")) if os.path.exists(path) else {}
        allres[cid] = r
        with open(path, "w", encoding="utf-8") as f:
            json.dump(allres, f, indent=1)
    write_report({k: allres[k] for k in sorted(allres)}, setup, a)
    print("written", path, flush=True)


if __name__ == "__main__":
    main()
