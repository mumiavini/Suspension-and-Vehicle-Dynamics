"""Checks of the rear rocker's pivot bracket (``rocker_bracket.py``).

Stress: HyperMesh second-order tetras and OptiStruct SOL 101, as ``check_rockers.py``. The bracket is welded to
the frame tubes V, T1 and D, nearly up to their next nodes and held there; the clamped sleeve and bolt are one solid pin,
loaded by the two bushings (cosine pressure). Same nine load steps as the rocker, x SF 1.5. Stress is read 3 mm
or more from every joint line (the weld's toe) on each piece; nearer, the unmodelled fillet decides.

Clearance: the bracket's surface against the rocker, the coil-over and the pushrod over the full travel.

Frame: a beam model of the five tubes that meet at the node (far ends fixed, then pinned), with and without a tube
joining the left and right brackets. The bracket cannot help here: the pivot's offset loads the node.

Usage (project venv): python check_bracket.py [--size 2.2] [--nt 6] | --read | --picture | --clearance | --frame
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check_rockers as CR  # noqa: E402
import check_upright as CU  # noqa: E402
import rocker_bracket as K  # noqa: E402
import rocker_weldment as W  # noqa: E402
import to_run as T  # noqa: E402
from build_rockers import BRACKET  # noqa: E402

RUN = CR.RUN
TOE = 3.0


def bushing_forces(c, side):
    """What the two bushings (centres at z = +-zb) and the side thrust put on the bracket, unfactored."""
    rod, dam = np.array(c["rod_N"]), np.array(c["damper_N"])
    fz = side * W.SIDE * float(np.linalg.norm(rod))
    zb = W.HUB_LEN / 2 - W.BUSH_LEN / 2
    M = np.cross([*W.points("rear")["rod"], 0], [0, 0, fz])
    d = np.array([-M[1], M[0]]) / zb
    return [((rod + dam)[:2] - s * d) / 2 for s in (1, -1)], fz


def members(X):
    """``{piece or tube: node mask}``."""
    out = {}
    ax = {"s": (0, (1, 2)), "f": (1, (0, 2)), "v": (2, (0, 1))}
    tub = {}
    sad = {}
    for q in K.SADDLES:
        p0, p1, back, across, _ = K.saddle(q)
        vt, vr, L = T.axis_coords(X, p0, p1)
        ang = np.degrees(np.arctan2((X - p0) @ across, (X - p0) @ back))
        r = K.TUBES[q][2]
        sad[q] = (vr > r - 0.03) & (vr < r + K.SADDLES[q][0] + 0.03) & (vt > -0.03) & (vt < L + 0.03) & (np.abs(ang) < K.SADDLES[q][1] + 0.3)
    for q in K.STUBS:
        p0, p1, r, w = K.tube(q)
        _, rr, _ = T.axis_coords(X, p0, p1)
        tub[q] = (rr < r + 0.03) & (rr > r - w - 0.03)
    inv = T.axis_coords(X, *K.tube("V")[:2])[1] < K.TUBES["V"][2] - 0.03
    for n, a, at, t, loop, cope in K.pieces():
        i, uv = ax[a]
        m = np.abs(X[:, i] - at) < t / 2 + 0.03
        poly = W.polyline(loop, 90)                       # fine: a coarse polygon misses the nodes on a round edge
        c = poly.mean(0)
        k = np.nonzero(m)[0]
        big = c + (poly - c) * (1 + 0.05 / np.linalg.norm(poly - c, axis=1))[:, None]
        m[k] = [W.inside(q, big) for q in X[k][:, uv]]
        for q in cope:
            p0, p1, r, _ = K.tube(q)
            m &= T.axis_coords(X, p0, p1)[1] > r - 0.03
        out[n] = m
    for q, m in tub.items():
        out["tube " + q] = m & (~inv if q != "V" else True)
    out.update({f"saddle {q}": m for q, m in sad.items()})
    out["pin"] = (np.hypot(X[:, 0], X[:, 1]) < W.BUSH_ID / 2 + 0.03) & (np.abs(X[:, 2]) < K.Z0 + 0.03)
    return out


def held_nodes(X):
    held = np.zeros(len(X), bool)
    for q in K.STUBS:
        p0, p1, r, _ = K.tube(q)
        t, rr, L = T.axis_coords(X, p0, p1)
        held |= (np.abs(t - L) < 0.05) & (rr < r + 0.1)
    return held


def cross_nodes(X):
    """The rear tab's nodes under the cross tube."""
    p, d, _ = K.cross()
    u = W.unit(d[:2])
    q = X[:, :2] - p[:2]
    return (np.abs(X[:, 2] + K.Z1) < 0.02) & (np.abs(q[:, 0] * u[1] - q[:, 1] * u[0]) < 5) & (np.abs(q @ u) < 30)


def run(size: float, nt: int):
    rd = os.path.join(RUN, f"BRACKET_{size:g}")
    os.makedirs(rd, exist_ok=True)
    t0 = time.time()
    X, el = CU.mesh("bracket", size, rd, os.path.join(W.BALANCIM, BRACKET["L"] + ".STEP"))
    srf = (*CR.surface(X, el), X)
    zb = W.HUB_LEN / 2 - W.BUSH_LEN / 2
    ld = W.loads("rear")
    names, F = [], []
    for c in ld["cases"]:
        for s in (0, 1, -1):
            f, fz = bushing_forces(c, s)
            q = sum(CR.bearing(srf, np.zeros(2), W.BUSH_ID / 2, sorted((k * (zb - 6), k * (zb + 6))), v, len(X)) for k, v in zip((1, -1), f))
            if s:                                                # the rocker leans on the tab the side load points at
                g, k = srf[3], np.sign(fz)
                on = (np.abs(g[:, 2] - k * K.Z0) < 0.02) & (np.hypot(g[:, 0], g[:, 1]) < 10)
                q += CR.axial(srf, on, fz, len(X))
            names.append(f"z{c['travel_mm']:+.0f}{['', '_side+', '_side-'][s]}")
            F.append(W.SF * q)
    held, on = held_nodes(X), cross_nodes(X)
    ids = np.nonzero(held)[0] + 1
    base = [f"SPC1,1,123,{i}" for i in ids]
    # the cross tube: a rod from the rear tab's outer face to the car's middle, held there across the car (both wheels in bump)
    n0 = len(X)
    p, d, ln = K.cross()
    od, wall, _ = K.CROSS
    m = p + ln * d
    tie = [f"GRID,{n0 + 1},,{p[0]:.4f},{p[1]:.4f},{p[2]:.4f}", f"GRID,{n0 + 2},,{m[0]:.4f},{m[1]:.4f},{m[2]:.4f}", f"SPC1,1,123,{n0 + 2}",
           f"PROD,9,1,{np.pi / 4 * (od ** 2 - (od - 2 * wall) ** 2):.3f}", f"CROD,{len(el) + 1},9,{n0 + 1},{n0 + 2}"]
    k = [str(v + 1) for v in np.nonzero(on)[0]]
    r = ["RBE2", str(len(el) + 2), str(n0 + 1), "123456", *k]
    tie += [",".join(r[:9])] + ["," + ",".join(r[a:a + 8]) for a in range(9, len(r), 8)]
    t1 = time.time()
    U = {}
    for var, extra in (("alone", []), ("cross", tie)):
        path = os.path.join(rd, f"bracket_{var}.fem")
        CR.deck(path, "rear", X, el, F, names, spc=base + extra)
        T.run_optistruct(path, nt)
        disp = CU.read_disp(path[:-4] + ".disp", n0 + 2 * bool(extra))[:, :n0]
        spc = T.read_opti(path[:-4] + ".spcf")
        hold = [*ids, n0 + 2] if extra else ids
        err = max(float(np.abs(np.sum([spc[i + 1].get(int(k), [0] * 6)[:3] for k in hold], 0) + F[i].sum(0)).max()) for i in range(len(F)))
        U[var] = disp[:, :, :3]
        print(f"  {var}: balance {err:.1f} N" + (f", cross tube carries {max(np.linalg.norm(spc[i + 1][n0 + 2][:3]) for i in range(len(F))):.0f} N" if extra else ""))
    np.savez_compressed(os.path.join(rd, "result.npz"), X=X, el=el, names=names, **{"U " + k: v for k, v in U.items()})
    print(f"  mesh and loads {t1 - t0:.0f} s, solver {time.time() - t1:.0f} s")
    return read(size)


def read(size: float):
    """The stresses from the saved displacements (``result.npz``), judged piece by piece."""
    rd = os.path.join(RUN, f"BRACKET_{size:g}")
    z = np.load(os.path.join(rd, "result.npz"))
    X, el, names = z["X"], z["el"], z["names"].tolist()
    U = {k: z["U " + k] for k in ("alone", "cross")}
    S = {k: np.array([CU.nodal_tensor(X, el, d, CR.E, CR.NU) for d in u]) for k, u in U.items()}
    held, on = held_nodes(X), cross_nodes(X)
    # one wheel in bump with the cross tube = half of (both wheels) + half of (left up, right down: the tube's middle floats)
    S["one wheel, cross"], U["one wheel, cross"] = (S["alone"] + S["cross"]) / 2, (U["alone"] + U["cross"]) / 2
    corner = np.zeros(len(X), bool)
    corner[np.unique(el[:, :4])] = True
    mem = {k: m & corner for k, m in members(X).items()}
    res = {"size_mm": size, "nodes": len(X), "tetras": len(el), "unassigned_nodes": int((corner & ~np.any(list(mem.values()), 0)).sum()), "variants": {}}
    nohold = ~held & (cKDTree(X[held]).query(X)[0] > 8)
    VMs = {}
    for var, s in S.items():
        a, b, c_, d, e, f = np.moveaxis(s, 2, 0)
        VM = VMs[var] = np.sqrt(0.5 * ((a - b) ** 2 + (b - c_) ** 2 + (c_ - a) ** 2) + 3 * (d * d + e * e + f * f))
        out = res["variants"][var] = {"pivot_moves_mm": round(float(np.linalg.norm(U[var][:, mem["pin"] & (np.abs(X[:, 2]) < 2)], axis=2).max()), 3), "pieces": {}}
        for n, m in mem.items():
            if n == "pin":
                continue
            rest = np.any([v for k, v in mem.items() if k != n], 0)
            dist = cKDTree(X[rest]).query(X)[0]
            ok = m & ~rest & (dist > TOE) & nohold
            if var != "alone":                                   # nor beside the cross tube's rigid weld line
                ok &= cKDTree(X[on]).query(X)[0] > TOE
            if n.startswith("tab") or n == "boss":
                ok &= np.hypot(X[:, 0], X[:, 1]) > W.BUSH_ID / 2 + TOE
            # weld toes: 0.4 t and 1.0 t from the joint line, extrapolated to it (not beside the clamped pin)
            t = {"tab": K.T_TAB, "web": K.T, "cap": K.T}.get(n[:3], K.TUBES[n[5:]][3] if n[:4] == "tube" else K.SADDLES[n[7:]][0] if n[:6] == "saddle" else 0)
            hot = 0.0
            if t:
                w = m & ~rest & nohold & (np.hypot(X[:, 0], X[:, 1]) > W.BUSH_ID / 2 + TOE + t)
                if var != "alone":
                    w &= cKDTree(X[on]).query(X)[0] > TOE
                near, far = (np.nonzero(w & (np.abs(dist - q * t) < 0.3 * t))[0] for q in (0.4, 1.0))
                if len(near) and len(far):
                    d2, j = cKDTree(X[far]).query(X[near])
                    a4, a10 = VM[:, near], VM[:, far[j]]
                    hot = float(np.where(d2 < 1.2 * t, np.maximum(1.67 * a4 - 0.67 * a10, a4), 0).max())
            v = np.where(ok, VM.max(0), 0)
            k = int(v.argmax())
            P1 = float(np.abs(np.linalg.eigvalsh(np.moveaxis(s[:, k][:, [0, 3, 5, 3, 1, 4, 5, 4, 2]], 1, 0).reshape(3, 3, -1).transpose(2, 0, 1))).max()) / W.SF
            out["pieces"][n] = {"MPa": round(float(v[k]), 1), "at": X[k].round(1).tolist(), "case": names[int(VM[:, k].argmax())],
                                "to_joint_mm": round(float(dist[k]), 1), "weld_toe_MPa": round(hot), "weld_swings": int(round(2e6 * (CR.FAT / (CR.GAMMA * max(hot, 1) / W.SF)) ** 3, -3)), "swings_0_to_3g": int(round(2e6 * (CR.FAT / (CR.GAMMA * P1)) ** 3, -3))}
    np.savez_compressed(os.path.join(rd, "stress.npz"), X=X, el=el, **{"VM " + k: v for k, v in VMs.items()})
    with open(os.path.join(rd, "result.json"), "w", encoding="utf-8") as fh:
        json.dump(res, fh, indent=1)
    print(f"{size:g} mm: {len(X)} nodes, {len(el)} tetras; unassigned {res['unassigned_nodes']}; "
          f"pivot moves {({k: v['pivot_moves_mm'] for k, v in res['variants'].items()})}")
    print(f"   {'MPa':13s}" + "".join(f"{v:>40s}" for v in S))
    for n in res["variants"]["alone"]["pieces"]:
        print(f"   {n:13s}" + "".join(f"{q['MPa']:>5.0f} {str(q['at']):>21s} toe{q['weld_toe_MPa']:>4d} {q['weld_swings'] // 1000:>5d}k" for q in (v["pieces"][n] for v in res["variants"].values())))
    return res


def picture(size: float, var: str = "alone", top: float = 210.0, name: str | None = None):
    """The highest von Mises of the cases (x SF) on the surface; the pin that stands in for sleeve and bolt grey."""
    z = np.load(os.path.join(RUN, f"BRACKET_{size:g}", "stress.npz"))
    X, el, vm = z["X"], z["el"], z["VM " + var].max(0)
    tri = CR.surface(X, el)[0]
    ramp = np.array([[40, 70, 160], [60, 160, 200], [120, 200, 110], [245, 210, 70], [215, 50, 40]], float)
    x = np.clip(vm[tri].mean(1) / top, 0, 1)
    col = np.stack([np.interp(x, np.linspace(0, 1, 5), ramp[:, i]) for i in range(3)], 1)
    col[vm[tri].mean(1) > top] = [225, 20, 150]
    g = X[tri].mean(1)
    col[np.hypot(g[:, 0], g[:, 1]) < W.BUSH_ID / 2 + 0.05] = 170
    near = np.all(np.abs(g - [-25, -5, 15]) < [85, 85, 70], axis=1)

    def R(right, up):
        r, u = T.unit(right), T.unit(up)
        u = T.unit(u - (u @ r) * r)
        return np.array([r, u, np.cross(r, u)])
    if name is None:                                             # one view each for the slides: the stress and the pieces
        from PIL import Image
        pal = {"tab": (47, 98, 181), "web": (120, 170, 80), "cap": (120, 170, 80), "sad": (225, 130, 40), "bos": (150, 90, 170), "tub": (190, 195, 200), "pin": (110, 110, 110)}
        parts = np.full((len(tri), 3), 190.0)
        for n, m in members(X).items():
            if n[:3] != "tub":
                parts[m[tri].all(1)] = pal[n[:3]]
        os.makedirs(os.path.join(RUN, "img_rockers", "t"), exist_ok=True)
        for n, c, v in (("stress", col, R([-0.75, 0.0, 0.66], [0.25, 1, 0.3])), ("parts", parts, R([-0.75, 0.0, 0.66], [0.25, 1, 0.3])), ("parts_front", parts, R([0.8, 0, 0.6], [0, 1, -0.25]))):
            f = os.path.join(RUN, "img_rockers", "t", f"bracket_{n}.png")
            T.render(f, X, tri[near], c[near], [("", v)], "", px=0.12)
            im = Image.open(f).convert("RGB")
            box = Image.eval(im.crop((0, 24, *im.size)).convert("L"), lambda p: 255 * (p < 250)).getbbox()
            im.crop((box[0], box[1] + 24, box[2], box[3] + 24)).save(f)
    T.render(name or os.path.join(W.BALANCIM, f"{BRACKET['L']}_stress.png"), X, tri[near], col[near],
             [("from behind", R([-1, 0, 0], [0, 1, 0])), ("isometric", R([-0.75, 0.0, 0.66], [0.25, 1, 0.3])), ("from the outside of the car", R([0, 0, 1], [0, 1, 0]))],
             f"rear pivot bracket ({var}): highest von Mises, 3 g bump x {W.SF:g}; blue 0, green {top / 2:.0f}, red {top:.0f} (yield), magenta over", px=0.2)


# ------------------------------------------------------------------------------ clearance
def clearance() -> dict:
    """Smallest gap (mm) from the bracket's surface to what moves beside it, and the travel where it happens."""
    import rocker_clearance as RC
    import rocker_plate_study as RP

    from apps.vdstudio.engine import geometry as G
    e = W.eyes("rear")
    R0, o = W.frame("rear")
    B = RC.cloud(os.path.join(W.BALANCIM, BRACKET["L"] + ".STL"), 1.5)
    keep = ~((np.hypot(B[:, 0], B[:, 1]) < W.BUSH_ID / 2 + 0.1) & (np.abs(B[:, 2]) < K.Z1 + 0.1))
    for q in K.STUBS:                                            # the file holds the tubes' stubs and the pin too
        p0, p1, r, _ = K.tube(q)
        keep &= T.axis_coords(B, p0, p1)[1] > r + 0.05
    B = B[keep] @ R0 + o
    tree = cKDTree(B)
    out = {}

    def note(k, pts, z):
        v = float(tree.query(pts)[0].min())
        if k not in out or v < out[k][0]:
            out[k] = (round(v, 1), z)
    fr = RC.cloud(os.path.join(RC.STL, "chassi.STL"), 1.5, (B.min(0) - 30, B.max(0) + 30))
    q = (fr - o) @ R0.T
    welded = np.any([T.axis_coords(q, *K.tube(n)[:2])[1] < 13.5 for n in K.STUBS], 0)
    note("the frame's other tubes", fr[~welded], 0)
    D = RC.cloud(os.path.join(RC.STL, "amortecedor.STL"), 3.0)
    lo = D[:, 1] < RC.DAMPER_SPLIT
    poly = W.polyline(W.outline("rear"), 24)
    h0, h1, r = W.GAP / 2, W.GAP / 2 + W.T_PLATE, W.HUB_OD["rear"] / 2
    th = np.linspace(0, 2 * np.pi, 72)
    grid = np.vstack([np.c_[poly * k, np.full(len(poly), z)] for z in (-h1, h1) for k in np.linspace(0.1, 1, 40)])
    grid = np.vstack([grid[[W.inside(p, poly * 1.001) for p in grid[:, :2]]],
                      *[np.c_[poly, np.full(len(poly), s * k)] for s in (-1, 1) for k in np.linspace(h0, h1, 4)]])
    hub = np.vstack([np.c_[r * np.cos(th), r * np.sin(th), 0 * th + k] for k in np.linspace(-W.HUB_LEN / 2, W.HUB_LEN / 2, 27)])
    geo = G.resolve(RP.project_with_steering())
    corner = geo.corner("RL")
    lo_z, hi_z = (round(v, 1) for v in RC.stops(corner, e))
    travels = sorted({*RC.TRAVELS, lo_z, hi_z})
    _, ps = RC.poses(corner, e, travels)
    end = e["damper_chassis"]
    # the upper wishbone's rear leg (Ø 16 assumed) from 25 mm off its pivot, turned over the travel about the fore-aft axis
    u0, u1 = (np.array(v) @ R0 + o for v in ((-30.6, -44.0, 22.3), (89.8, -319.0, -5.7)))
    v = W.unit(u1 - u0)
    for deg in np.linspace(-12, 12, 9):
        c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        t = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ v
        a = W.unit(np.cross(t, [0, 1.0, 0]))
        n = np.cross(t, a)
        note("the upper wishbone's rear leg", np.vstack([u0 + q * t + 8 * (np.cos(f) * a + np.sin(f) * n) for q in np.linspace(25, 120, 60) for f in np.linspace(0, 6, 12)]), round(float(deg)))
    for z, (_, R, rr, d, m) in zip(travels, ps):
        y = W.unit(end - d)
        s = W.unit(R[2] - (R[2] @ y) * y)
        M = np.array([np.cross(y, s), y, s])
        note("the rocker's plates", grid @ R + o, z)
        note("the rocker's hub", hub @ R + o, z)
        note("the coil-over", np.vstack([D[lo] @ M + d, (D[~lo] - [0, RC.DAMPER_EYE, 0]) @ M + end]), z)
        note("the pushrod", np.vstack([m + t * (rr - m) + 8 * np.array([0, np.cos(a), np.sin(a)]) for t in np.linspace(0.15, 1, 40) for a in np.linspace(0, 6, 8)]), z)
    return {"stops_mm": (lo_z, hi_z), "gaps": out}


# ---------------------------------------------------------------------------- frame tubes
FAR = {"V": (-201, 1325, -53.4), "T1": (-98.9, 1231, -386.7), "T2": (-116, 830.4, -1033.7), "D": (-280, 1223, -262.4), "D2": (-239, 1159, -53.4)}
NODE = np.array([-236.0, 1345.0, -254.4])                       # chassis frame
WALL = {"V": 1.9, "T1": 1.9, "T2": 1.9, "D": 1.9, "D2": 1.2}     # measured on the chassis part


def frame() -> dict:
    """Highest stress (MPa, x SF) in each tube at the node: ``{variant: {tube: (far ends fixed, pinned)}}``."""
    E, G, N = 205000.0, 79500.0, NODE
    R, o = W.frame("rear")

    def sk(r):
        return np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
    ld = W.loads("rear")["cases"]
    od, wall, _ = K.CROSS
    p, d, ln = K.cross()
    pc = p @ R + o
    res = {}
    for pinned in (False, True):
        Ks, parts = np.zeros((6, 6)), {}
        for n, f in FAR.items():
            v = np.array(f) - N
            L = np.linalg.norm(v)
            v = v / L
            ro, ri = 12.7, 12.7 - WALL[n]
            A, inertia = np.pi * (ro ** 2 - ri ** 2), np.pi / 4 * (ro ** 4 - ri ** 4)
            a = W.unit(np.cross(v, [0, 0, 1] if abs(v[2]) < 0.9 else [1, 0, 0]))
            Q = np.kron(np.eye(2), np.array([v, a, np.cross(v, a)]))
            k = np.zeros((6, 6))
            q, m, t = (3, 3, 3) if pinned else (12, 6, 4)
            EI = E * inertia
            k[0, 0], k[3, 3] = E * A / L, 0 if pinned else G * 2 * inertia / L
            k[1, 1] = k[2, 2] = q * EI / L ** 3
            k[4, 4] = k[5, 5] = t * EI / L
            k[1, 5] = k[5, 1] = m * EI / L ** 2
            k[2, 4] = k[4, 2] = -m * EI / L ** 2
            parts[n] = (k @ Q, A, inertia, ro)
            Ks += Q.T @ k @ Q
        B = np.concatenate([[1.0, 0, 0], -sk(pc - N)[0]])[None]
        Kc = Ks + B.T @ B * E * np.pi / 4 * (od ** 2 - (od - 2 * wall) ** 2) / ln
        for c in ld:
            F = -np.array(c["pivot_N"]) @ R * W.SF
            f = np.r_[F, np.cross(o - N, F)]
            ua, uc = np.linalg.solve(Ks, f), np.linalg.solve(Kc, f)
            for var, u in (("alone", ua), ("cross", uc), ("one wheel, cross", (ua + uc) / 2)):
                for n, (kq, A, inertia, ro) in parts.items():
                    g = kq @ u
                    s = np.hypot(abs(g[0]) / A + np.hypot(g[4], g[5]) * ro / inertia, 3 ** 0.5 * abs(g[3]) * ro / (2 * inertia))
                    q = res.setdefault(var, {}).setdefault(n, [0, 0])
                    q[pinned] = max(q[pinned], round(float(s)))
    return res


def joints() -> dict:
    """Hand checks, x SF: ``{name: (value, limit, unit)}``."""
    f = W.SF * max(float(np.linalg.norm(c["pivot_N"])) for c in W.loads("rear")["cases"])
    lever = abs(K.WEB_Y["web_top"] - K.WEB_Y["web_bottom"])
    couple = f * abs(K.TUBES["V"][0][2]) / lever                 # as if the webs alone carried the offset
    ln = K.WEB_X[1] - K.WEB_X[0]
    r = {n: c[1] for n, c in (("rear", K.REAR[0]), ("front", K.FRONT[0]))}
    return {"rear tab 6 mm, tear-out": (f / 2 / (2 * K.T_TAB * (r["rear"] - W.BOLT / 2)), 0.577 * CR.SY, "MPa"),
            "rear tab 6 mm, bearing": (f / 2 / (W.BOLT * K.T_TAB), 1.5 * CR.SY, "MPa"),
            "webs to saddle, 4 mm fillet outside only, the webs taking the whole offset": (couple / (0.7 * 4 * ln), 0.577 * CR.SY, "MPa")}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--size", type=float, default=2.2)
    p.add_argument("--nt", type=int, default=6)
    p.add_argument("--clearance", action="store_true")
    p.add_argument("--frame", action="store_true")
    p.add_argument("--read", action="store_true", help="judge the saved run again, no solve")
    p.add_argument("--picture", action="store_true")
    a = p.parse_args()
    if a.read:
        read(a.size)
    elif a.picture:
        picture(a.size)
        picture(a.size, "cross", name=os.path.join(RUN, "bracket_cross.png"))
    elif a.clearance or a.frame:
        for n, f in (("clearance", clearance), ("frame", frame), ("joints", joints)):
            if getattr(a, n if n != "joints" else "frame"):
                r = f()
                with open(os.path.join(RUN, f"bracket_{n}.json"), "w", encoding="utf-8") as fh:
                    json.dump(r, fh, indent=1)
                print(json.dumps(r, indent=1))
    else:
        run(a.size, a.nt)
