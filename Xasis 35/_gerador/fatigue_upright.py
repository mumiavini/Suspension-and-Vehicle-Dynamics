r"""
Weld fatigue of the fabricated uprights: the structural hot-spot stress method (IIW), on the
fine-mesh static results (``simulate_upright.py --fine 1.7`` then ``--gather``).

- A weld toe is every sharp inside corner of the joined solid where two pieces meet (more than 35 deg;
  the folds' radii and the turned bearing shoulder are not welds). As in the static runs, 3 mm round the bolt
  holes are left out: the load enters the model there. The front housing weld passes the inner M6 hole that close.
- At each toe, on both plates, the stress is read on the surface 0.4 t and 1.0 t away, square to the toe,
  and extrapolated to it: 1.67 s(0.4 t) - 0.67 s(1.0 t). That leaves out the sharp corner's own peak, which
  the S-N curve already contains. t = 3 mm everywhere, which reads thicker plates too close: safe side.
- Range: the largest principal stress of the difference between any two of the load cases, at the real
  loads (no 1.5), or between a case and no load.
- Static: the von Mises stress of the same extrapolated reading, loads x 1.5, against yield. Unlike the peak
  in a sharp corner it hardly depends on the mesh.
- Life: N = 2e6 (FAT / (gamma dS))^3. FAT 90: load-carrying fillet weld, toe. FAT 71: the same joint
  welded from one side only with full penetration and an INSPECTED root (the box is closed: its inside
  cannot be welded). FAT 36: the same with the root not inspected. gamma = 1.25 and the cycle target are
  our choice (design_intent). The FAT numbers are the IIW 2008 recommendations' as quoted in secondary
  sources: check them in the original before relying on the lives.

Writes ``TO\run\fatigue_<cid>.json`` and ``.npz``.
Usage:  python fatigue_upright.py [--corners FL RL]
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import check_upright as K  # noqa: E402
import upright_weldment as U  # noqa: E402

FAT = {"toe": 90.0, "one side": 71.0, "root not inspected": 36.0}
GAMMA = 1.25
N_TARGET = 100_000        # design_intent: 20 worst-case swings per km for 5000 km
T_REF = 3.0


def tri_stress(V, tri, nrm, tree, S, P, N, k=24):
    """Tensors S (cases, nodes, 6) at the points P on the skin, on a face whose normal is N."""
    _, near = tree.query(P, k=k)
    a, b, c = (V[tri[near][..., i]] for i in range(3))                       # m, k, 3
    n = nrm[near]
    h = np.einsum("mki,mki->mk", P[:, None] - a, n)
    q = P[:, None] - h[..., None] * n
    area = np.einsum("mki,mki->mk", np.cross(b - a, c - a), n)
    l0 = np.einsum("mki,mki->mk", np.cross(b - q, c - q), n) / area
    l1 = np.einsum("mki,mki->mk", np.cross(c - q, a - q), n) / area
    L = np.stack([l0, l1, 1 - l0 - l1], -1)
    bad = (L.min(-1) < -0.02) | (np.abs(h) > 0.25) | (np.einsum("mki,mi->mk", n, N) < 0.9)
    j = np.where(bad, 9e9, np.abs(h)).argmin(1)
    r = np.arange(len(P))
    ok = ~bad[r, j]
    return np.einsum("cmni,mn->cmi", S[:, tri[near[r, j]]], L[r, j]), ok


def run(cid: str) -> dict:
    rd = os.path.join(K.RUN, "fine_1.7", f"PART_{cid}")
    z, d = np.load(os.path.join(rd, "result.npz")), U.definition(cid)
    setup = json.load(open(os.path.join(K.TO, "to_setup.json"), encoding="utf-8"))
    m = setup["materials"][setup["material"]]
    X, el, names = z["X"], z["el"], [str(n) for n in z["names"][:8]]
    F = U.Frame(cid)
    u = np.load(os.path.join(rd, "disp.npz"))["u"].astype(float) @ F.R.T     # upright frame
    S = np.array([K.nodal_tensor(X, el, u[i], m["E_GPa"] * 1000.0, m["nu"]) for i in range(8)]) / setup["safety_factor"]
    vm = z["VM"][:8] / setup["safety_factor"]
    a, b, c, e, f, g = S.transpose(2, 0, 1)
    got = np.sqrt(0.5 * ((a - b) ** 2 + (b - c) ** 2 + (c - a) ** 2) + 3 * (e * e + f * f + g * g))
    assert np.abs(got - vm).max() < 0.05 * vm.max(), "stresses do not match the static run's"
    S, names = np.concatenate([S, np.zeros((1, *S.shape[1:]))]), names + ["no load"]
    # the skin and its sharp inside corners
    fc = np.vstack([el[:, k] for k in ([0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2])])
    own = np.tile(np.arange(len(el)), 4)
    _, first, cnt = np.unique(np.sort(fc, 1), axis=0, return_index=True, return_counts=True)
    tri = fc[first[cnt == 1]]
    n = np.cross(X[tri[:, 1]] - X[tri[:, 0]], X[tri[:, 2]] - X[tri[:, 0]])
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    cen = X[tri].mean(1)
    flip = np.einsum("ij,ij->i", n, cen - X[el[own[first[cnt == 1]], :4]].mean(1)) < 0
    n[flip] *= -1                                                # outward
    E = np.sort(np.vstack([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]]), 1)
    ft = np.tile(np.arange(len(tri)), 3)
    o = np.lexsort((E[:, 1], E[:, 0]))
    E, ft = E[o], ft[o]
    p = np.nonzero((E[1:] == E[:-1]).all(1))[0]
    ed, f1, f2 = E[p], ft[p], ft[p + 1]
    ang = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", n[f1], n[f2]), -1, 1)))
    inside = np.einsum("ij,ij->i", cen[f2] - cen[f1], n[f1]) > 0
    mid = X[ed].mean(1)
    r = np.hypot(mid[:, 1], mid[:, 2])
    turned = (r < d["ring"]["bore"] + 0.5) & (mid[:, 0] > d["ring"]["s"][0] - 0.1) & (mid[:, 0] < d["ring"]["s"][1] + 0.1)
    holes = [(d["lugs"][i], d["lug_s"], 2.5, (1, 2), 0) for i in range(2)]             # M6: along s
    J = d["joints"]
    vs = [(J["LBJ"], d["lbj_ears"]["upper"]["v"]), (J["LBJ"], d["lbj_ears"]["lower"]["v"]), *((J["LINK"], v) for v in d["link_ears_v"])]
    holes += [(j[:2], (v - 3, v + 3), 4.0, (0, 1), 2) for j, v in vs]                  # the clevis bolts: along v
    hole = np.zeros(len(mid), bool)
    for c0, (lo, hi), rad, ax, al in holes:
        hole |= (np.hypot(mid[:, ax[0]] - c0[0], mid[:, ax[1]] - c0[1]) < rad + 3) & (mid[:, al] > lo - 1) & (mid[:, al] < hi + 1)
    for e in U.DS["corners"][cid]["joints"]["UBJ"]["ears"]:                            # upper ball joint
        p0, p1 = F.to_local(e["a"]), F.to_local(e["b"])
        L = np.linalg.norm(p1 - p0)
        t = (mid - p0) @ (p1 - p0) / L
        hole |= (np.linalg.norm(mid - p0 - t[:, None] * (p1 - p0) / L, axis=1) < (5.0 if d["ubj"] == "stud" else 4.0) + 3) & (t > -1) & (t < L + 1)
    w = inside & (ang > 35) & ~turned & ~hole
    ed, f1, f2, mid = ed[w], f1[w], f2[w], mid[w]
    along = X[ed[:, 1]] - X[ed[:, 0]]
    length = np.linalg.norm(along, axis=1)
    along /= length[:, None]
    tree = cKDTree(cen)
    rows, static = [], {"MPa": 0.0}
    for face in (f1, f2):
        N = n[face]
        t = np.cross(N, along)                                   # in the face, square to the toe, away from it
        t *= np.sign(np.einsum("ij,ij->i", t, cen[face] - mid))[:, None]
        s1, ok1 = tri_stress(X, tri, n, tree, S, mid + 0.4 * T_REF * t, N)
        s2, ok2 = tri_stress(X, tri, n, tree, S, mid + 1.0 * T_REF * t, N)
        hs = 1.67 * s1 - 0.67 * s2
        hs = np.where((ok2 & ok1)[None, :, None], hs, s1)        # a narrow face: the near reading alone
        best, pair = np.zeros(len(mid)), np.zeros((len(mid), 2), int)
        for i in range(len(names)):
            for j in range(i):
                x = hs[i] - hs[j]
                M = np.stack([x[:, [0, 3, 5]], x[:, [3, 1, 4]], x[:, [5, 4, 2]]], 1)
                q = np.abs(np.linalg.eigvalsh(M)).max(1)
                up = (q > best) & ok1
                best[up], pair[up] = q[up], (i, j)
        rows.append((best, pair, ok1))
        q = hs[:8] * setup["safety_factor"]                      # static: von Mises of the same reading, loads x 1.5
        v = np.sqrt(0.5 * ((q[..., 0] - q[..., 1]) ** 2 + (q[..., 1] - q[..., 2]) ** 2 + (q[..., 2] - q[..., 0]) ** 2)
                    + 3 * (q[..., 3:] ** 2).sum(-1)) * ok1
        i, j = np.unravel_index(v.argmax(), v.shape)
        if v[i, j] > static["MPa"]:
            static = {"MPa": round(float(v[i, j]), 1), "case": names[i], "at_sfv": mid[j].round(1).tolist()}
    side = (rows[1][0] > rows[0][0]).astype(int)
    k = np.arange(len(mid))
    ds = np.array([rows[0][0], rows[1][0]])[side, k]
    pair = np.array([rows[0][1], rows[1][1]])[side, k]
    read = rows[0][2] | rows[1][2]
    spots = []
    for i in np.argsort(-ds):
        if all(np.linalg.norm(mid[i] - mid[q]) > 12 for q in spots):
            spots.append(i)
        if len(spots) == 8:
            break
    life = lambda x, cl: 2e6 * (FAT[cl] / (GAMMA * x)) ** 3
    top = float(ds.max())
    res = {"weld_toe_length_mm": round(float(length.sum())), "read_share": round(float(length[read].sum() / length.sum()), 3),
           "range_max_MPa": round(top, 1), "static_weld_stress": static, "gamma": GAMMA, "FAT": FAT, "target_cycles": N_TARGET,
           "cycles": {c: int(round(life(top, c), -3)) for c in FAT},
           "allowed_range_MPa": {c: round(FAT[c] / GAMMA * (2e6 / N_TARGET) ** (1 / 3), 1) for c in FAT},
           "spots": [{"range_MPa": round(float(ds[i]), 1), "at_sfv": mid[i].round(1).tolist(),
                      "between": [names[pair[i, 0]], names[pair[i, 1]]]} for i in spots]}
    json.dump(res, open(os.path.join(K.RUN, f"fatigue_{cid}.json"), "w"), indent=1)
    np.savez_compressed(os.path.join(K.RUN, f"fatigue_{cid}.npz"), a=X[ed[:, 0]], b=X[ed[:, 1]], ds=ds)
    print(cid, json.dumps({k: v for k, v in res.items() if k != "spots"}))
    for s in res["spots"]:
        print("   ", s)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--corners", nargs="+", default=["FL", "RL"])
    for cid in ap.parse_args().corners:
        run(cid)
