r"""
Pictures of the rocker simulations (``check_rockers.py`` results) for ``build_rocker_deck.js``, into
``TO\run\img_rockers``. Every colour comes from the solver's results; same stress scale as the
uprights' (0 .. 210 MPa, magenta above). The clamped bolt stand-ins are grey.

pyvista is not part of the project's environment (run ``check_rockers.py`` for both axles first):
    uv run --no-project --with pyvista --with scipy --with pillow --with matplotlib python render_rockers.py [what ...]
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import render_upright as V  # noqa: E402

RUN = V.RUN
V.OUT = os.path.join(RUN, "img_rockers")
GREY, HELD, LOAD = "#aab4bc", "#2f62b5", "#cf4a1e"
VIEW = {"iso": (0.55, 0.75, 0.35), "side": (0, -1, 0), "back": (-0.5, -0.8, 0.4), "edge": (0.25, 0.35, 0.95)}
M = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)          # rocker frame -> picture: its Y up, its Z towards -y
MESH = "1.7"


def geometry() -> dict:
    """The shapes' numbers from rocker_weldment.py, which needs the project's own environment."""
    import subprocess
    py = os.path.join(os.path.dirname(V.FOLDER), ".venv", "Scripts", "python.exe")
    code = ("import sys,json;sys.path.insert(0,sys.argv[1]);import rocker_weldment as W;"
            "print(json.dumps({a:{'P':{k:v.tolist() for k,v in W.points(a).items()},'hub':W.HUB_OD[a],'boss':W.BOSS_OD[a],"
            "'eyes':{k:v.tolist() for k,v in W.eyes(a).items()},'R':W.frame(a)[0].tolist(),'gap':W.GAP,'t':W.T_PLATE,"
            "'hub_len':W.HUB_LEN,'hub_id':W.HUB_ID,'boss_len':W.BOSS_LEN,'stack':W.ROD_STACK_OD,'sleeve':W.EYE_SLEEVE_OD} for a in ('front','rear')}))")
    return json.loads(subprocess.run([py, "-c", code, HERE], capture_output=True, text=True, check=True).stdout)


class Rocker:
    def __init__(self, axle, g):
        rd = os.path.join(RUN, f"ROCKER_{axle}_{MESH}")
        z = np.load(os.path.join(rd, "result.npz"))
        self.axle, self.g, self.X, self.vm, self.tri = axle, g, z["X"], z["VM"], V.skin(z["el"])
        self.res = json.load(open(os.path.join(rd, "result.json"), encoding="utf-8"))
        self.rd = rd
        c = self.X[self.tri].mean(1)
        r = {k: np.linalg.norm(c[:, :2] - np.array(p), axis=1) for k, p in g["P"].items()}
        a, h = np.abs(c[:, 2]), g["gap"] / 2
        k = np.full(len(c), "plate", dtype=object)
        k[a < h - 0.01] = "web"
        k[r["pivot"] < g["hub"] / 2 + 0.05] = "hub"
        k[(r["rod"] < g["boss"] / 2 + 0.05) & (a < h - 0.01)] = "boss"
        k[(r["rod"] < g["stack"] / 2 + 0.05) & (a < h - g["boss_len"] - 0.01)] = "stand-in"
        k[(r["damper"] < g["sleeve"] / 2 + 0.05) & (a < h - 0.01)] = "stand-in"
        self.kind, self.r, self.c = k, r, c

    def poly(self, sel=None, u=None, scale=0.0, **data):
        t0 = self.tri if sel is None else self.tri[sel]
        ids, inv = np.unique(t0, return_inverse=True)
        t = inv.reshape(-1, 3)
        P = self.X[ids] + (scale * u[ids] if u is not None else 0.0)
        m = pv.PolyData(P @ M.T, np.hstack([np.full((len(t), 1), 3), t]).ravel())
        for k, v in data.items():
            m[k] = v[ids]
        return m

    def disp(self):
        n = len(self.X)
        out, cur = [], None
        with open(os.path.join(self.rd, "rocker.disp")) as f:
            for ln in f:
                if ln.startswith("$SUBCASE"):
                    cur = np.zeros((n, 3))
                    out.append(cur)
                elif cur is not None:
                    p = ln.split()
                    if len(p) >= 4 and p[0].isdigit():
                        cur[int(p[0]) - 1] = [float(x) for x in p[1:4]]
        return out


def stl(path):
    m = pv.read(path)
    if np.abs(m.points).max() < 5:
        m.points *= 1000
    return m


def car(axle, g):
    """The rocker and its coil-over in the frame, the chassis frame turned half round about Y (Z up, X left)."""
    T = np.diag([-1.0, 1.0, -1.0])
    e = {k: np.array(v) for k, v in g["eyes"].items()}
    R, o = np.array(g["R"]), np.array(g["eyes"]["rocker_pivot"])
    ch = stl(os.path.join(RUN, "clearance", "chassi.STL"))
    f = (o + e["damper_chassis"]) / 2 + ([0, 0, -45] if axle == "rear" else [0, 0, 0])     # Z down: the rear rocker stands above its pivot
    ch = ch.clip_box([v for i in range(3) for v in (f[i] - 260, f[i] + 260)], invert=False).extract_surface(algorithm="dataset_surface")
    rk = stl(os.path.join(V.FOLDER, "BALANCIM", {"front": "BALANCIM_DIANTEIRO", "rear": "BALANCIM_TRASEIRO"}[axle] + ".STL"))
    rk.points = rk.points @ R + o
    D = stl(os.path.join(RUN, "clearance", "amortecedor.STL"))
    a, d = e["rocker_damper"], e["damper_chassis"]
    y = (d - a) / np.linalg.norm(d - a)
    q = -R[2] - (-R[2] @ y) * y
    q /= np.linalg.norm(q)
    B = np.array([np.cross(y, q), y, q])
    P = D.points
    up = P[:, 1] > 110
    D.points = np.where(up[:, None], (P - [0, 220.0, 0]) @ B + d, P @ B + a)
    F = D.faces.reshape(-1, 4)[:, 1:]
    same = up[F].all(1) | ~up[F].any(1)                          # drop the triangles stretched between the halves
    D = pv.PolyData(D.points, np.hstack([np.full((same.sum(), 1), 3), F[same]]).ravel())
    rod = pv.Line(e["rod_mount"], e["rocker_rod"]).tube(radius=8)
    items = []
    for m, c in ((ch, GREY), (rk, LOAD), (D, "#4a535c"), (rod, "#3e9c80")):
        m = m.triangulate()
        m.points = m.points @ T.T
        items.append((m, dict(color=c)))
    for v, d_ in (("a", (0.75, 0.6, 0.45) if axle == "rear" else (0.55, -0.8, 0.45)), ("b", (-0.6, 0.75, 0.35) if axle == "rear" else (-0.5, -0.85, 0.3))):
        V.shot(f"{axle}_car_{v}.png", items, d_, focus=f @ T.T, scale=205 if axle == "rear" else 180, size=(1400, 1200))


def main(what):
    os.makedirs(V.OUT, exist_ok=True)
    G = geometry()
    do = lambda k: not what or k in what
    for ax in ("front", "rear"):
        if do("car"):
            car(ax, G[ax])
        q = Rocker(ax, G[ax])
        solid, stand = q.kind != "stand-in", q.kind == "stand-in"
        grey = (q.poly(stand), dict(color=GREY))
        if do("parts"):
            col = {"plate": "#2f62b5", "hub": "#f1932f", "boss": "#3e9c80", "web": "#cf4a1e", "stand-in": GREY}
            full = q.poly()
            its = [(full, dict(color="#2f62b5", opacity=0.0))] + [(q.poly(q.kind == k), dict(color=c)) for k, c in col.items() if (q.kind == k).any()]
            for v in ("iso", "edge"):
                V.shot(f"{ax}_parts_{v}.png", its, VIEW[v], edges=full)
        if do("mesh"):
            m = q.poly()
            V.shot(f"{ax}_mesh.png", [(m, dict(color="#c9d3da", show_edges=True, edge_color="#2b3a44", line_width=0.6))], VIEW["iso"], size=(1500, 1300))
        if do("setup"):
            r, a = q.r, np.abs(q.c[:, 2])
            bush = (np.abs(r["pivot"] - G[ax]["hub_id"] / 2) < 0.3) & (a > G[ax]["hub_len"] / 2 - 12)
            rod = (np.abs(r["rod"] - G[ax]["stack"] / 2) < 0.3) & (a < 6)
            dam = (np.abs(r["damper"] - G[ax]["sleeve"] / 2) < 0.3) & (a < 12)
            on = bush | rod | dam
            full = q.poly()
            its = [(full, dict(color="#d3dadf", opacity=0.45)), (q.poly(on), dict(color=LOAD))]
            c = q.res["loads"]["cases"][0]
            for k in ("rod", "damper", "pivot"):
                f = np.array(c[k + "_N"])
                L = 11 + 42 * np.linalg.norm(f) / 10044
                d = M @ (f / np.linalg.norm(f))
                p = M @ np.array([*G[ax]["P"][k], 0.0])
                off = 16 if k == "pivot" else 11
                its.append((pv.Arrow(start=p + off * d, direction=d, scale=L, tip_length=0.35, tip_radius=0.12, shaft_radius=0.045), dict(color="#14171a")))
            h = G[ax]["hub"] / 2
            for t in ((-h, 0, 0), (h, 0, 0), (0, -h, 0)):
                its.append((pv.Sphere(radius=2.6, center=M @ np.array(t, float)), dict(color=HELD)))
            V.shot(f"{ax}_setup.png", its, (0.35, -0.9, 0.3), edges=full, size=(1500, 1300), zoom=0.74)
        if do("stress"):
            vm = q.vm.max(0)
            m = q.poly(solid, vm=vm)
            for v in ("iso", "side", "back"):
                V.shot(f"{ax}_stress_{v}.png", [(m, V.STRESS), grey], VIEW[v], edges=q.poly(), size=(1500, 1300))
            p = np.array(q.res["plates"]["at"])
            d = np.array([-0.55, -0.75 * np.sign(p[2]) * -1, 0.25]) if ax == "front" else np.array([0.35, -0.6 * -np.sign(p[2]), 0.75])
            V.shot(f"{ax}_stress_peak.png", [(m, V.STRESS), grey], d, edges=q.poly(), focus=M @ p, scale=24, size=(1200, 1100))
        if do("shape"):
            U = q.disp()
            i = int(np.argmax([np.linalg.norm(u, axis=1).max() for u in U]))
            s, top = (100, 0.08) if ax == "front" else (50, 0.25)
            u = U[i]
            m = q.poly(None, u, s, d=np.linalg.norm(u, axis=1))
            e = q.poly().extract_feature_edges(40, boundary_edges=False, manifold_edges=False, non_manifold_edges=False)
            for v in ("edge", "iso"):
                V.shot(f"{ax}_shape_{v}.png", [(m, dict(scalars="d", cmap="viridis", clim=(0, top), n_colors=14)), (e, dict(color="#d0342c", line_width=2.6))],
                       VIEW[v], size=(1500, 1300))
            print(ax, "shape: case", i, "largest", np.linalg.norm(u, axis=1).max())
    V.trim()


if __name__ == "__main__":
    main(sys.argv[1:])
