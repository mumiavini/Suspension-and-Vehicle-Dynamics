r"""
Pictures of the upright simulations (``check_upright.py`` and ``simulate_upright.py`` results), into
``TO\run\img``. Every colour comes from the solver's results; the stress scale is the same everywhere
(0 .. 210 MPa, magenta above) and the shapes are exaggerated by the factor in the file's name.

pyvista is not part of the project's environment:
    uv run --no-project --with pyvista --with scipy --with pillow python render_upright.py [what ...]
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import upright_weldment as U  # noqa: E402

FOLDER = os.path.dirname(HERE)
RUN = os.path.join(FOLDER, "TO", "run")
OUT = os.path.join(RUN, "img")
LIMIT = 210.0
OVER = "#e8129c"
RAMP = ["#2f62b5", "#3f9fd0", "#5cc3a0", "#a9d65c", "#f3dc4a", "#f1932f", "#cf2a1e"]
# directions in the upright frame (s outboard, f rearward, v up), from the part to the camera
VIEWS = {"iso": (-0.75, -0.85, 0.42), "iso_out": (0.8, -0.8, 0.35), "inboard": (-1, 0, 0), "outboard": (1, 0, 0),
         "front": (0, -1, 0), "rear": (0, 1, 0), "iso_rear": (0.8, 0.8, 0.3), "iso_in_rear": (-0.8, 0.8, 0.35)}


def ramp():
    from matplotlib.colors import LinearSegmentedColormap
    return LinearSegmentedColormap.from_list("stress", RAMP, 14)


def skin(el):
    f = np.vstack([el[:, k] for k in ([0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2])])
    _, first, cnt = np.unique(np.sort(f, 1), axis=0, return_index=True, return_counts=True)
    return f[first[cnt == 1]]


class Part:
    def __init__(self, cid, folder=None):
        rd = os.path.join(RUN, folder or f"PART_{cid}")
        z = np.load(os.path.join(rd, "result.npz"))
        self.cid, self.X, self.tri = cid, z["X"], skin(z["el"])
        self.z = z
        self.names = [str(n) for n in z["names"]] if "names" in z.files else []
        self.vm = z["VM"] if "VM" in z.files else None
        p = os.path.join(rd, "disp.npz")
        R = U.Frame(cid).R                                       # rows: the upright's axes in the chassis frame
        self.R = R
        self.u = np.load(p)["u"] @ R.T if os.path.exists(p) else None

    def poly(self, u=None, scale=0.0, **data):
        ids, inv = np.unique(self.tri, return_inverse=True)
        t = inv.reshape(-1, 3)
        P = self.X[ids] + (scale * u[ids] if u is not None else 0.0)
        m = pv.PolyData(P, np.hstack([np.full((len(t), 1), 3), t]).ravel())
        for k, v in data.items():
            m[k] = v[ids]
        return m

    def case(self, name):
        return self.names.index(name)


def shot(path, items, view, size=(1100, 1400), focus=None, zoom=1.0, edges=None, bg=None, scale=None):
    """items: (mesh, kwargs of add_mesh)."""
    p = pv.Plotter(off_screen=True, window_size=list(size), lighting="three lights")
    p.set_background("white")
    for m, kw in items:
        kw = {"ambient": 0.25, "diffuse": 0.8, "specular": 0.12, **kw}
        if kw.get("style") != "wireframe" and m.n_cells and m.get_cell(0).type == pv.CellType.TRIANGLE and not kw.get("show_edges"):
            kw = {"smooth_shading": True, "split_sharp_edges": True, "feature_angle": 35, **kw}
        p.add_mesh(m, show_scalar_bar=False, **kw)
    if edges is not None:
        p.add_mesh(edges.extract_feature_edges(40, boundary_edges=False, manifold_edges=False,
                                               non_manifold_edges=False), color="#22303a", line_width=1.6, opacity=0.55)
    d = np.array(VIEWS[view] if isinstance(view, str) else view, float)
    d /= np.linalg.norm(d)
    b = np.array(items[0][0].bounds).reshape(3, 2)
    c = np.array(focus) if focus is not None else b.mean(1)
    p.camera.focal_point = c
    p.camera.position = c + 900 * d
    p.camera.up = (0, 0, 1)
    p.enable_parallel_projection()
    if scale is None and focus is None:
        P = items[0][0].points - c                               # fit the part's silhouette
        r = np.cross((0, 0, 1), d)
        r /= np.linalg.norm(r)
        up = np.cross(d, r)
        scale = max(np.abs(P @ up).max(), np.abs(P @ r).max() * size[1] / size[0]) * 1.04
    p.camera.parallel_scale = (scale or 100.0) / zoom
    p.enable_anti_aliasing("ssaa")
    p.camera.clipping_range = (100, 2000)
    p.screenshot(os.path.join(OUT, path), transparent_background=True)
    p.close()
    print(path, flush=True)


STRESS = dict(scalars="vm", cmap=ramp(), clim=(0, LIMIT), n_colors=14, above_color=OVER, interpolate_before_map=True)


def stress(q: Part, name, path, view="iso", scale=0.0, **kw):
    i = q.case(name)
    m = q.poly(q.u[i] if scale else None, scale, vm=q.vm[i])
    shot(path, [(m, STRESS)], view, edges=m, **kw)


def shape(q: Part, name, path, view, scale, top, **kw):
    """Displacement size on the exaggerated shape, over the outline at rest."""
    i = q.case(name)
    u = q.u[i]
    m = q.poly(u, scale, d=np.linalg.norm(u, axis=1))
    rest = q.poly()
    e = rest.extract_feature_edges(40, boundary_edges=False, manifold_edges=False, non_manifold_edges=False)
    shot(path, [(m, dict(scalars="d", cmap="viridis", clim=(0, top), n_colors=14)),
                (e, dict(color="#d0342c", line_width=2.6))], view, **kw)


def setup_view(q: Part, path, view):
    """Where the model is loaded and held."""
    d, F = U.definition(q.cid), U.Frame(q.cid)
    m = q.poly()
    col = np.tile([188, 198, 206], (m.n_points, 1)).astype(np.uint8)
    P = m.points

    def near(c, r, h):
        c = np.asarray(c, float)
        return (np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) < r) & (np.abs(P[:, 2] - c[2]) < h)
    held, load = [31, 111, 178], [216, 92, 30]
    J = d["joints"]
    ears = d["lbj_ears"]
    for v in (ears["upper"]["v"], ears["lower"]["v"]):
        col[near([J["LBJ"][0], J["LBJ"][1], v], 9, 4)] = held
    for v in d["link_ears_v"]:
        col[near([J["LINK"][0], J["LINK"][1], v], 9, 4)] = held
    for e in U.DS["corners"][q.cid]["joints"]["UBJ"]["ears"]:
        a, b = F.to_local(e["a"]), F.to_local(e["b"])
        L = np.linalg.norm(b - a)
        t = (P - a) @ (b - a) / L
        r = np.linalg.norm(P - a - t[:, None] * (b - a) / L, axis=1)
        col[(t > -1) & (t < L + 1) & (r < (16 if d["ubj"] == "stud" else 9))] = held
    r = np.hypot(P[:, 1], P[:, 2])
    col[np.abs(r - d["ring"]["bore"]) < 0.6] = load
    s0, s1 = d["lug_s"]
    for f, v in d["lugs"]:
        col[(np.hypot(P[:, 1] - f, P[:, 2] - v) < 6) & (P[:, 0] > s0 - 1) & (P[:, 0] < s1 + 1)] = load
    m["rgb"] = col
    shot(path, [(m, dict(scalars="rgb", rgb=True))], view, edges=m)


def mode(cid, key, path, view, top_mm=9.0, edges=True):
    q = Part(cid, f"EXTRA_{cid}")
    u = q.z[key] @ q.R.T
    a = np.linalg.norm(u, axis=1)
    m = q.poly(u, top_mm / a.max(), d=a / a.max())
    e = q.poly().extract_feature_edges(40, boundary_edges=False, manifold_edges=False, non_manifold_edges=False)
    shot(path, [(m, dict(scalars="d", cmap="viridis", clim=(0, 1), n_colors=14)),
                (e, dict(color="#d0342c", line_width=2.0, opacity=0.7))], view)


def bars():
    from PIL import Image
    import matplotlib
    for n, cm, over in (("stress", ramp(), True), ("viridis", matplotlib.colormaps["viridis"], False)):
        c = (cm(np.linspace(0, 1, 14))[:, :3] * 255).astype(np.uint8)
        im = np.repeat(np.repeat(c[None], 40, 0), 60, 1)
        if over:
            o = np.tile(np.array([int(OVER[i:i + 2], 16) for i in (1, 3, 5)], np.uint8), (40, 60, 1))
            im = np.hstack([im, np.full((40, 10, 3), 255, np.uint8), o])
        Image.fromarray(im).save(os.path.join(OUT, f"bar_{n}.png"))


def main(what):
    os.makedirs(OUT, exist_ok=True)
    corners = [c for c in ("FL", "RL") if c in what] or ["FL", "RL"]
    what = [k for k in what if k not in ("FL", "RL")]
    do = lambda k: not what or k in what
    if do("bars"):
        bars()
    q = {c: Part(c, os.path.join("fine_1.7", f"PART_{c}")) for c in corners}
    if do("grid"):
        for c in q:
            for n in q[c].names[:8]:
                stress(q[c], n, f"{c}_{n.split('.')[0]}{'_inner' if 'inner' in n else ''}{'_corner' if '_corner' in n else ''}.png",
                       "iso", size=(620, 800))
    if do("setup"):
        for c in q:
            setup_view(q[c], f"{c}_setup.png", "iso_out" if c == "FL" else "iso_out")
            m = q[c].poly()
            shot(f"{c}_mesh.png", [(m, dict(color="#c9d3da", show_edges=True, edge_color="#2b3a44", line_width=0.6))], "iso")
    if do("main"):
        for c, n, t in (("FL", "braking_1.5g", "brake"), ("FL", "cornering_1.5g_outer", "corner"),
                        ("RL", "cornering_1.5g_outer", "corner"), ("RL", "acceleration", "accel")):
            for v in ("iso", "iso_out") if c in q else ():
                stress(q[c], n, f"{c}_{t}_{v}.png", v)
    if do("shape"):
        for c in q:
            shape(q[c], "cornering_1.5g_outer", f"{c}_corner_shape.png", "front", 150, 0.125)
        if "RL" in q:
            shape(q["RL"], "acceleration", "RL_accel_shape.png", "outboard", 150, 0.15)
    if do("close") and "FL" in q:
        for v in ("iso_out", "iso_rear"):
            stress(q["FL"], "braking_1.5g", f"FL_brake_close_{v}.png", v, focus=(0, 20, 20), scale=52, size=(1300, 1100))
    if do("ear") and "FL" in q:                                  # the two front details, before and after
        old = Part("FL", os.path.join("v1", "fine"))             # the first design's 1.7 mm run
        for t, f in (("before", old), ("after", q["FL"])):
            m = f.poly(vm=f.vm[f.case("brake1g_corner1g_outer")])
            shot(f"FL_ear_{t}.png", [(m, STRESS)], (-0.55, -0.75, -0.35), edges=m, focus=(-28, -44, -80), scale=36,
                 size=(1000, 1000))
            stress(f, "braking_1.5g", f"FL_lug_{t}.png", "iso_out", focus=(0, 20, 20), scale=56, size=(1000, 1000))
        rows = []
        for f in (Part("FL", os.path.join("fine_3", "PART_FL")), Part("FL"), q["FL"]):
            vm = f.vm[f.case("brake1g_corner1g_outer")]
            peak = lambda at, rad: float(vm[np.linalg.norm(f.X - np.array(at), axis=1) < rad].max())
            rows.append({"ear": round(peak((-38, -36, -81), 6)), "housing": round(max(peak((-31, 27, -37), 6), peak((-31, -27, -37), 6)))})
        o = old.vm[old.case("brake1g_corner1g_outer")]
        was = float(o[np.linalg.norm(old.X - np.array([-28.0, -36.0, -81.0]), axis=1) < 3].max())
        rows = {"mesh": rows, "ear_before": round(was)}
        json.dump(rows, open(os.path.join(RUN, "ear.json"), "w"))
        print("tie-rod ear and housing corner, 3.0 / 2.2 / 1.7 mm:", rows)
    if do("fatigue"):
        for c in q:
            z = np.load(os.path.join(RUN, f"fatigue_{c}.npz"))
            body = q[c].poly()
            for v in ("iso", "iso_out"):
                d = np.array(VIEWS[v], float) / np.linalg.norm(VIEWS[v])     # only the welds this camera sees
                see = np.array([len(body.ray_trace(m + 1.0 * d, m + 600 * d)[0]) == 0 for m in (z["a"] + z["b"]) / 2])
                n = int(see.sum())
                P = np.stack([z["a"][see], z["b"][see]], 1).reshape(-1, 3) + 2.0 * d
                ln = pv.PolyData(P, lines=np.hstack([np.full((n, 1), 2), np.arange(2 * n).reshape(-1, 2)]).ravel())
                ln.cell_data["ds"] = z["ds"][see]
                shot(f"{c}_weld_{v}.png", [(body, dict(color="#d3dadf")),
                     (ln, dict(scalars="ds", cmap=ramp(), clim=(0, 154), n_colors=14, line_width=20, ambient=0.9, diffuse=0.2,
                               render_lines_as_tubes=True))], v, edges=body)
    if do("modes"):
        for c in q:
            res = json.load(open(os.path.join(RUN, f"EXTRA_{c}", "result.json")))
            z = np.load(os.path.join(RUN, f"EXTRA_{c}", "result.npz"))
            names = q[c].names[:8]
            w = min(res["buckling_factor"], key=lambda k: res["buckling_factor"][k][0])
            print(c, "first to buckle:", w, res["buckling_factor"][w], res["frequencies_Hz"], z.files)
            for v in ("iso", "iso_out"):
                mode(c, f"u_{21 + names.index(w)}_1", f"{c}_buckle_{v}.png", v)
                for k in (1, 2):
                    mode(c, f"u_40_{k}", f"{c}_mode{k}_{v}.png", v, 14)
    trim()


def trim():
    """The pictures without their empty margins, in ``img\\t``: what the slides use."""
    from PIL import Image
    os.makedirs(os.path.join(OUT, "t"), exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(".png") and not f.startswith(("bar_", "logo")):
            im = Image.open(os.path.join(OUT, f)).convert("RGBA")
            im = im.crop(im.getbbox())
            im.save(os.path.join(OUT, "t", f), optimize=True)
    # the isometric panels of the optimiser's and the drawn part's pictures, for the design-choices slide
    # (label = the panel's caption, painted over: it reaches the part's top left)
    for src, box, label, n in ((os.path.join(FOLDER, "TO", "RESULT_FL.png"), (905, 26, 1209, 572), (905, 0, 1048, 41), "TO_FL"),
                               (os.path.join(FOLDER, "MANGAS", "UPRIGHT_FL.png"), (968, 26, 1307, 651), (968, 0, 1124, 41), "CAD_FL")):
        if OUT.endswith("img"):
            im = Image.open(src).convert("RGB")
            im.paste((255, 255, 255), label)
            im.crop(box).save(os.path.join(OUT, "t", n + ".png"))


if __name__ == "__main__":
    main(sys.argv[1:])
