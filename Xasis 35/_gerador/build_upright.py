r"""
Draw the fabricated uprights (``upright_weldment.py``) in SolidWorks as multibody weldments, one
body per piece, with native features (sketches and extrusions that can be edited).

Writes ``MANGAS\UPRIGHT_<FL|FR|RL|RR>.SLDPRT`` (upright frame: part X = outboard along the spindle,
Y = rearward on the left / forward on the right, Z = up, origin = wheel centre) and, for the check,
``MANGAS\UPRIGHT_<FL|RL>.STEP`` with the pieces joined into one solid.

Usage:  python -I build_upright.py [FL] [FR] [RL] [RR]    (default: all four)
        python -I build_upright.py --assembly              (after the parts: ``MONT_UPRIGHTS.SLDASM``)
"""
from __future__ import annotations

import os
import sys
import time

import numpy as np
import pythoncom

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import build_design_space as D  # noqa: E402
import build_pdf_suspension as B  # noqa: E402
import upright_weldment as U  # noqa: E402
from build_pdf_suspension import C, MM  # noqa: E402

AX = {"s": 0, "f": 1, "v": 2}
STEEL_RGB = (0.62, 0.66, 0.70)
RGB = {"web": (0.45, 0.60, 0.78), "flange": (0.62, 0.74, 0.86), "ring": (0.93, 0.62, 0.28),
       "caliper": (0.80, 0.45, 0.40), "ear": (0.55, 0.72, 0.52), "boss": (0.93, 0.62, 0.28)}


class Upright(B.Build):
    def start(self, mirror: bool):
        self.model = self.new_doc(8)
        self.sg = -1.0 if mirror else 1.0
        pl = [f for f in C(self.model.FeatureManager, "GetFeatures", False) if C(f, "GetTypeName2") == "RefPlane"]
        self.base = {"v": pl[0], "f": pl[1], "s": pl[2]}
        self.cur: dict[str, str] = {}
        self.sw.CommandInProgress = True                       # no redraws or tree updates while building
        self.model.FeatureManager.EnableFeatureTree = False
        self.model.ActiveView.EnableGraphicsUpdate = False

    # ------------------------------------------------------------------ frames
    def pt(self, axis, at, uv):
        """Sketch-plane coordinates -> the part's 3D point (m)."""
        u, w = uv
        s, f, v = {"s": (at, u, w), "f": (u, at, w), "v": (u, w, at)}[axis]
        return np.array([s, self.sg * f, v]) * MM

    def plane(self, axis, at):
        at = at * (self.sg if axis == "f" else 1.0)
        if abs(at) < 1e-9:
            return self.base[axis]
        self.clear()
        C(self.base[axis], "Select2", False, 0)
        for flip in (0, 256):
            self.clear()
            C(self.base[axis], "Select2", False, 0)
            p = C(self.model.FeatureManager, "InsertRefPlane", 8 | flip, abs(at) * MM, 0, 0, 0, 0)
            f = C(self.model, "FeatureByPositionReverse", 0)
            o = C(f, "GetSpecificFeature2").Transform.ArrayData
            if p is not None and abs(o[9 + AX[axis]] - at * MM) < 1e-9:
                self.clear()
                C(f, "Select2", False, 0)
                C(self.model, "BlankRefGeom")
                self.clear()
                return f
            self.clear()
            C(f, "Select2", False, 0)
            C(self.model.Extension, "DeleteSelection2", 0)
        raise RuntimeError(f"plane {axis} = {at}")

    def sketch(self, plane, name, loops, to3d):
        sm = self.model.SketchManager
        self.clear()
        C(plane, "Select2", False, 0)
        C(sm, "InsertSketch", True)
        sk = C(self.model, "GetActiveSketch2")
        a = sk.ModelToSketchTransform.ArrayData
        R, t = np.array(a[:9]).reshape(3, 3), np.array(a[9:12])

        def q(uv):
            p = to3d(uv) @ R + t
            return float(p[0]), float(p[1]), 0.0
        sm.AddToDB = True
        ok = True
        for lp in loops:
            for e in lp:
                if e[0] == "L":
                    ok &= C(sm, "CreateLine", *q(e[1]), *q(e[2])) is not None
                elif e[0] == "A":
                    ok &= C(sm, "Create3PointArc", *q(e[1]), *q(e[2]), *q(e[3])) is not None
                else:
                    ok &= C(sm, "CreateCircleByRadius", *q(e[1]), e[2] * MM) is not None
        sm.AddToDB = False
        C(sm, "InsertSketch", True)
        f = C(self.model, "FeatureByPositionReverse", 0)
        if not ok:
            self.fail(f"sketch {name}")
        f.Name = name
        return f

    # ------------------------------------------------------------------ bodies and features
    def bodies(self):
        """{piece: body}; ``cur`` maps a piece to its body's present name in SolidWorks."""
        inv = {v: k for k, v in self.cur.items()}
        return {inv.get(b.Name, b.Name): b for b in (C(self.model, "GetBodies2", 0, False) or [])}

    def scope(self, names):
        bs = self.bodies()
        sd = C(self.model.SelectionManager, "CreateSelectData")
        sd.Mark = 8
        for n in names:
            C(bs[n], "Select2", True, sd)

    def extrude(self, name, sk, depth, rgb):
        self.clear()
        C(sk, "Select2", False, 0)
        f = C(self.model.FeatureManager, "FeatureExtrusion3", True, False, False, 6, 0, depth * MM, 0.0,
              False, False, False, False, 0.0, 0.0, False, False, False, False, False, False, True, 0, 0.0, False)
        if f is None:
            self.fail(f"extrusion {name}")
            return None
        f.Name = name
        self._name_new(name, rgb)
        self.hide(sk)
        return f

    def _name_new(self, name, rgb):
        new = [b for n, b in self.bodies().items() if n not in self.cur]
        if len(new) != 1:
            self.fail(f"{name}: {len(new)} new bodies {[b.Name for b in new]}")
        for b in new[:1]:
            self.cur[name] = b.Name
            try:
                C(b, "SetMaterialPropertyValues2", B.dbl_array([*rgb, 0.5, 0.7, 0.3, 0.3, 0, 0]), 1, B.NOTHING)
            except (pythoncom.com_error, AttributeError):
                pass

    def cut(self, name, sk, names, depth=None):
        """Cut a sketch through the named bodies, one feature per body (both ways: through all, or
        ``depth`` mid-plane). A body it misses is left alone. SolidWorks renames a body after its
        last feature: ``cur`` keeps track."""
        made = 0
        for n in [k for q in names for k in ([q] if q in self.cur else
                                             sorted(x for x in self.cur if x.startswith(q + "_part")))]:
            before = set(self.bodies())
            self.clear()
            C(sk, "Select2", False, 0)
            self.scope([n])
            t1, t2, d1 = (1, 1, 0.01) if depth is None else (6, 0, depth * MM)
            f = C(self.model.FeatureManager, "FeatureCut4", depth is not None, False, False, t1, t2, d1, 0.01,
                  False, False, False, False, 0.0, 0.0, False, False, False, False, False, True, False, True, True,
                  False, 0, 0.0, False, False)
            self.clear()
            if f is None:
                continue
            made += 1
            f.Name = name if len(names) == 1 else f"{name}__{n}"
            now = self.bodies()
            new = [x for x in now if x not in before]
            gone = [x for x in before if x not in now]
            if gone == [n] and len(new) == 1:
                self.cur[n] = new[0]
            elif gone == [n]:                                   # cut into separate pieces
                del self.cur[n]
                for i, x in enumerate(sorted(new, key=lambda x: -C(now[x], "GetMassProperties", 1.0)[3]), 1):
                    self.cur[f"{n}_part{i}"] = x
            elif gone or new:
                self.fail(f"cut {f.Name}: {gone} -> { {x: round(v) for x, v in self.vols().items() if x in new} }")
        if made:
            self.hide(sk)
        else:
            C(sk, "Select2", False, 0)
            C(self.model.Extension, "DeleteSelection2", 0)
        return made

    def vols(self):
        return {n: C(b, "GetMassProperties", 1.0)[3] / MM ** 3 for n, b in self.bodies().items()}

    def plate(self, name, axis, at, depth, loops, rgb, through=()):
        """A plate, first cut out of the bodies it passes through (slots)."""
        pl = self.plane(axis, at)
        to3d = lambda uv: self.pt(axis, at, uv)  # noqa: E731
        for n in through:
            sk = self.sketch(pl, f"slot_{name}_{n}_sk", loops[:1], to3d)
            self.cut(f"slot_{name}_{n}", sk, [n], depth)
        sk = self.sketch(pl, name + "_sk", loops, to3d)
        return self.extrude(name, sk, depth, rgb)

    def cyl_cut(self, name, a, b, r, names):
        """A round cut along a -> b (upright frame, mm) through the named bodies only."""
        pl, to3d, mid, L = self.normal_plane(name, a, b)
        sk = self.sketch(pl, name + "_sk", [U.circle((0, 0), r)], to3d)
        return self.cut(name, sk, names, L)

    def normal_plane(self, name, a, b):
        """A plane at the middle of a -> b, square to it, and its 2D frame (e1 = the direction
        nearest part X, e2 = square to it)."""
        g = np.array([1.0, self.sg, 1.0])
        a, b = np.asarray(a, float) * g, np.asarray(b, float) * g
        mid, L = (a + b) / 2, float(np.linalg.norm(b - a))
        u = (b - a) / L
        ax = [i for i in range(3) if abs(abs(u[i]) - 1) < 1e-9]
        e1 = np.array([1.0, 0, 0]) if abs(u[0]) < 0.9 else np.array([0, 1.0, 0])
        e1 = e1 - (e1 @ u) * u
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(u, e1)
        to3d = lambda uv: (mid + uv[0] * e1 + uv[1] * e2) * MM  # noqa: E731
        if ax:
            axis = "sfv"[ax[0]]
            at = mid[ax[0]] * (self.sg if axis == "f" else 1.0)
            return self.plane(axis, at), to3d, mid, L
        line = self.sketch3d(name + "_eixo", lambda sm: C(sm, "CreateLine", *(mid * MM), *(b * MM)) is not None)
        sk = C(line, "GetSpecificFeature2")
        seg = C(sk, "GetSketchSegments")[0]
        pt = min(C(sk, "GetSketchPoints2"), key=lambda p: (p.X - mid[0] * MM) ** 2 + (p.Y - mid[1] * MM) ** 2 + (p.Z - mid[2] * MM) ** 2)
        self.clear()
        sd = C(self.model.SelectionManager, "CreateSelectData")
        sd.Mark = 0
        C(seg, "Select4", False, sd)
        sd.Mark = 1
        C(pt, "Select4", True, sd)
        p = C(self.model.FeatureManager, "InsertRefPlane", 2, 0, 4, 0, 0, 0)
        if p is None:
            raise RuntimeError(f"plane for {name}")
        f = C(self.model, "FeatureByPositionReverse", 0)
        self.clear()
        C(f, "Select2", False, 0)
        C(self.model, "BlankRefGeom")
        self.hide(line)
        return f, to3d, mid, L


def build(b: Upright, cid: str, mirror: bool, d: dict | None = None):
    d = d or U.definition(cid)
    ring, J = d["ring"], d["joints"]
    joints = U.DS["corners"][cid]["joints"]
    b.start(mirror)
    # --- side plates: folded section along s, then the outline and windows along f
    s_mid, s_len = -45.0, 110.0
    for w, face in d["webs"].items():
        sec = U.strip(U.offset(face, (1.0 if w == "front" else -1.0) * U.T_WEB / 2), U.T_WEB)
        b.plate(f"web_{w}", "s", s_mid, s_len, [sec], RGB["web"])
        big = U.rounded([(-140, -160), (40, -160), (40, 160), (-140, 160)])
        pl = b.base["f"]
        to3d = lambda uv: b.pt("f", 0.0, uv)  # noqa: E731
        b.cut(f"web_{w}_outline", b.sketch(pl, f"web_{w}_outline_sk", [big, U.rounded(d["web_out"][w])], to3d), [f"web_{w}"])
        b.cut(f"web_{w}_windows", b.sketch(pl, f"web_{w}_windows_sk", [U.rounded(x) for x in d["windows"][w]], to3d),
              [f"web_{w}"])
    # --- flanges: folded strips between the side plates
    fr, re = d["webs"]["front"], d["webs"]["rear"]

    def inner_gap(v0, v1):
        return U.gap(fr, re, v0, v1)
    for n, path in d["flanges"].items():
        nm = f"flange_{n}"
        b.plate(nm, "f", 0.0, 130.0, [U.strip(path, U.T_FLG)], RGB["flange"])
        vs = [p[1] for p in path]
        lo, hi = min(vs) - 6, max(vs) + 6
        big = U.rounded([(-90, -170), (90, -170), (90, 170), (-90, 170)])
        b.cut(nm + "_width", b.sketch(b.base["s"], nm + "_width_sk", [big, inner_gap(lo, hi)],
                                      lambda uv: b.pt("s", 0.0, uv)), [nm])
    for n, w in d["flange_windows"].items():
        b.cut(f"flange_{n}_window", b.sketch(b.base["s"], f"flange_{n}_window_sk", [U.rounded(w)],
                                             lambda uv: b.pt("s", 0.0, uv)), [f"flange_{n}"])
    fl = [f"flange_{n}" for n in d["flanges"]]
    webs = ["web_front", "web_rear"]
    rp = [f"ring_plate_{i + 1}" for i in range(len(d["ring_plates"]))]
    for n, g in zip(rp, d["ring_plates"]):
        b.plate(n, "s", g["s"], g["t"], [inner_gap(*g["v"])], RGB["flange"], through=["flange_outer_bot"])
        if "clear" in g:                                       # the caliper's corner
            f0, v0 = g["clear"]
            b.cut(n + "_caliper", b.sketch(b.plane("s", g["s"]), n + "_caliper_sk",
                                           [U.rounded([(f0, v0), (90, v0), (90, 90), (f0, 90)])],
                                           lambda uv: b.pt("s", g["s"], uv)), [n], g["t"] + 2)
    # --- lower ball joint's ears
    lb = J["LBJ"]
    e = d["lbj_ears"]["upper"]
    f0 = U.web_f(fr, e["v"]) + 2.4
    f1 = U.web_f(re, e["v"]) - 2.4
    b.plate("ear_LBJ_upper", "v", e["v"], U.T_EAR,
            [U.tab(lb[:2], 12.0, (e["base"][0], f0), (e["base"][0], f1), (0, e["base"][1])), U.circle(lb[:2], 4.0)], RGB["ear"],
            through=[*webs, "flange_outer_bot", "flange_inner_bot"])
    e = d["lbj_ears"]["lower"]
    f0, f1 = U.web_f(fr, -124) - 1.5, U.web_f(re, -124) + 1.5      # a land for the fillet weld
    b.plate("ear_LBJ_lower", "v", e["v"], U.T_EAR,
            [U.tab(lb[:2], 12.0, (e["base"][0], f0), (e["base"][0], f1), (0, e["base"][1])), U.circle(lb[:2], 4.0)], RGB["ear"],
            through=[*webs, "flange_outer_bot"])
    # --- tie rod / toe link arm: two ears through slots in the side plate, and a back plate
    lk, arm = J["LINK"], d["arm"]
    w = "web_" + arm["web"]
    for i, v in enumerate(d["link_ears_v"]):
        b.plate(f"ear_LINK_{i + 1}", "v", v, U.T_EAR,
                [U.tab(lk[:2], 12.0, *arm["base"], arm["back"], arm.get("flare")), U.circle(lk[:2], 4.0)], RGB["ear"], through=[w, "flange_inner_bot"])
    v1, v0 = d["link_ears_v"][0] - U.T_EAR / 2, d["link_ears_v"][1] + U.T_EAR / 2
    face = d["webs"][arm["web"]]
    tip = arm["back_f"][0] if arm["web"] == "front" else arm["back_f"][1]
    pts = [(U.web_f(face, v0), v0), (tip, v0), (tip, v1), (U.web_f(face, v1), v1)]
    b.plate("arm_back", "s", arm["back_s"], 4.0, [U.rounded(pts)], RGB["ear"])
    # --- caliper plate
    s0, s1 = d["lug_s"]
    b.plate("caliper_plate", "s", (s0 + s1) / 2, s1 - s0, [U.rounded(d["lug_plate"])], RGB["caliper"],
            through=[*webs, "flange_outer_top", *rp[1:]])
    # --- bearing housing: its seat cut from everything, then the turned ring
    ra, rb = ring["s"]
    ex = 6.0
    sk = b.sketch(b.plane("s", (ra + rb + ex) / 2), "housing_seat_sk", [U.circle((0, 0), ring["r"])],
                  lambda uv: b.pt("s", (ra + rb + ex) / 2, uv))
    b.cut("housing_seat", sk, [*webs, *fl, *rp, "caliper_plate"], rb + ex - ra)
    b.plate("bearing_housing", "s", (ra + rb) / 2, rb - ra, [U.circle((0, 0), ring["r"]),
                                                             U.circle((0, 0), ring["shoulder"])], RGB["ring"])
    s_in = ring["seat"][0]
    b.cut("bearing_seat", b.sketch(b.plane("s", (s_in + rb + ex) / 2), "bearing_seat_sk", [U.circle((0, 0), ring["bore"])],
                                   lambda uv: b.pt("s", (s_in + rb + ex) / 2, uv)), ["bearing_housing"], rb + ex - s_in)
    for i, (f, v) in enumerate(d["lugs"]):
        b.cut(f"M6_tap_{i + 1}", b.sketch(b.plane("s", (s0 + s1) / 2), f"M6_tap_{i + 1}_sk", [U.circle((f, v), 2.5)],
                                          lambda uv: b.pt("s", (s0 + s1) / 2, uv)), ["caliper_plate"], s1 - s0 + 2)
    # --- upper ball joint
    F = d["frame"]
    j = joints["UBJ"]
    if d["ubj"] == "stud":
        a, c_ = F.to_local(j["ears"][0]["a"]), F.to_local(j["ears"][0]["b"])
        r = j["ears"][0]["r"]
        b.cyl_cut("boss_seat", a, c_, r, [*webs, "flange_outer_top", "flange_inner_top"])
        pl, to3d, mid, L = b.normal_plane("boss_UBJ", a, c_)
        b.extrude("boss_UBJ", b.sketch(pl, "boss_UBJ_sk", [U.circle((0, 0), r), U.circle((0, 0), 5.0)], to3d), L, RGB["boss"])
    else:
        for i, e in enumerate(j["ears"]):
            a, c_ = F.to_local(e["a"]), F.to_local(e["b"])
            pl, to3d, mid, L = b.normal_plane(f"ear_UBJ_{i + 1}", a, c_)
            # the tongue runs down (part -Z) from the bolt
            e1, e2 = to3d((1, 0)) - to3d((0, 0)), to3d((0, 1)) - to3d((0, 0))
            dn = np.array([-e1[2], -e2[2]])
            dn /= np.linalg.norm(dn)
            sd = np.array([-dn[1], dn[0]])
            n_down = 38.0
            out = np.sign(float((sd[0] * e1 + sd[1] * e2)[0])) * sd      # outboard, clear of the wishbone's sweep
            p, q = dn * n_down + out * 4.0, dn * n_down + out * 17.0
            loops = [U.tab((0, 0), 12.0, p, q), U.circle((0, 0), 4.0)]
            for n in [*webs, "flange_outer_top", "flange_inner_top"]:
                b.cut(f"slot_ear_UBJ_{i + 1}_{n}", b.sketch(pl, f"slot_ear_UBJ_{i + 1}_{n}_sk", loops[:1], to3d), [n], L)
            b.extrude(f"ear_UBJ_{i + 1}", b.sketch(pl, f"ear_UBJ_{i + 1}_sk", loops, to3d), L, RGB["ear"])
    C(b.model, "ForceRebuild3", False)
    b.model.FeatureManager.EnableFeatureTree = True
    b.model.ActiveView.EnableGraphicsUpdate = True
    b.sw.CommandInProgress = False
    return d


def join(b: Upright, path: str, start: str = "bearing_housing"):
    """Unite copies of every piece into one solid, in a scratch part, and export it as STEP + STL
    for the check (the part file keeps its separate pieces). A piece that does not touch the rest
    is reported by name: it would not be welded to anything."""
    todo = {n: C(x, "Copy") for n, x in b.bodies().items()}
    solid = todo.pop(start)
    while todo:
        done = []
        for n, x in todo.items():
            err = B.byref_long()
            r = C(C(solid, "Copy"), "Operations2", 15903, C(x, "Copy"), err)     # SWBODYADD
            if r is not None and len(r) == 1:
                solid = r[0]
                done.append(n)
        if not done:
            b.fail(f"join: {sorted(todo)} touch nothing (or only along a line)")
            break
        for n in done:
            del todo[n]
    keep = b.model
    b.model = b.new_doc(8)
    if C(b.model, "CreateFeatureFromBody3", solid, False, 0) is None:
        b.fail("join: joined body")
    D.export(b, b.model, path)
    os.remove(path + ".x_t")                                     # STEP and STL are enough here
    n = C(b.model, "GetBodies2", 0, False)
    print(f"  joined: {len(n)} solid, {sum(C(x, 'GetMassProperties', 1.0)[3] for x in n) * 7850:.3f} kg", flush=True)
    C(b.sw, "CloseDoc", C(b.model, "GetTitle"))
    b.model = keep


def pose(w: str) -> list[float]:
    """The part's place in the chassis frame: images of its X, Y, Z axes, then its origin (m)."""
    F = U.Frame(w[0] + "L")
    R, W = F.R.copy(), F.W.copy()
    if w[1] == "R":                                              # mirrored across the car's centre plane
        R[:, 0] *= -1
        W[0] *= -1
        R[1] *= -1                                               # and the part's Y points forward
    return [*R.ravel(), *(W * MM)]


def assembly(b: Upright):
    """``MANGAS\\MONT_UPRIGHTS.SLDASM``: the four uprights with the wheels, wishbones, tie rods / toe
    links and (left side, where the team's parts exist) the calipers and discs; then every
    interference that involves an upright."""
    import json
    b.model = b.new_doc(9)
    path = os.path.join(B.MANGAS, "MONT_UPRIGHTS.SLDASM")
    b.save_as(path)
    title = C(b.model, "GetTitle")
    _, wheels = B.load_points()
    brakes = json.load(open(os.path.join(B.FOLDER, "BRAKES", "brakes.json"), encoding="utf-8"))["corners"]
    for w in ("FL", "FR", "RL", "RR"):
        b.add_fixed(os.path.join(B.MANGAS, f"UPRIGHT_{w}.SLDPRT"), pose(w), title)
        b.add_wheel(w, wheels[w], title)
        if w in brakes:
            br = brakes[w]
            b.add_fixed(os.path.join(B.FOLDER, "BRAKES", br["caliper_file"]),
                        [v for r in br["caliper_rows"] for v in r] + [v * MM for v in br["caliper_origin"]], title)
            b.add_fixed(os.path.join(B.FOLDER, "BRAKES", "Disco_de_freio.SLDPRT"),
                        [v for r in br["disc_rows"] for v in r] + [v * MM for v in br["disc_origin"]], title)
    for extra in (B.PART, B.TIE_RODS):
        b.add_fixed(extra, [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0], title)
    C(b.model, "ForceRebuild3", False)
    C(b.model, "Save3", 1, B.byref_long(), B.byref_long())
    m = b.model.InterferenceDetectionManager
    m.TreatCoincidenceAsInterference = False
    m.IncludeMultibodyPartInterferences = False
    rows = []
    for i in C(m, "GetInterferences") or []:
        names = sorted(c.Name2 for c in i.Components)
        if any(n.startswith("UPRIGHT") for n in names):
            rows.append((i.Volume / MM ** 3, names))
    C(m, "Done")
    print(f"assembly: {len(rows)} interference(s) with an upright", flush=True)
    for v, n in sorted(rows, reverse=True):
        print(f"    {v:8.1f} mm3  {' x '.join(n)}")
    # the assembly's rebuild marks every part as edited: close it and the uprights without saving
    C(b.sw, "CloseDoc", C(b.model, "GetTitle"))
    for w in ("FL", "FR", "RL", "RR"):
        doc = C(b.sw, "GetOpenDocumentByName", os.path.join(B.MANGAS, f"UPRIGHT_{w}.SLDPRT"))
        if doc is not None:
            C(b.sw, "CloseDoc", C(doc, "GetTitle"))


def release(b: Upright):
    """Close this script's own files if they are open (they cannot be saved over), the assembly
    first; stop if one of the parts has unsaved edits."""
    for n in ("MONT_UPRIGHTS.SLDASM", *(f"UPRIGHT_{w}.SLDPRT" for w in ("FL", "FR", "RL", "RR"))):
        doc = C(b.sw, "GetOpenDocumentByName", os.path.join(B.MANGAS, n))
        if doc is not None:
            if n.endswith("PRT") and C(doc, "GetSaveFlag"):
                raise RuntimeError(f"{n} is open in SolidWorks with unsaved edits: save or close it first")
            C(b.sw, "CloseDoc", C(doc, "GetTitle"))


def main():
    if "--assembly" in sys.argv:
        b = Upright()
        release(b)
        assembly(b)
        return 1 if b.fails else 0
    want = [a for a in sys.argv[1:] if a in ("FL", "FR", "RL", "RR")] or ["FL", "FR", "RL", "RR"]
    import json
    lst = os.path.join(B.MANGAS, "uprights.json")                # each piece's mass, g
    cut_list = json.load(open(lst, encoding="utf-8")) if os.path.exists(lst) else {}
    b = Upright()
    release(b)
    for w in want:
        left, t0 = w[0] + "L", time.time()
        build(b, left, mirror=w[1] == "R")
        v = b.vols()
        print(f"{w}: {len(v)} pieces, {sum(v.values()) * 7.85e-6:.3f} kg", flush=True)
        for n, x in v.items():
            print(f"    {n:20s} {x * 7.85e-6 * 1000:7.1f} g")
        C(b.model, "SetMaterialPropertyName2", "", "SOLIDWORKS Materials", "AISI 1020")
        if C(b.model.Extension, "CreateMassProperty").Density < 7000:
            b.fail("material AISI 1020 not applied")
        for n, x in b.bodies().items():                          # readable names in the cut list
            x.Name = n
        p = os.path.join(B.MANGAS, f"UPRIGHT_{w}")
        print(f"  built in {time.time() - t0:.0f} s", flush=True)
        b.save_as(p + ".SLDPRT")
        cut_list[w] = {n: round(x * 7.85e-3, 1) for n, x in sorted(v.items())}
        if w[1] == "L":
            join(b, p)
        C(b.sw, "CloseDoc", C(b.model, "GetTitle"))
    json.dump(cut_list, open(lst, "w", encoding="utf-8", newline="\n"), indent=1, sort_keys=True)
    print(f"done, {b.fails} failure(s)")
    return 1 if b.fails else 0


if __name__ == "__main__":
    sys.exit(main())
