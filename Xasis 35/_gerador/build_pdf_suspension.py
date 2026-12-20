r"""
Build the PDF report's suspension on the Xasis 35 chassis in SolidWorks.

Reads ``..\pdf_points.json`` (the report's left-side points, in the PDF's own frame),
mirrors them to the right side by the report's rule (x -> -x), turns them into the chassis
model's frame and writes, next to ``Xasis 35.SLDPRT``:

* ``SUSP_PDF.SLDPRT``: one part, in the chassis frame (origins coincide), with
  - ``PDF_pontos``: a 3D sketch of every wishbone triangle (tip to each pivot, pivot to
    pivot = the inboard pivot axis) and the four wheel centres, exactly the PDF's numbers;
  - one round bar per wishbone leg, a circular-profile sweep along its own 3D sketch line,
    so a diameter or an end point can be edited and rebuilt. The PDF gives NO tube size:
    ``BAR_DIA_MM`` is a display placeholder, not a design value.
* ``RODA_ESTRELA.SLDPRT``: a copy of the team's wheel (``WHEEL_SRC``, which carries the
  reference points ``P_CENTER`` = wheel centre on the part's mid plane, y = -77.39 mm, and
  ``P_CENTER_B`` 40 mm toward the hub face; spin axis = the part's Y, +Y outboard). Copied
  only if it is not there yet, so the folder opens on its own.
* ``MONT_XASIS35_SUSP_PDF.SLDASM``: the chassis and that part, both fixed at the
  assembly origin, so every point sits where the PDF puts it in the chassis frame; and four
  wheels, fixed with ``P_CENTER`` on the PDF's wheel centres and the spin axis straight
  across the car (0 camber, 0 toe: the PDF gives neither); and the team's front dampers
  (with springs), rockers, rocker tabs and damper support from ``SUSP_DIA`` (taken from
  ``Mont_SuspDia.zip``), each fixed at the pose relative to the chassis that
  ``SUSP_DIA\placement.json`` records from the team's own assembly.
* ``MANGAS\MANGA_<corner>.SLDPRT``: a FIRST SKETCH of each upright, in the chassis frame:
  the kingpin axis (lower to upper wishbone tip), the spindle axis (on the wheel centre,
  straight across: 0 camber, 0 toe), a bearing housing on the spindle, a ball-joint boss on
  each tip and a round arm from the housing to each boss. Every size is in ``UPRIGHT`` and
  is a placeholder, not a design value. No rear toe-link arm: the PDF has no toe-link point.
* Steering, if ``DIRECAO\steering.json`` exists (written from ``rack_study.py``'s chosen
  station): the team's rack ``DIRECAO\Cremalheira.SLDPRT`` on its station, a steering arm on
  each front upright (kingpin point to the tie-rod outer point) and ``DIRECAO\BARRAS.SLDPRT``
  with the two tie rods, eye to tie-rod outer point.
* Rear toe links, if ``DIRECAO\toe_link.json`` exists (written by ``toe_link_study.py``): a
  toe-link arm on each rear upright (from the kingpin to the outboard point) and the two
  links, added to ``BARRAS.SLDPRT``.

Frames (see ..\README.md): the PDF has X to the left, Y to the rear, Z up. Xasis 35 has
Y to the rear too, but Z points DOWN (the upper pivots are at more negative z), so its X
points right: (x, y, z)_chassis = (-x, y, -z)_pdf, a 180 deg turn about Y, same origin.

Refuses to overwrite either output file unless --force is given.

Usage:  python -I build_pdf_suspension.py [--force]
"""
import json
import math
import os
import shutil
import sys

import pythoncom
import win32com.client as wc
from win32com.client import VARIANT

HERE = os.path.dirname(os.path.abspath(__file__))
FOLDER = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import x35geo  # noqa: E402
POINTS = os.path.join(FOLDER, "pdf_points.json")
CHASSIS = os.path.join(FOLDER, "Xasis 35.SLDPRT")
PART = os.path.join(FOLDER, "SUSP_PDF.SLDPRT")
ASM = os.path.join(FOLDER, "MONT_XASIS35_SUSP_PDF.SLDASM")
WHEEL = os.path.join(FOLDER, "RODA_ESTRELA.SLDPRT")
WHEEL_SRC = os.path.join(os.path.dirname(FOLDER), "Ultimos conceitos", "SUSP_W", "RODA_ESTRELA.SLDPRT")
WHEEL_CENTER_Y_MM = -77.39  # P_CENTER on the wheel part's "Plano medio"
SUSP_DIA = os.path.join(FOLDER, "SUSP_DIA")
MANGAS = os.path.join(FOLDER, "MANGAS")
# upright first sketch: placeholders (mm), not design values
UPRIGHT = {
    "housing_od": 80.0,       # bearing housing, coaxial with the spindle
    "housing_len": 40.0,
    "housing_face": -10.0,    # its outboard face, from the wheel-centre plane (+ outboard)
    "boss_od": 36.0,          # ball-joint bosses, along the kingpin axis
    "boss_len": 24.0,
    "arm_od": 24.0,           # arms from the housing centre to each boss
    "hub_face": 77.39,        # wheel hub face from the wheel-centre plane (RODA_ESTRELA)
}
UPRIGHT_RGB = (0.45, 0.62, 0.50)
PLACEMENT = os.path.join(SUSP_DIA, "placement.json")
DIRECAO = os.path.join(FOLDER, "DIRECAO")
STEERING = os.path.join(DIRECAO, "steering.json")
TOE_LINK = os.path.join(DIRECAO, "toe_link.json")
RACK = os.path.join(DIRECAO, "Cremalheira.SLDPRT")
TIE_RODS = os.path.join(DIRECAO, "BARRAS.SLDPRT")
STEER_RGB = (0.75, 0.75, 0.80)
STEER_ARM_OD = 20.0     # placeholders, like UPRIGHT
TIE_ROD_OD = 16.0
# tie rods / toe links: spherical rod ends (10 mm bore, the rack's eye), vertical bolts
# (RodEndBolts default), tube between them; sizes are estimates, see DIRECAO\steering.json
ROD_END = {"housing_od": 28.0, "ball_w": 14.0, "shank_od": 10.0, "c2tube": 34.0}
BOLT_AXIS = (0.0, 0.0, 1.0)  # chassis frame: vertical
CLEVIS = {"gap": 3.0, "ear_t": 6.0, "yoke_back": 20.0, "ear_fwd": 10.0, "yoke_od": 10.0}

# new front rocker plate (BALANCIM\rocker.json, from rocker_plate_study.py): when present it
# replaces the team's balancim plates and shows each coil-over at its ride length
BALANCIM = os.path.join(FOLDER, "BALANCIM")
ROCKER_JSON = os.path.join(BALANCIM, "rocker.json")
PULLRODS = os.path.join(BALANCIM, "PULLRODS.SLDPRT")
# the team's coil-over is modelled fully extended (eyes 220 mm apart); it is shown at its ride
# length as two copies that slide on its axis (the earlier stages' build_susp.py split):
# body side (top eye, reservoir, spring) at the chassis eye, shaft side at the rocker eye
DAMPER_SRC = os.path.join(SUSP_DIA, "Amortecedor.SLDPRT")
DAMPER_BODY = os.path.join(BALANCIM, "AMORTECEDOR_CORPO.SLDPRT")
DAMPER_SHAFT = os.path.join(BALANCIM, "AMORTECEDOR_HASTE.SLDPRT")
DAMPER_EYE_MM = 220.0        # its eyes: shaft side at y = 0, body side at y = 220 (part Y axis)
# turn about the damper's own axis (its reservoir side), per corner: the reservoirs mirror each
# other; at 0 deg on the left the body overlaps the chassis by 80808 mm3, at 180 it clears
DAMPER_CLOCK_DEG = {"FL": 180.0, "FR": 0.0}
ROCKER_RGB = (0.80, 0.55, 0.15)
COILOVER_RGB = (0.80, 0.15, 0.15)

BAR_DIA_MM = 16.0  # display placeholder: the PDF gives no tube dimensions
COLORS = {"UCA": (0.15, 0.35, 0.85), "LCA": (0.90, 0.45, 0.10)}
MM = 0.001  # the SolidWorks API is always in metres

NOTHING = VARIANT(pythoncom.VT_DISPATCH, None)


def C(o, name, *a):
    """Call a method on a late-bound COM object (pywin32 reads a no-arg method as a property)."""
    o._FlagAsMethod(name)
    return getattr(o, name)(*a)


def byref_long():
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def dbl_array(vals):
    return VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, [float(v) for v in vals])


# ----------------------------------------------------------------------------- points
def to_chassis(p):
    """PDF frame -> Xasis 35 frame, mm."""
    x, y, z = p
    return (-float(x), float(y), -float(z))


def load_points():
    """{arm id: {tip, pivot_1, pivot_2}} and {corner: wheel centre}, all four corners, chassis frame.
    Since 2026-12-20 from ``x35geo`` (the hardpoints from CAD: chassis pickup nodes, the PDF's
    ball joints and wheel centres as the team placed them); pivot_1 = front, pivot_2 = rear."""
    arms, wheels = {}, {}
    for cid in ("FL", "FR", "RL", "RR"):
        for arm in ("UCA", "LCA"):
            arms[f"{cid}_{arm}"] = {k: tuple(float(v) for v in x35geo.P(cid, n)) for k, n in
                                    (("tip", f"{arm}_OUT"), ("pivot_1", f"{arm}_IN_FRONT"),
                                     ("pivot_2", f"{arm}_IN_REAR"))}
        wheels[cid] = tuple(float(v) for v in x35geo.P(cid, "WHEEL_CENTER"))
    return arms, wheels


def m(p):
    return tuple(v * MM for v in p)


# ----------------------------------------------------------------------------- SolidWorks
class Build:
    def __init__(self):
        try:
            self.sw = wc.GetActiveObject("SldWorks.Application")
        except pythoncom.com_error:
            print("Starting SolidWorks (this can take a minute)...", flush=True)
            self.sw = wc.Dispatch("SldWorks.Application")
            self.sw.Visible = True
        self.math = C(self.sw, "GetMathUtility")
        self.model = None
        self.fails = 0

    def fail(self, msg):
        self.fails += 1
        print("FAIL " + msg, flush=True)

    def clear(self):
        C(self.model, "ClearSelection2", True)

    def new_doc(self, kind):  # 8 = default part template, 9 = default assembly template
        tmpl = C(self.sw, "GetUserPreferenceStringValue", kind)
        d = C(self.sw, "NewDocument", tmpl, 0, 0, 0)
        if d is None:
            raise RuntimeError(f"could not create a new document from template '{tmpl}'")
        return d

    def save_as(self, path):
        e, w = byref_long(), byref_long()
        ok = C(self.model.Extension, "SaveAs", path, 0, 1, NOTHING, e, w)
        if not ok:
            raise RuntimeError(f"could not save {path} (error {e.value})")
        print(f"saved {os.path.basename(path)}", flush=True)

    def sketch3d(self, name, draw):
        sm = self.model.SketchManager
        self.clear()
        sm.AddToDB = True  # no inferred relations: points land exactly on their values
        sm.DisplayWhenAdded = False
        C(sm, "Insert3DSketch", True)
        ok = draw(sm)
        C(sm, "Insert3DSketch", True)
        sm.AddToDB = False
        sm.DisplayWhenAdded = True
        f = C(self.model, "FeatureByPositionReverse", 0)
        if not ok or f is None:
            self.fail(f"sketch {name}")
            return None
        f.Name = name
        return f

    def hide(self, feat):
        self.clear()
        if feat is not None and C(feat, "Select2", False, 0):
            C(self.model, "BlankSketch")
        self.clear()

    def bar(self, name, p1, p2, rgb, dia_mm=BAR_DIA_MM):
        path = self.sketch3d(name + "_eixo", lambda sm: C(sm, "CreateLine", *m(p1), *m(p2)) is not None)
        if path is None:
            return
        fm = self.model.FeatureManager
        data = C(fm, "CreateDefinition", 17)  # swFmSweep
        data.CircularProfile = True
        data.CircularProfileDiameter = dia_mm * MM
        self.clear()
        f = C(fm, "CreateFeature", data) if C(path, "Select2", False, 4) else None
        self.clear()
        if f is None:
            self.fail(f"bar {name}")
            return
        f.Name = name
        try:
            C(f, "SetMaterialPropertyValues2", dbl_array([*rgb, 0.5, 0.7, 0.3, 0.3, 0, 0]), 1, NOTHING)
        except pythoncom.com_error:
            pass
        self.hide(path)

    def part(self, arms, wheels):
        self.model = self.new_doc(8)

        def draw_all(sm):
            ok = True
            for a in arms.values():
                for p, q in ((a["tip"], a["pivot_1"]), (a["tip"], a["pivot_2"]), (a["pivot_1"], a["pivot_2"])):
                    ok &= C(sm, "CreateLine", *m(p), *m(q)) is not None
            for w in wheels.values():
                ok &= C(sm, "CreatePoint", *m(w)) is not None
            return ok

        self.sketch3d("PDF_pontos", draw_all)
        for aid, a in arms.items():
            rgb = COLORS[aid[-3:]]
            self.bar(f"{aid}_perna_1", a["tip"], a["pivot_1"], rgb)
            self.bar(f"{aid}_perna_2", a["tip"], a["pivot_2"], rgb)
        C(self.model, "ForceRebuild3", False)
        self.save_as(PART)

    def upright(self, cid, arms, wc_):
        """First sketch of one upright, drawn in the chassis frame (insert at the origin)."""
        U = arms[f"{cid}_UCA"]["tip"]
        L = arms[f"{cid}_LCA"]["tip"]
        W = wc_
        a = tuple(float(v) for v in x35geo.outboard(cid))  # spindle: outboard, with the static camber
        k = [u - l for u, l in zip(U, L)]
        kl = math.sqrt(sum(v * v for v in k))
        k = [v / kl for v in k]                            # kingpin direction, lower -> upper
        t = (W[2] - L[2]) / (U[2] - L[2])
        K = [l + t * (u - l) for u, l in zip(U, L)]        # kingpin at wheel-centre height

        def along(p, d, s):
            return tuple(pv + s * dv for pv, dv in zip(p, d))

        g = UPRIGHT
        self.model = self.new_doc(8)
        hub = along(W, a, g["hub_face"])
        self.sketch3d("eixos", lambda sm: all(x is not None for x in (
            C(sm, "CreateLine", *m(L), *m(U)),                    # kingpin
            C(sm, "CreateLine", *m(K), *m(hub)),                  # spindle, to the hub face
            C(sm, "CreatePoint", *m(W)))))
        h1 = along(W, a, g["housing_face"])
        h0 = along(h1, a, -g["housing_len"])
        c = along(h1, a, -g["housing_len"] / 2)
        self.bar("alojamento_rolamento", h0, h1, UPRIGHT_RGB, g["housing_od"])
        for nm, p in (("rotula_sup", U), ("rotula_inf", L)):
            self.bar(nm, along(p, k, -g["boss_len"] / 2), along(p, k, g["boss_len"] / 2), UPRIGHT_RGB, g["boss_od"])
        self.bar("braco_sup", c, U, UPRIGHT_RGB, g["arm_od"])
        self.bar("braco_inf", c, L, UPRIGHT_RGB, g["arm_od"])
        st = self.steering
        if st is not None and cid in st["tro"]:
            tro, base = st["tro"][cid], st["arm_base"][cid]
            nm = "direcao" if cid[0] == "F" else "convergencia"
            # arm to a double-shear clevis around the rod end (vertical bolt): a yoke behind the
            # joint and two ears above and below the rod-end ball
            u = [t - b for t, b in zip(tro, base)]
            ul = math.sqrt(sum(v * v for v in u))
            u = [v / ul for v in u]
            v = BOLT_AXIS
            cv = CLEVIS
            ear = ROD_END["ball_w"] / 2 + cv["gap"] + cv["ear_t"] / 2
            yoke = along(tro, u, -cv["yoke_back"])
            self.bar(f"braco_{nm}", base, yoke, UPRIGHT_RGB, STEER_ARM_OD)
            self.bar(f"garfo_{nm}", along(yoke, v, -(ear + cv["ear_t"] / 2 + 2.0)),   # past the ears:
                     along(yoke, v, ear + cv["ear_t"] / 2 + 2.0), UPRIGHT_RGB, cv["yoke_od"])  # no flush faces
            for side, sg in (("sup", -1.0), ("inf", 1.0)):     # chassis z is down
                e0 = along(yoke, v, sg * ear)
                self.bar(f"orelha_{nm}_{side}", e0, along(along(tro, v, sg * ear), u, cv["ear_fwd"]),
                         UPRIGHT_RGB, cv["ear_t"])
        C(self.model, "ForceRebuild3", False)
        os.makedirs(MANGAS, exist_ok=True)
        self.save_as(os.path.join(MANGAS, f"MANGA_{cid}.SLDPRT"))

    def tie_rods(self):
        """Each link: a rod end at both joints (ball along the bolt), shanks, and the tube."""
        st = self.steering
        self.model = self.new_doc(8)
        self.sketch3d("barras", lambda sm: all(
            C(sm, "CreateLine", *m(st["tri"][c]), *m(st["tro"][c])) is not None for c in st["tri"]))
        r = ROD_END
        for c in st["tri"]:
            p, q = st["tri"][c], st["tro"][c]
            d = [b - a for a, b in zip(p, q)]
            n = math.sqrt(sum(x * x for x in d))
            u = [x / n for x in d]
            t0 = tuple(a + r["c2tube"] * x for a, x in zip(p, u))
            t1 = tuple(b - r["c2tube"] * x for b, x in zip(q, u))
            for end, j in (("int", p), ("ext", q)):
                self.bar(f"terminal_{c}_{end}", tuple(a - r["ball_w"] / 2 * b for a, b in zip(j, BOLT_AXIS)),
                         tuple(a + r["ball_w"] / 2 * b for a, b in zip(j, BOLT_AXIS)), STEER_RGB, r["housing_od"])
            # shanks run 5 mm into the tube (threaded insert): no flush end faces
            self.bar(f"haste_{c}_int", p, tuple(a + 5.0 * x for a, x in zip(t0, u)), STEER_RGB, r["shank_od"])
            self.bar(f"haste_{c}_ext", tuple(a - 5.0 * x for a, x in zip(t1, u)), q, STEER_RGB, r["shank_od"])
            self.bar(f"tubo_{c}", t0, t1, STEER_RGB, TIE_ROD_OD)
        C(self.model, "ForceRebuild3", False)
        self.save_as(TIE_RODS)

    def add_fixed(self, path, rt, title):
        """Insert a component and fix it at the pose rt = 3x3 rotation (images of the part's
        X, Y, Z axes) + translation, metres, as in the SolidWorks transform array."""
        if C(self.sw, "GetOpenDocumentByName", path) is None:
            kind = 2 if path.upper().endswith(".SLDASM") else 1
            C(self.sw, "OpenDoc6", path, kind, 1, "", byref_long(), byref_long())
            d = C(self.sw, "ActivateDoc3", title, False, 1, byref_long())
            if d is not None:
                self.model = d
        c = C(self.model, "AddComponent5", path, 0, "", False, "", 0, 0, 0)
        if c is None:
            self.fail(f"add {os.path.basename(path)}")
            return None
        t = C(self.math, "CreateTransform", dbl_array(list(rt) + [1, 0, 0, 0]))
        try:
            C(c, "SetTransformAndSolve3", t, False)
        except pythoncom.com_error:
            c.Transform2 = t
        self.clear()
        if C(c, "Select4", False, NOTHING, False):
            C(self.model, "FixComponent")
        self.clear()
        got = c.Transform2.ArrayData
        if max(abs(a - b) for a, b in zip(got[:12], rt)) > 1e-9:
            self.fail(f"{c.Name2} is not where it was placed")
            return None
        print(f"placed {c.Name2}, fixed", flush=True)
        return c

    def add_wheel(self, cid, centre_mm, title):
        """Wheel with P_CENTER on the wheel centre, part +Y (hub face) outboard, with the static
        camber (x35geo), 0 toe."""
        y = [float(v) for v in x35geo.outboard(cid)]       # part +Y -> outboard (cambered)
        z = [float(v) for v in x35geo.wheel_up(cid)]       # part +Z -> up in the wheel plane
        x = [y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0]]  # y x z
        c = [v * MM for v in centre_mm]
        origin = [cv - WHEEL_CENTER_Y_MM * MM * yv for cv, yv in zip(c, y)]  # local (0, yc, 0) -> c
        comp = self.add_fixed(WHEEL, x + y + z + origin, title)
        if comp is None:
            return
        f = C(comp, "FeatureByName", "P_CENTER")
        local = C(C(f, "GetSpecificFeature2"), "GetRefPoint").ArrayData
        world = C(C(self.math, "CreatePoint", dbl_array(local)), "MultiplyTransform", comp.Transform2).ArrayData
        d = math.dist([v / MM for v in world], centre_mm)
        if d > 1e-3:
            self.fail(f"{cid} wheel centre is {d:.4f} mm off the PDF's")
        else:
            print(f"{cid} wheel: P_CENTER on the PDF centre ({d:.6f} mm)", flush=True)

    def ref_plane_y(self, y_mm):
        """A reference plane parallel to the part's XZ plane ("Plano superior") at y = y_mm."""
        top = None
        for f in self.model.FeatureManager.GetFeatures(False):
            if C(f, "GetTypeName2") == "RefPlane":
                tr = C(f, "GetSpecificFeature2").Transform.ArrayData
                if abs(tr[6]) < 1e-9 and abs(abs(tr[7]) - 1.0) < 1e-9 and abs(tr[8]) < 1e-9:  # normal (row 3) = Y
                    top = f
                    break
        for flip in (0, 256):          # swRefPlaneReferenceConstraint_OptionFlip
            self.clear()
            C(top, "Select2", False, 0)
            pl = C(self.model.FeatureManager, "InsertRefPlane", 8 | flip, abs(y_mm) * MM, 0, 0.0, 0, 0.0)
            self.clear()
            if pl is None:
                continue
            got = C(pl, "GetSpecificFeature2").Transform.ArrayData[10] / MM
            if abs(got - y_mm) < 1e-6:
                return pl
            C(pl, "Select2", False, 0)
            C(self.model, "EditDelete")
        self.fail(f"plane at y = {y_mm}")
        return None

    def plate(self, name, y_mid, holes, outline_r, thick, rgb):
        """A flat plate in the plane y = y_mid (chassis XZ), extruded mid-plane: the hull of
        circles of radius ``outline_r`` round the hole centres, with the holes cut through."""
        pl = self.ref_plane_y(y_mid)
        if pl is None:
            return
        self.clear()
        C(pl, "Select2", False, 0)
        sm = self.model.SketchManager
        sm.AddToDB = True
        C(sm, "InsertSketch", True)
        sk = sm.ActiveSketch
        xf = sk.ModelToSketchTransform

        def to_sk(p):
            q = C(C(self.math, "CreatePoint", dbl_array([v * MM for v in p])), "MultiplyTransform", xf).ArrayData
            return q[0], q[1]

        pts = [to_sk(h[0]) for h in holes]
        area = sum(pts[i][0] * pts[(i + 1) % 3][1] - pts[(i + 1) % 3][0] * pts[i][1] for i in range(3))
        order = [0, 1, 2] if area > 0 else [0, 2, 1]               # counter-clockwise
        P = [pts[i] for i in order]
        R = outline_r * MM
        segs = []
        for i in range(3):                                          # offset edges
            (x1, y1), (x2, y2) = P[i], P[(i + 1) % 3]
            dx, dy = x2 - x1, y2 - y1
            L = math.hypot(dx, dy)
            nx, ny = dy / L, -dx / L                                # outward for CCW
            segs.append(((x1 + R * nx, y1 + R * ny), (x2 + R * nx, y2 + R * ny)))
        ok = True
        for i in range(3):
            a, b = segs[i]
            ok &= C(sm, "CreateLine", a[0], a[1], 0, b[0], b[1], 0) is not None
            c = P[(i + 1) % 3]
            nxt = segs[(i + 1) % 3][0]
            ok &= C(sm, "CreateArc", c[0], c[1], 0, b[0], b[1], 0, nxt[0], nxt[1], 0, 1) is not None
        for (hp, dia), (x, y) in zip(holes, pts):
            ok &= C(sm, "CreateCircleByRadius", x, y, 0, dia * MM / 2) is not None
        C(sm, "InsertSketch", True)
        sm.AddToDB = False
        skf = C(self.model, "FeatureByPositionReverse", 0)
        self.clear()
        C(skf, "Select2", False, 0)
        f = C(self.model.FeatureManager, "FeatureExtrusion3", True, False, False, 6, 0, thick * MM, 0.0,
              False, False, False, False, 0.0, 0.0, False, False, False, False, True, True, True, 0, 0.0, False)
        self.clear()
        if not ok or f is None:
            self.fail(f"plate {name}")
            return
        f.Name = name
        try:
            C(f, "SetMaterialPropertyValues2", dbl_array([*rgb, 0.5, 0.7, 0.3, 0.3, 0, 0]), 1, NOTHING)
        except pythoncom.com_error:
            pass

    def rocker_parts(self):
        """New front rocker plates (one part per corner), and the pullrods and simplified
        coil-overs at ride (one part), all in the chassis frame."""
        rk = self.rocker
        files = {}
        for cid in ("FL", "FR"):
            g = rk["corners"][cid]
            self.model = self.new_doc(8)
            holes = [(g["rocker_pivot"], rk["holes_mm"]["pivot"]), (g["rocker_rod"], rk["holes_mm"]["rod"]),
                     (g["rocker_damper"], rk["holes_mm"]["damper"])]
            for i, y in enumerate(rk["plate_mid_y"]):
                self.plate(f"placa_{i + 1}", y, holes, rk["outline_r_mm"], rk["plate_t_mm"], ROCKER_RGB)
            C(self.model, "ForceRebuild3", False)
            os.makedirs(BALANCIM, exist_ok=True)
            files[cid] = os.path.join(BALANCIM, f"BALANCIM_X35_{cid}.SLDPRT")
            self.save_as(files[cid])
        self.model = self.new_doc(8)
        for cid in ("FL", "FR"):
            g = rk["corners"][cid]
            self.bar(f"pullrod_{cid}", g["rod_mount"], g["rocker_rod"], STEER_RGB, rk["rod_od_mm"])
        C(self.model, "ForceRebuild3", False)
        self.save_as(PULLRODS)
        self.damper_copies()
        return files

    # ---- the team's coil-over, split so it can be shown at its ride length
    def _open_copy(self, src, dst):
        d = C(self.sw, "GetOpenDocumentByName", dst)
        if d is not None:
            C(self.sw, "CloseDoc", C(d, "GetTitle"))
        shutil.copyfile(src, dst)
        os.chmod(dst, 0o666)
        self.model = C(self.sw, "OpenDoc6", dst, 1, 1, "", byref_long(), byref_long())
        return self.model

    def _box(self):
        boxes = [C(b, "GetBodyBox") for b in (C(self.model, "GetBodies2", 0, False) or [])]
        return [min(b[i] for b in boxes) for i in range(3)] + [max(b[i] for b in boxes) for i in range(3, 6)]

    def _volume(self):
        return C(self.model.Extension, "CreateMassProperty").Volume

    def _sketch(self, plane, draw):
        self.clear()
        C(plane, "Select2", False, 0)
        C(self.model.SketchManager, "InsertSketch", True)
        draw(self.model.SketchManager)
        C(self.model.SketchManager, "InsertSketch", True)
        return C(self.model, "FeatureByPositionReverse", 0)

    def _extrude(self, sk, cut, through, depth_m, reverse):
        self.clear()
        C(sk, "Select2", False, 0)
        fm, t1 = self.model.FeatureManager, (1 if through else 0)
        if cut:
            return C(fm, "FeatureCut4", True, False, reverse, t1, 0, depth_m, depth_m, False, False, False,
                     False, 0.0, 0.0, False, False, False, False, False, False, True, False, False, False,
                     0, 0.0, False, False)
        return C(fm, "FeatureExtrusion3", True, False, reverse, t1, 0, depth_m, depth_m, False, False, False,
                 False, 0.0, 0.0, False, False, False, False, True, True, True, 0, 0.0, False)

    def _both_ways(self, make, check, what):
        for rev in (False, True):
            f = make(rev)
            if f is not None and check():
                return f
            if f is not None:
                self.clear()
                C(f, "Select2", False, 0)
                C(self.model, "EditDelete")
        self.fail(f"coil-over copy: {what}")
        return None

    def damper_copies(self):
        """AMORTECEDOR_CORPO / _HASTE from the team's Amortecedor.SLDPRT (left untouched).
        Its revolve profile: shaft r 6 from y 40 to 95, body r 16.7 from 95 to 165, spring
        y 40..165, eye blocks 0..30 and 175..220, reservoir on the body side."""
        big = lambda sm: C(sm, "CreateCenterRectangle", 0, 0, 0, 0.12, 0.12, 0)
        # body side: remove everything below the spring seat (y < 40) and the shaft (40..95)
        self._open_copy(DAMPER_SRC, DAMPER_BODY)
        sk = self._sketch(self.ref_plane_y(40.0), big)
        self._both_ways(lambda r: self._extrude(sk, True, True, 0.0, r),
                        lambda: abs(self._box()[1] - 0.040) < 1e-4, "cut below the spring seat")
        v1 = self._volume()
        rod = math.pi * 0.006 ** 2 * 0.055
        sk = self._sketch(self.ref_plane_y(95.0), lambda sm: C(sm, "CreateCircleByRadius", 0, 0, 0, 0.015))
        self._both_ways(lambda r: self._extrude(sk, True, False, 0.055, r),
                        lambda: abs((v1 - self._volume()) - rod) < rod * 0.05, "shaft removal")
        C(self.model, "ForceRebuild3", False)
        C(self.model, "Save3", 1, byref_long(), byref_long())
        print(f"saved {os.path.basename(DAMPER_BODY)}", flush=True)
        C(self.sw, "CloseDoc", C(self.model, "GetTitle"))
        # shaft side: remove the spring and everything above y 95; shaft continued 55 mm inside
        self._open_copy(DAMPER_SRC, DAMPER_SHAFT)
        bodies = C(self.model, "GetBodies2", 0, False) or []
        spring = [b for b in bodies if C(b, "GetBodyBox")[1] > 0.03]
        if len(spring) == 1 and len(bodies) == 2:
            self.clear()
            C(spring[0], "Select2", False, NOTHING)
            C(self.model.FeatureManager, "InsertDeleteBody2", False)
        else:
            self.fail("coil-over shaft copy: could not tell the spring apart")
        sk = self._sketch(self.ref_plane_y(95.0), big)
        self._both_ways(lambda r: self._extrude(sk, True, True, 0.0, r),
                        lambda: abs(self._box()[4] - 0.095) < 1e-4, "cut above the shaft")
        sk = self._sketch(self.ref_plane_y(95.0), lambda sm: C(sm, "CreateCircleByRadius", 0, 0, 0, 0.006))
        self._both_ways(lambda r: self._extrude(sk, False, False, 0.055, r),
                        lambda: abs(self._box()[4] - 0.150) < 1e-4, "shaft inside the body")
        C(self.model, "ForceRebuild3", False)
        C(self.model, "Save3", 1, byref_long(), byref_long())
        print(f"saved {os.path.basename(DAMPER_SHAFT)}", flush=True)
        C(self.sw, "CloseDoc", C(self.model, "GetTitle"))

    def add_dampers(self, title):
        """Each coil-over at ride: part Y along the damper (rocker eye -> chassis eye), part Z
        (the eye pins) along the rocker axis (fore-aft); body eye on the chassis eye, shaft eye
        on the rocker eye."""
        for cid, g in self.rocker["corners"].items():
            a, d = g["rocker_damper"], g["damper_chassis"]
            L = math.dist(a, d)
            y = [(q - p) / L for p, q in zip(a, d)]
            pin = (0.0, 1.0, 0.0)
            k = sum(p * q for p, q in zip(pin, y))
            z = [p - k * q for p, q in zip(pin, y)]
            zn = math.sqrt(sum(v * v for v in z))
            z = [v / zn for v in z]
            x = [y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0]]
            t = math.radians(DAMPER_CLOCK_DEG.get(cid, 0.0))
            x, z = ([math.cos(t) * p - math.sin(t) * q for p, q in zip(x, z)],
                    [math.sin(t) * p + math.cos(t) * q for p, q in zip(x, z)])
            rot = x + y + z
            body_o = [(p - DAMPER_EYE_MM * q) * MM for p, q in zip(d, y)]
            shaft_o = [p * MM for p in a]
            for path, o, eye_y, target in ((DAMPER_BODY, body_o, DAMPER_EYE_MM, d), (DAMPER_SHAFT, shaft_o, 0.0, a)):
                c = self.add_fixed(path, rot + o, title)
                if c is None:
                    continue
                w = C(C(self.math, "CreatePoint", dbl_array([0, eye_y * MM, 0])), "MultiplyTransform",
                      c.Transform2).ArrayData
                err = math.dist([v / MM for v in w], target)
                if err > 0.01:
                    self.fail(f"{c.Name2}: eye {err:.3f} mm off")
            print(f"{cid} coil-over at {L:.2f} mm eye to eye (modelled at {DAMPER_EYE_MM:g})", flush=True)

    def add_susp_dia(self, title):
        """The team's dampers, rockers and their mounts, at their recorded chassis-relative poses."""
        pl = json.load(open(PLACEMENT, encoding="utf-8"))
        if self.rocker is not None:
            # new plates replace the team's; the coil-overs are shown at ride (PULLRODS), so of the
            # team's damper subassembly only its support goes in, at its recorded pose
            kids = {k["name"]: k for k in pl["check_children"]}
            keep = [dict(kids["Suporte amortecedor-1"], file="Suporte amortecedor.SLDASM"),
                    dict(kids["lateral suporte amortecedor-1"], file="lateral suporte amortecedor.SLDPRT")]
            comps = [c for c in pl["components"] if not c["name"].startswith(("balancim", "Amortecedores_Dia"))]
            for comp in comps + keep:
                rt = [v for row in comp["rotation_rows"] for v in row] + [v * MM for v in comp["translation_mm"]]
                self.add_fixed(os.path.join(SUSP_DIA, comp["file"]), rt, title)
            ident = [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0]
            for f in self.rocker_files.values():
                self.add_fixed(f, ident, title)
            self.add_fixed(PULLRODS, ident, title)
            self.add_dampers(title)
            return
        for comp in pl["components"]:
            rt = [v for row in comp["rotation_rows"] for v in row] + [v * MM for v in comp["translation_mm"]]
            c = self.add_fixed(os.path.join(SUSP_DIA, comp["file"]), rt, title)
            if c is None or not comp["file"].upper().endswith(".SLDASM"):
                continue
            # a subassembly is placed whole: check its parts land where the team had them
            want = {k["name"]: k for k in pl["check_children"]}
            got = {}

            def walk(x):
                for k in C(x, "GetChildren") or []:
                    got[k.Name2.split("/", 1)[1]] = k
                    walk(k)
            walk(c)
            for nm, k in want.items():
                g = got.get(nm)
                if g is None:
                    self.fail(f"{c.Name2}: no child {nm}")
                    continue
                a = g.Transform2.ArrayData
                rt_k = [v for row in k["rotation_rows"] for v in row] + [v * MM for v in k["translation_mm"]]
                err_r = max(abs(x - y) for x, y in zip(a[:9], rt_k[:9]))
                err_t = max(abs(x - y) for x, y in zip(a[9:12], rt_k[9:12])) / MM
                if err_r > 1e-6 or err_t > 0.01:
                    self.fail(f"{c.Name2}/{nm} off its recorded pose ({err_t:.3f} mm, {err_r:.2e} rot)")
            print(f"checked {len(want)} parts inside {c.Name2}", flush=True)

    def assembly(self, wheels):
        self.model = self.new_doc(9)
        self.save_as(ASM)
        title = C(self.model, "GetTitle")
        e = byref_long()
        d = C(self.sw, "ActivateDoc3", title, False, 1, e)
        if d is not None:
            self.model = d
        ident = [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0]
        self.add_fixed(CHASSIS, ident, title)
        self.add_fixed(PART, ident, title)
        for cid, wc_ in wheels.items():
            self.add_wheel(cid, wc_, title)
        self.add_susp_dia(title)
        for cid in sorted(self.upright_files):
            self.add_fixed(self.upright_files[cid], ident, title)
        if self.steering is not None and "rack_centre" in self.steering:
            # rack part: its axis is the part's Z, centred on its origin -> chassis X (lateral)
            rc = [v * MM for v in self.steering["rack_centre"]]
            rows = self.steering.get("rack_rows", [0, 1, 0, 0, 0, 1, 1, 0, 0])
            self.add_fixed(RACK, list(rows) + rc, title)
        if self.steering is not None:
            self.add_fixed(TIE_RODS, ident, title)
        C(self.model, "ForceRebuild3", False)
        self.model.ShowNamedView2("*Isometric", 7)
        C(self.model, "ViewZoomtofit2")
        e, w = byref_long(), byref_long()
        if not C(self.model, "Save3", 1, e, w):
            self.fail(f"save assembly (error {e.value})")


def main():
    force = "--force" in sys.argv[1:]
    uprights = [os.path.join(MANGAS, f"MANGA_{c}.SLDPRT") for c in ("FL", "FR", "RL", "RR")]
    rockers = [os.path.join(BALANCIM, f"BALANCIM_X35_{c}.SLDPRT") for c in ("FL", "FR")] + [
        PULLRODS, DAMPER_BODY, DAMPER_SHAFT]
    for p in (PART, ASM, TIE_RODS, *uprights, *rockers):
        if os.path.exists(p) and not force:
            sys.exit(f"{p} exists; pass --force to rebuild it")
    if not os.path.exists(CHASSIS):
        sys.exit(f"missing {CHASSIS}")
    arms, wheels = load_points()
    b = Build()
    if force:  # an open copy would block the save; never throw away unsaved edits
        for p in (ASM, PART, TIE_RODS, *uprights, *rockers):
            d = C(b.sw, "GetOpenDocumentByName", p)
            if d is not None and C(d, "GetSaveFlag"):
                sys.exit(f"{os.path.basename(p)} has unsaved changes in SolidWorks: save or close it first")
        for p in (ASM, PART, TIE_RODS, *uprights, *rockers):
            if C(b.sw, "GetOpenDocumentByName", p) is not None:
                C(b.sw, "CloseDoc", os.path.basename(p))
    if not os.path.exists(WHEEL):
        shutil.copyfile(WHEEL_SRC, WHEEL)
        print(f"copied the wheel from {WHEEL_SRC}", flush=True)
    b.steering = json.load(open(STEERING, encoding="utf-8")) if os.path.exists(STEERING) else None
    if os.path.exists(TOE_LINK):  # rear toe links ride on the same tie-rod / arm machinery
        toe = json.load(open(TOE_LINK, encoding="utf-8"))["chassis"]
        b.steering = b.steering or {"tri": {}, "tro": {}, "arm_base": {}}
        b.steering["tri"].update(toe["tli"])
        b.steering["tro"].update(toe["tlo"])
        b.steering["arm_base"].update(toe["arm_base"])
    b.rocker = json.load(open(ROCKER_JSON, encoding="utf-8")) if os.path.exists(ROCKER_JSON) else None
    b.part(arms, wheels)
    b.rocker_files = b.rocker_parts() if b.rocker is not None else {}
    if b.steering is not None:
        b.tie_rods()
    b.upright_files = {}
    for cid, wc_ in wheels.items():
        b.upright(cid, arms, wc_)
        b.upright_files[cid] = os.path.join(MANGAS, f"MANGA_{cid}.SLDPRT")
    b.assembly(wheels)
    print(f"done: {len(arms)} wishbones, {2 * len(arms)} bars, {len(wheels)} wheels, {len(b.upright_files)} uprights, "
          f"{b.fails} failure(s)")
    return 1 if b.fails else 0


if __name__ == "__main__":
    sys.exit(main())
