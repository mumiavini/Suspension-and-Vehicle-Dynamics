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
  across the car (0 camber, 0 toe: the PDF gives neither).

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
POINTS = os.path.join(FOLDER, "pdf_points.json")
CHASSIS = os.path.join(FOLDER, "Xasis 35.SLDPRT")
PART = os.path.join(FOLDER, "SUSP_PDF.SLDPRT")
ASM = os.path.join(FOLDER, "MONT_XASIS35_SUSP_PDF.SLDASM")
WHEEL = os.path.join(FOLDER, "RODA_ESTRELA.SLDPRT")
WHEEL_SRC = os.path.join(os.path.dirname(FOLDER), "Ultimos conceitos", "SUSP_W", "RODA_ESTRELA.SLDPRT")
WHEEL_CENTER_Y_MM = -77.39  # P_CENTER on the wheel part's "Plano medio"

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
    """{arm id: {tip, pivot_1, pivot_2}} and {corner: wheel centre}, all four corners, chassis frame."""
    d = json.load(open(POINTS, encoding="utf-8"))
    arms, wheels = {}, {}
    for aid, pts in d["arms"].items():
        for side, sx in (("L", 1), ("R", -1)):  # the PDF's mirror rule: x -> -x
            arms[aid[0] + side + aid[2:]] = {k: to_chassis((sx * v[0], v[1], v[2])) for k, v in pts.items()}
    for cid, wc_ in d["wheel_centres"].items():
        for side, sx in (("L", 1), ("R", -1)):
            wheels[cid[0] + side] = to_chassis((sx * wc_[0], wc_[1], wc_[2]))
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

    def bar(self, name, p1, p2, rgb):
        path = self.sketch3d(name + "_eixo", lambda sm: C(sm, "CreateLine", *m(p1), *m(p2)) is not None)
        if path is None:
            return
        fm = self.model.FeatureManager
        data = C(fm, "CreateDefinition", 17)  # swFmSweep
        data.CircularProfile = True
        data.CircularProfileDiameter = BAR_DIA_MM * MM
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

    def add_fixed(self, path, rt, title):
        """Insert a component and fix it at the pose rt = 3x3 rotation (images of the part's
        X, Y, Z axes) + translation, metres, as in the SolidWorks transform array."""
        if C(self.sw, "GetOpenDocumentByName", path) is None:
            C(self.sw, "OpenDoc6", path, 1, 1, "", byref_long(), byref_long())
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
        """Wheel with P_CENTER on the wheel centre, part +Y (hub face) outboard, 0 camber / toe."""
        out = -1.0 if centre_mm[0] < 0 else 1.0           # chassis X+ is the car's right
        y = [out, 0.0, 0.0]                                # part +Y -> outboard
        z = [0.0, 0.0, -1.0]                               # part +Z -> up (chassis Z+ is down)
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
        C(self.model, "ForceRebuild3", False)
        self.model.ShowNamedView2("*Isometric", 7)
        C(self.model, "ViewZoomtofit2")
        e, w = byref_long(), byref_long()
        if not C(self.model, "Save3", 1, e, w):
            self.fail(f"save assembly (error {e.value})")


def main():
    force = "--force" in sys.argv[1:]
    for p in (PART, ASM):
        if os.path.exists(p) and not force:
            sys.exit(f"{p} exists; pass --force to rebuild it")
    if not os.path.exists(CHASSIS):
        sys.exit(f"missing {CHASSIS}")
    arms, wheels = load_points()
    b = Build()
    if force:  # an open copy would block the save; never throw away unsaved edits
        for p in (ASM, PART):
            d = C(b.sw, "GetOpenDocumentByName", p)
            if d is not None and C(d, "GetSaveFlag"):
                sys.exit(f"{os.path.basename(p)} has unsaved changes in SolidWorks: save or close it first")
        for p in (ASM, PART):
            if C(b.sw, "GetOpenDocumentByName", p) is not None:
                C(b.sw, "CloseDoc", os.path.basename(p))
    if not os.path.exists(WHEEL):
        shutil.copyfile(WHEEL_SRC, WHEEL)
        print(f"copied the wheel from {WHEEL_SRC}", flush=True)
    b.part(arms, wheels)
    b.assembly(wheels)
    print(f"done: {len(arms)} wishbones, {2 * len(arms)} bars, {len(wheels)} wheels, "
          f"{b.fails} failure(s)")
    return 1 if b.fails else 0


if __name__ == "__main__":
    sys.exit(main())
