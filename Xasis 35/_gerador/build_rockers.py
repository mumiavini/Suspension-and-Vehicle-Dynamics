"""Draw the rockers of ``rocker_weldment.py`` in SolidWorks: one part per axle (its pieces as
separate bodies), its joined STEP for the stress check, the front's pivot tab, the rear's pivot bracket, the rods; and refresh them in the car's
assembly ``MONT_XASIS35_SUSP_PDF.SLDASM`` (rockers, tabs, rods and coil-overs of all four corners at
ride), listing every interference that involves them.

Usage (project venv, SolidWorks installed):
    python -I build_rockers.py [--front] [--rear] [--tab] [--bracket] [--rods] [--stl] [--assembly]
"""
from __future__ import annotations

import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_pdf_suspension as B  # noqa: E402
import build_upright as BU  # noqa: E402
import rocker_bracket as K  # noqa: E402
import rocker_weldment as W  # noqa: E402
import upright_weldment as U  # noqa: E402
from build_pdf_suspension import C, MM  # noqa: E402

RGB = {"plate": (0.80, 0.45, 0.40), "hub": (0.93, 0.62, 0.28), "boss": (0.55, 0.72, 0.52), "tab": (0.62, 0.74, 0.86)}
PART = {"front": "BALANCIM_DIANTEIRO", "rear": "BALANCIM_TRASEIRO"}
TAB = "ABA_BALANCIM_4MM"
BRACKET = {"L": "SUPORTE_BALANCIM_TRASEIRO_ESQ", "R": "SUPORTE_BALANCIM_TRASEIRO_DIR"}
PIVOT_OUT = 5.0                         # as rocker_plate_study --write's 4th number


def rocker(b: BU.Upright, axle: str):
    P = W.points(axle)
    b.start(False)
    zp = (W.GAP + W.T_PLATE) / 2
    out = W.outline(axle)
    for i, s in ((1, 1), (2, -1)):
        loops = [out, U.circle(P["pivot"], W.HUB_OD[axle] / 2), U.circle(P["rod"], W.BOLT / 2),
                 U.circle(P["damper"], W.BOLT / 2), *W.window(axle)]
        b.plate(f"plate_{i}", "v", s * zp, W.T_PLATE, loops, RGB["plate"])
        b.plate(f"boss_{i}", "v", s * (W.GAP - W.BOSS_LEN) / 2, W.BOSS_LEN,
                [U.circle(P["rod"], W.BOSS_OD[axle] / 2), U.circle(P["rod"], W.BOLT / 2)], RGB["boss"])
    b.plate("hub", "v", 0.0, W.HUB_LEN, [U.circle((0, 0), W.HUB_OD[axle] / 2), U.circle((0, 0), W.HUB_ID / 2)], RGB["hub"])
    if W.web(axle):
        b.plate("web", "v", 0.0, W.GAP, [W.web(axle)], RGB["boss"])
    def stacks():                                                # for the stress check only
        b.plate("rod_stack", "v", 0.0, W.GAP - 2 * W.BOSS_LEN,
                [U.circle(P["rod"], W.ROD_STACK_OD / 2), U.circle(P["rod"], W.BOLT / 2)], RGB["tab"])
        b.plate("eye_sleeve", "v", 0.0, W.GAP,
                [U.circle(P["damper"], W.EYE_SLEEVE_OD / 2), U.circle(P["damper"], W.BOLT / 2)], RGB["tab"])
    finish(b, os.path.join(W.BALANCIM, PART[axle]), "hub", stacks)


def tab(b: BU.Upright):
    """The team's pivot tab (``aba_balkancim``: in 4 mm with an M8 hole, its eye PIVOT_OUT
    further from the frame tube and its root wider (TAB_ROOT, the team's is 22)."""
    b.start(False)
    k = PIVOT_OUT / 2 ** 0.5
    f = W.TAB_ROOT / 2 ** 0.5 - 3.06                             # end of the edge on the tube face (team: 12.5)
    c = np.array([-21.0 - k, 21.0 + k])
    lp = [("L", (0.0, 0.0), (3.06, 3.06)), ("L", (3.06, 3.06), (3.06, f)), ("L", (3.06, f), (-13.2 - k, 28.78 + k)),
          ("A", (-13.2 - k, 28.78 + k), (-28.78 - k, 13.2 + k), tuple(c + W.TAB_EDGE * np.array([-2 ** -0.5, 2 ** -0.5]))),
          ("L", (-28.78 - k, 13.2 + k), (-f, -3.06)), ("L", (-f, -3.06), (-3.06, -3.06)), ("L", (-3.06, -3.06), (0.0, 0.0))]
    b.plate("tab", "v", W.TAB_T / 2, W.TAB_T, [lp, U.circle(c, W.BOLT / 2)], RGB["tab"])
    finish(b, os.path.join(W.BALANCIM, TAB), None)


def bracket(b: BU.Upright, side: str):
    """The rear pivot bracket (``rocker_bracket``). For the stress check (left only) the tubes it is
    welded to go in as hollow stubs, and the clamped sleeve and bolt as one solid pin."""
    b.start(side == "R")
    for n, ax, at, t, loop, tubes in K.pieces():
        r = {"tab_rear": W.BOLT / 2, "tab_front": K.TAP / 2, "boss": K.TAP / 2}.get(n)     # front tab and boss: tapped M8 together
        holes = [U.circle((0, 0), r)] if r else []
        b.plate(n, ax, at, t, [loop, *holes], RGB["tab" if ax == "v" else "plate" if ax == "f" else "boss"])
        for q in tubes:
            p0, p1, r, _ = K.tube(q, side)
            b.cyl_cut(f"cope_{n}_{q}", p0, p1, r, [n])
        for x in sorted((x for x in b.cur if x.startswith(n + "_part")), key=lambda x: x[-1]):
            v = b.vols()[x]
            if x.endswith("part1"):
                b.cur[n] = b.cur.pop(x)
            else:                                                # what is left beyond the tube
                b.clear()
                b.scope([x])
                b.clear()
                C(b.bodies()[x], "Select2", False, B.NOTHING)
                if C(b.model.FeatureManager, "InsertDeleteBody2", False) is None:
                    b.fail(f"{n}: offcut of {v:.0f} mm3 left")
                b.cur.pop(x)

    for q in K.SADDLES:
        p0, p1, back, across, loop = K.saddle(q, side)
        pl, to3d, mid, ln = b.normal_plane(f"saddle_{q}", p0, p1)
        g = np.array([1.0, b.sg, 1.0])
        e = [(to3d(v) - to3d((0, 0))) / BU.MM for v in ((1, 0), (0, 1))]

        def uv(p, back=back * g, across=across * g, e=e):         # the outline's own axes -> the sketch's
            w = p[0] * across + p[1] * back
            return (float(w @ e[0]), float(w @ e[1]))
        b.extrude(f"saddle_{q}", b.sketch(pl, f"saddle_{q}_sk", [[(k[0], *map(uv, k[1:])) for k in loop]], to3d), ln, RGB["hub"])

    def stubs():
        for q in K.STUBS:
            p0, p1, r, w = K.tube(q)
            pl, to3d, _, ln = b.normal_plane(f"tube_{q}", p0, p1)
            b.extrude(f"tube_{q}", b.sketch(pl, f"tube_{q}_sk", [U.circle((0, 0), r), U.circle((0, 0), r - w)], to3d), ln, BU.STEEL_RGB)
            if q != "V":
                v0, v1, rv, _ = K.tube("V")
                b.cyl_cut(f"cope_{q}", v0, v1, rv, [f"tube_{q}"])
        b.plate("pin", "v", 0.0, 2 * K.Z0, [U.circle((0, 0), W.BUSH_ID / 2)], RGB["hub"])
        b.plate("pin_bolt", "v", 0.0, 2 * K.Z1, [U.circle((0, 0), W.BOLT / 2)], RGB["hub"])
    finish(b, os.path.join(W.BALANCIM, BRACKET[side]), "tab_rear" if side == "L" else None, stubs)


def finish(b: BU.Upright, path: str, start: str | None, extra=None):
    v = b.vols()
    print(f"{os.path.basename(path)}: {len(v)} pieces, {sum(v.values()) * 7.85e-6:.3f} kg", {n: round(x * 7.85e-3, 1) for n, x in v.items()}, flush=True)
    C(b.model, "SetMaterialPropertyName2", "", "SOLIDWORKS Materials", "AISI 1020")
    for n, x in b.bodies().items():
        x.Name = n
    b.save_as(path + ".SLDPRT")
    if start:
        if extra:
            extra()
        BU.join(b, path, start)
    C(b.sw, "CloseDoc", C(b.model, "GetTitle"))


RODS = {"front": B.PULLRODS, "rear": os.path.join(W.BALANCIM, "PUSHRODS.SLDPRT")}
IDENT = [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0]
MINE = ("BALANCIM", "SUPORTE_BALANCIM_TRASEIRO", "ABA_BALANCIM", "PULLRODS", "PUSHRODS", "AMORTECEDOR_", "aba_balkancim")


def rods(b: BU.Upright):
    for axle, path in RODS.items():
        b.model = b.new_doc(8)
        e = W.eyes(axle)
        for side, k in (("L", 1), ("R", -1)):
            m = np.array([k, 1, 1])
            b.bar(f"{'pullrod' if axle == 'front' else 'pushrod'}_{axle[0].upper()}{side}",
                  tuple(e["rod_mount"] * m), tuple(e["rocker_rod"] * m), B.STEER_RGB, W.ROD[axle][0])
        C(b.model, "ForceRebuild3", False)
        b.save_as(path)
        C(b.sw, "CloseDoc", C(b.model, "GetTitle"))


def place(b, title: str):
    """Rockers, front tabs, rear brackets, rods and coil-overs (at ride) of the four corners, in the chassis frame."""
    import json
    for axle in ("front", "rear"):
        for right in (False, True):
            R, o = W.frame(axle, right)
            b.add_fixed(os.path.join(W.BALANCIM, PART[axle] + ".SLDPRT"), [*R.ravel(), *(o * MM)], title)
            e = {k: v * ([-1, 1, 1] if right else [1, 1, 1]) for k, v in W.eyes(axle).items()}
            a, d = e["rocker_damper"], e["damper_chassis"]
            y = W.unit(d - a)
            pin = R[2] * np.sign(R[2][1]) * (-1 if not right else 1)       # the reservoirs mirror left / right
            z = W.unit(pin - (pin @ y) * y)
            rot = [*np.cross(y, z), *y, *z]
            b.add_fixed(B.DAMPER_BODY, [*rot, *((d - B.DAMPER_EYE_MM * y) * MM)], title)
            b.add_fixed(B.DAMPER_SHAFT, [*rot, *(a * MM)], title)
        b.add_fixed(RODS[axle], IDENT, title)
    R, o = W.frame("rear")
    b.add_fixed(os.path.join(W.BALANCIM, BRACKET["L"] + ".SLDPRT"), [*R.ravel(), *(o * MM)], title)
    own, car = np.diag([1, -1, 1]), np.diag([-1, 1, 1])          # the right part is drawn mirrored in its own y
    b.add_fixed(os.path.join(W.BALANCIM, BRACKET["R"] + ".SLDPRT"), [*(own @ R @ car).ravel(), *(car @ o * MM)], title)
    pl = {c["name"]: c for c in json.load(open(B.PLACEMENT, encoding="utf-8"))["components"]}
    yc, half = float(W.eyes("front")["rocker_pivot"][1]), W.SLEEVE_LEN / 2
    for n in range(1, 5):                                        # the team's tab poses, respaced along y
        c = pl[f"aba_balkancim-{n}"]
        rows, t = np.array(c["rotation_rows"]), np.array(c["translation_mm"])
        zdir = rows[2][1]                                        # the tab's thickness runs this way in y
        rear = n in (1, 3)                                       # the tab behind the rocker
        t[1] = yc + (half if rear else -half) + (0 if (zdir > 0) == rear else (W.TAB_T if rear else -W.TAB_T))
        b.add_fixed(os.path.join(W.BALANCIM, TAB + ".SLDPRT"), [*rows.ravel(), *(t * MM)], title)


def stl(b: BU.Upright):
    """The chassis, the coil-over and the steering rack as STL, for ``rocker_clearance.py``."""
    import shutil

    import build_design_space as D
    to = os.path.join(W.FOLDER, "TO", "run", "clearance")
    os.makedirs(to, exist_ok=True)
    for src, n in ((B.CHASSIS, "chassi"), (B.DAMPER_SRC, "amortecedor"), (B.RACK, "cremalheira")):
        p = os.path.join(to, n + ".SLDPRT")
        shutil.copyfile(src, p)
        doc = C(b.sw, "OpenDoc6", p, 1, 1, "", B.byref_long(), B.byref_long())
        D.export(b, doc, p[:-7])
        C(b.sw, "CloseDoc", C(doc, "GetTitle"))


def assembly(b: BU.Upright):
    b.model = C(b.sw, "OpenDoc6", B.ASM, 2, 1, "", B.byref_long(), B.byref_long())
    title = C(b.model, "GetTitle")
    d = C(b.sw, "ActivateDoc3", title, False, 1, B.byref_long())
    b.model = d if d is not None else b.model
    b.clear()
    old = [c for c in C(b.model, "GetComponents", True) if c.Name2.startswith(MINE)]
    for c in old:
        C(c, "Select4", True, B.NOTHING, False)
    if old:
        C(b.model.Extension, "DeleteSelection2", 0)
    print(f"assembly: {len(old)} old components out", flush=True)
    place(b, title)
    C(b.model, "ForceRebuild3", False)
    names = sorted(c.Name2 for c in C(b.model, "GetComponents", True))
    print(len(names), "components:", names)
    m = b.model.InterferenceDetectionManager
    m.TreatCoincidenceAsInterference = False
    m.IncludeMultibodyPartInterferences = False
    rows = []
    for i in C(m, "GetInterferences") or []:
        n = sorted(c.Name2 for c in i.Components)
        if any(x.startswith(MINE) for x in n):
            rows.append((i.Volume / MM ** 3, n))
    C(m, "Done")
    for v, n in sorted(rows, reverse=True):
        print(f"    {v:8.1f} mm3  {' x '.join(n)}")
    C(b.model, "Save3", 1, B.byref_long(), B.byref_long())
    C(b.sw, "CloseDoc", title)
    # the rebuild marks this script's parts as edited: close them without saving
    for p in (*(os.path.join(W.BALANCIM, n + ".SLDPRT") for n in (*PART.values(), TAB, *BRACKET.values())), *RODS.values(), B.DAMPER_BODY, B.DAMPER_SHAFT):
        doc = C(b.sw, "GetOpenDocumentByName", p)
        if doc is not None:
            C(b.sw, "CloseDoc", C(doc, "GetTitle"))


def main():
    a = sys.argv[1:]
    b = BU.Upright()
    t0 = time.time()
    for n in (*PART.values(), TAB, *BRACKET.values()):
        d = C(b.sw, "GetOpenDocumentByName", os.path.join(W.BALANCIM, n + ".SLDPRT"))
        if d is not None:
            if C(d, "GetSaveFlag"):
                raise RuntimeError(f"{n} is open in SolidWorks with unsaved edits: save or close it first")
            C(b.sw, "CloseDoc", C(d, "GetTitle"))
    for ax in ("front", "rear"):
        if not a or "--" + ax in a:
            rocker(b, ax)
    if not a or "--tab" in a:
        tab(b)
    for side in BRACKET:
        if not a or "--bracket" in a or f"--bracket-{side}" in a:
            bracket(b, side)
    if not a or "--rods" in a:
        rods(b)
    if "--stl" in a:
        stl(b)
    if "--assembly" in a:
        assembly(b)
    print(f"done in {time.time() - t0:.0f} s, {b.fails} failure(s)")
    return 1 if b.fails else 0


if __name__ == "__main__":
    sys.exit(main())
