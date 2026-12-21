r"""
Build the uprights' design space for the topology optimisation in SolidWorks, from
``TO\design_space.json`` (``design_space_study.py``). Left front and left rear (the right
ones mirror X). All parts are drawn in the chassis frame, so they open in place.

* ``TO\ESPACO_PROJETO_<FL|RL>.SLDPRT``: the design space: stepped cylinders inside the rim,
  with every keep-out cut away (each joint's M8 rod end with its swing clearance, and each
  link's swept zone over wheel travel and steer).
* ``TO\NAO_PROJETO_<FL|RL>.SLDPRT``: the non-design regions: the clevis ears at each joint,
  on the bolt axes the study picked (misalignment <= 12 deg, lowest thrust).
* ``TO\MONT_TO.SLDASM``: both, with the wheels and the wishbone / link bars, to check them.
* Exchange copies of the two parts for the optimisation software (``export()``): STEP AP214 and
  Parasolid ``.x_t`` (solid bodies) and binary STL in mm, untranslated (``to_run.py`` voxelises
  it). SolidWorks' export preferences are set for the export and restored afterwards: with the
  STEP output set to "3D curves" or STL "translate to positive space", the files come out as
  sketch lines only, or moved.

Every size is a placeholder until the parts (rod ends, hub, bearings, disc, caliper) are chosen.

Usage:  python -I build_design_space.py            (build everything)
        python -I build_design_space.py --export   (only re-export the four parts)
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import build_pdf_suspension as B  # noqa: E402
from build_pdf_suspension import C, MM  # noqa: E402

TO = os.path.join(B.FOLDER, "TO")
DATA = os.path.join(TO, "design_space.json")
SPACE_RGB = (0.55, 0.75, 0.95)
FIXED_RGB = (0.95, 0.35, 0.20)


def cut_bar(b, name, p1, p2, dia_mm):
    """A circular-profile sweep CUT along a 3D sketch line; None if it misses the body."""
    path = b.sketch3d(name + "_eixo", lambda sm: C(sm, "CreateLine", *B.m(p1), *B.m(p2)) is not None)
    if path is None:
        return None
    fm = b.model.FeatureManager
    data = C(fm, "CreateDefinition", 18)  # swFmSweepCut
    data.CircularProfile = True
    data.CircularProfileDiameter = dia_mm * MM
    b.clear()
    f = C(fm, "CreateFeature", data) if C(path, "Select2", False, 4) else None
    b.clear()
    if f is not None:
        f.Name = name
    b.hide(path)
    return f


def subtract_caliper(b, c):
    """Cut the caliper's real body (at its pose) from the design-space body: its bodies are
    copied from the part, moved, made into features here and subtracted (combine, cut)."""
    path = os.path.join(B.FOLDER, "BRAKES", c["brake"]["caliper_file"])
    doc = C(b.sw, "GetOpenDocumentByName", path) or C(b.sw, "OpenDoc6", path, 1, 1 | 2, "", B.byref_long(),
                                                       B.byref_long())
    rows = [v for r in c["brake"]["caliper_rows"] for v in r]
    xf = C(b.math, "CreateTransform", B.dbl_array(rows + [v * MM for v in c["brake"]["caliper_origin"]] + [1, 0, 0, 0]))
    tools = []
    for body in C(doc, "GetBodies2", 0, False) or []:
        t = C(body, "Copy")
        C(t, "ApplyTransform", xf)
        tools.append(t)
    C(b.sw, "CloseDoc", C(doc, "GetTitle"))
    act = C(b.sw, "ActivateDoc3", C(b.model, "GetTitle"), False, 1, B.byref_long())
    if act is not None:
        b.model = act
    main_body = max(C(b.model, "GetBodies2", 0, False), key=lambda x: C(x, "GetMassProperties", 1.0)[3])
    v0 = C(main_body, "GetMassProperties", 1.0)[3]
    feats = [C(b.model, "CreateFeatureFromBody3", t, False, 0) for t in tools]
    if any(f is None for f in feats):
        b.fail("caliper bodies into the design-space part")
        return
    bodies = C(b.model, "GetBodies2", 0, False)
    main_body = max(bodies, key=lambda x: C(x, "GetMassProperties", 1.0)[3])
    others = [x for x in bodies if x is not main_body and abs(C(x, "GetMassProperties", 1.0)[3] - v0) > 1e-12]
    from win32com.client import VARIANT
    import pythoncom
    arr = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_DISPATCH, others)
    f = C(b.model.FeatureManager, "InsertCombineFeature", 15902, main_body, arr)   # SWBODYCUT
    if f is None:
        b.fail("caliper cut (combine)")
        return
    f.Name = "keepout_caliper"
    v1 = sum(C(x, "GetMassProperties", 1.0)[3] for x in C(b.model, "GetBodies2", 0, False))
    print(f"   caliper cut: {(v0 - v1) / MM ** 3 / 1e3:.1f} cm3 removed", flush=True)


# SolidWorks swconst values (SolidWorks.Interop.swconst.dll)
_TOGGLES = {69: True, 71: True, 397: True, 497: False}   # STL binary, STL untranslated, STEP face props, no 3D curves
_INTS = {75: 214, 142: 0, 78: 2, 211: 0}                    # STEP AP214, solids/surfaces, STL fine, STL in mm


def export(b, doc, base):
    """STEP, Parasolid and STL copies of an open part, with the export preferences forced and
    then restored."""
    old_t = {k: C(b.sw, "GetUserPreferenceToggle", k) for k in _TOGGLES}
    old_i = {k: C(b.sw, "GetUserPreferenceIntegerValue", k) for k in _INTS}
    try:
        for k, v in _TOGGLES.items():
            C(b.sw, "SetUserPreferenceToggle", k, v)
        for k, v in _INTS.items():
            C(b.sw, "SetUserPreferenceIntegerValue", k, v)
        for ext in (".STEP", ".x_t", ".STL"):
            err = C(doc, "SaveAs3", base + ext, 0, 2)
            if err:
                b.fail(f"export {os.path.basename(base)}{ext} (error {err})")
    finally:
        for k, v in old_t.items():
            C(b.sw, "SetUserPreferenceToggle", k, bool(v))
        for k, v in old_i.items():
            C(b.sw, "SetUserPreferenceIntegerValue", k, int(v))


def export_only():
    b = B.Build()
    for cid in ("FL", "RL"):
        for stem in (f"ESPACO_PROJETO_{cid}", f"NAO_PROJETO_{cid}"):
            p = os.path.join(TO, stem + ".SLDPRT")
            doc = C(b.sw, "GetOpenDocumentByName", p) or C(b.sw, "OpenDoc6", p, 1, 1, "", B.byref_long(),
                                                           B.byref_long())
            export(b, doc, os.path.splitext(p)[0])
            C(b.sw, "CloseDoc", C(doc, "GetTitle"))
            print("exported", stem, flush=True)
    return 1 if b.fails else 0


def main():
    if "--export" in sys.argv:
        return export_only()
    d = json.load(open(DATA, encoding="utf-8"))
    b = B.Build()
    paths = {}
    for cid, c in d["corners"].items():
        # design space
        b.model = b.new_doc(8)
        for i, e in enumerate(c["envelope"]):
            b.bar(f"envelope_{i}", e["a"], e["b"], SPACE_RGB, 2 * e["r"])
        cuts = 0
        for jn, j in c["joints"].items():
            k = j["rod_end_keepout"]
            cuts += cut_bar(b, f"keepout_rodend_{jn}", k["a"], k["b"], 2 * k["r"]) is not None
        for k in c["keepouts"]:
            cuts += cut_bar(b, f"keepout_{k['name']}", k["a"], k["b"], 2 * k["r"]) is not None
        # bearing bore (placeholder), run 1 mm past both ends, and the hub end / CV joint
        bg = c["bearing"]
        u = [(q - p) for p, q in zip(bg["a"], bg["b"])]
        n = sum(v * v for v in u) ** 0.5
        u = [v / n for v in u]
        cut_bar(b, "keepout_rolamento", bg["inner_face"], [q + v for q, v in zip(bg["bore_end"], u)],
                2 * bg["bore_r"])
        cut_bar(b, "keepout_rolamento_ressalto", [p - v for p, v in zip(bg["a"], u)], bg["inner_face"],
                2 * bg["shoulder_r"])
        he = c["hub_end"]
        cut_bar(b, "keepout_cubo_ou_junta", he["a"], he["b"], 2 * he["r"])
        subtract_caliper(b, c)
        C(b.model, "ForceRebuild3", False)
        p_space = os.path.join(TO, f"ESPACO_PROJETO_{cid}.SLDPRT")
        b.save_as(p_space)
        vol = C(b.model.Extension, "CreateMassProperty").Volume / MM ** 3
        nb = len(C(b.model, "GetBodies2", 0, False) or [])
        print(f"{cid}: design space {vol / 1e3:.0f} cm3 in {nb} body/bodies, {cuts} keep-out cuts", flush=True)
        export(b, b.model, os.path.splitext(p_space)[0])
        # non-design: clevis ears
        b.model = b.new_doc(8)
        for jn, j in c["joints"].items():
            for i, e in enumerate(j["ears"]):
                b.bar(f"orelha_{jn}_{i}", e["a"], e["b"], FIXED_RGB, 2 * e["r"])
        for i, lug in enumerate(c["brake"]["lugs"]):
            b.bar(f"orelha_pinca_{i}", lug["a"], lug["b"], FIXED_RGB, 2 * lug["r"])
        bg = c["bearing"]
        b.bar("anel_rolamento", bg["a"], bg["b"], FIXED_RGB, 2 * bg["ring_r"])
        u = [(q - p) for p, q in zip(bg["a"], bg["b"])]
        n = sum(v * v for v in u) ** 0.5
        u = [v / n for v in u]
        cut_bar(b, "furo_rolamento", bg["inner_face"], [q + v for q, v in zip(bg["b"], u)], 2 * bg["bore_r"])
        cut_bar(b, "furo_ressalto", [p - v for p, v in zip(bg["a"], u)], bg["inner_face"], 2 * bg["shoulder_r"])
        C(b.model, "ForceRebuild3", False)
        p_fixed = os.path.join(TO, f"NAO_PROJETO_{cid}.SLDPRT")
        b.save_as(p_fixed)
        export(b, b.model, os.path.splitext(p_fixed)[0])
        paths[cid] = (p_space, p_fixed)
    # check assembly: the design spaces with the wheels and the bars
    b.model = b.new_doc(9)
    asm = os.path.join(TO, "MONT_TO.SLDASM")
    b.save_as(asm)
    title = C(b.model, "GetTitle")
    act = C(b.sw, "ActivateDoc3", title, False, 1, B.byref_long())
    if act is not None:
        b.model = act
    ident = [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0]
    _, wheels = B.load_points()
    brakes = json.load(open(os.path.join(B.FOLDER, "BRAKES", "brakes.json"), encoding="utf-8"))["corners"]
    for cid, (ps, pf) in paths.items():
        b.add_fixed(ps, ident, title)
        b.add_fixed(pf, ident, title)
        b.add_wheel(cid, wheels[cid], title)
        br = brakes[cid]
        b.add_fixed(os.path.join(B.FOLDER, "BRAKES", br["caliper_file"]),
                    [v for r in br["caliper_rows"] for v in r] + [v * MM for v in br["caliper_origin"]], title)
        b.add_fixed(os.path.join(B.FOLDER, "BRAKES", "Disco_de_freio.SLDPRT"),
                    [v for r in br["disc_rows"] for v in r] + [v * MM for v in br["disc_origin"]], title)
    for extra in (B.PART, B.TIE_RODS):
        b.add_fixed(extra, ident, title)
    C(b.model, "ForceRebuild3", False)
    C(b.model, "Save3", 1, B.byref_long(), B.byref_long())
    print(f"done, {b.fails} failure(s)")
    return 1 if b.fails else 0


if __name__ == "__main__":
    sys.exit(main())
