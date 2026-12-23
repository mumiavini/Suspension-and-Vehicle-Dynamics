"""The front and rear suspension rockers of Xasis 35: shape, joints, loads (no CAD, no FE here).

One construction for both axles: two laser-cut plates, a welded hub tube with a bushing in each
end, two weld-on bosses at the rod eye. The plates are flat and symmetric about the rocker's
mid-plane, so ONE part per axle serves left and right (turned over).

Rocker frame (mm): origin on the pivot, X to the rod eye, Y towards the damper eye, Z along the
pivot axis, z = 0 on the mid-plane. Eyes come from the layouts already chosen:
front ``BALANCIM/rocker.json`` (designer's choice), rear ``rocker_rear`` of the project file
(carried over from the earlier stages' concept H, design_intent). Sizes here are design_intent.
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FOLDER = os.path.dirname(HERE)
REPO = os.path.dirname(FOLDER)
sys.path[:0] = [HERE, REPO, os.path.join(REPO, "scripts")]
import x35geo  # noqa: E402

BALANCIM = os.path.join(FOLDER, "BALANCIM")

T_PLATE = 4.0            # laser-cut sheet, as the uprights' bearing-ring plate and arm
GAP = 25.0               # between the plates: the coil-over's 24 mm eye + 0.5 each side
HUB_OD, HUB_ID = {"front": 22.0, "rear": 25.0}, 14.0
HUB_LEN = 40.0           # 3.5 mm out of each plate, for the outer fillet weld
BUSH_ID, BUSH_LEN = 12.0, 12.0     # flanged composite bushing 12 x 14 x 12, 1 mm flange, one per end
FLANGE_T = 1.0
SLEEVE_ID = 8.0          # Ø 12 x 8 steel sleeve, clamped between the tabs by the M8 bolt
SLEEVE_LEN = HUB_LEN + 2 * FLANGE_T + 0.2
BOSS_OD = {"front": 18.0, "rear": 22.0}
ROD_END_W = 12.0         # M8 rod end, inner ring width
SPACER = 1.0             # each side of the rod end
BOSS_LEN = (GAP - ROD_END_W) / 2 - SPACER
BOLT = 8.0
TAB_T = 4.0
# the clamped stacks that tie the plates at the two eyes, as the stress check models them:
# rod eye: a Ø 11 x 8 tube (as stiff in bending as the rod end's Ø 10.3 ring with the bolt in it);
# damper eye: the Ø 12 x 8 steel sleeve in the coil-over's Ø 12 eye, as long as the gap
ROD_STACK_OD, EYE_SLEEVE_OD = 11.0, 12.0
SF = 1.5

# outline radii; the front's pivot radius is just the hub plus a 3 mm weld: a frame tube runs 17 mm from the pivot
R_OUT = {"front": {"pivot": 14.0, "rod": 13.0, "damper": 12.0},
         "rear": {"pivot": 17.5, "rod": 16.0, "damper": 13.0}}


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def eyes(axle: str) -> dict:
    """The layout's points of the left corner, chassis frame (mm)."""
    if axle == "front":
        g = json.load(open(os.path.join(BALANCIM, "rocker.json"), encoding="utf-8"))["corners"]["FL"]
        return {k: np.array(v, float) for k, v in g.items()}
    g = json.load(open(x35geo.PROJECT, encoding="utf-8"))["rocker_rear"]
    return {k: np.asarray(x35geo.iso_to_ch(np.array(g[k], float)), float)
            for k in ("rod_mount", "rocker_pivot", "rocker_rod", "rocker_damper", "damper_chassis")}


def frame(axle: str, right: bool = False):
    """``(R, o)``: rows of R are the rocker's X, Y, Z in the chassis frame, o the pivot.
    The pivot is put in the plane of the two eyes (the front's points are 0.5 mm out of plane)."""
    e = eyes(axle)
    p, r, d = (e[k] * ([-1, 1, 1] if right else [1, 1, 1]) for k in ("rocker_pivot", "rocker_rod", "rocker_damper"))
    x = unit(r - p)
    z = unit(np.cross(x, d - p))
    return np.array([x, np.cross(z, x), z]), p


def points(axle: str) -> dict:
    """The eyes in the rocker frame, 2D."""
    e = eyes(axle)
    R, o = frame(axle)
    return {"pivot": np.zeros(2), "rod": (R @ (e["rocker_rod"] - o))[:2], "damper": (R @ (e["rocker_damper"] - o))[:2]}


def hull(circles):
    """Convex outline round ``[(centre, radius)]`` given counter-clockwise: lines and arcs."""
    seg = []
    n = len(circles)
    for i in range(n):
        (a, ra), (b, rb) = circles[i], circles[(i + 1) % n]
        d = b - a
        L = np.linalg.norm(d)
        th = math.atan2(d[1], d[0]) - math.pi / 2 + math.asin((ra - rb) / L)   # outward normal
        # the common outer tangent of a counter-clockwise pair lies on its right
        nrm = np.array([math.cos(th), math.sin(th)])
        seg.append((a + ra * nrm, b + rb * nrm, th))
    out = []
    for i in range(n):
        (_, q, t0), (p, _, t1) = seg[i], seg[(i + 1) % n]
        c, r = circles[(i + 1) % n]
        out.append(("L", tuple(seg[i][0]), tuple(q)))
        while t1 < t0:
            t1 += 2 * math.pi
        tm = (t0 + t1) / 2
        out.append(("A", tuple(q), tuple(p), tuple(c + r * np.array([math.cos(tm), math.sin(tm)]))))
    return out


# an extra outline circle on the open side of the front's pivot (its section there would be too thin)
BULGE = {"front": [((5.0, 29.0), 13.0)], "rear": []}
# inward curve of the edge damper eye -> pivot. A number: its depth. Three: (radius of the curve, radius
# of the fillet that leads it into the pivot circle, angle where the fillet ends, deg)
RELIEF = {"front": (45.0, 9.0, 172.0), "rear": 4.0}
# inward curve of the edge pivot -> rod eye: the frame tube is under it at full droop
UNDERCUT = {"front": 2.0, "rear": 0.0}
# rounded window: circles inside the plate
WINDOW = {"front": None, "rear": [((16.0, 29.0), 8.0), ((38.0, 19.0), 8.0), ((-15.0, 54.0), 8.0)]}


# rear: a cross web between the plates along the rod-eye / damper-eye edge, so the two plates work as
# a box under side load: (start from the rod eye, end from the damper eye, outward offset, thickness)
WEB = {"front": None, "rear": (34.0, 28.0, 8.5, 3.0)}


def web(axle: str):
    if not WEB[axle]:
        return None
    P = points(axle)
    a, b, off, t = WEB[axle]
    d = unit(P["damper"] - P["rod"])
    n = np.array([d[1], -d[0]])                     # outward: away from the pivot
    n = n if n @ P["rod"] > 0 else -n
    p, q = P["rod"] + a * d + off * n, P["damper"] - b * d + off * n
    h = n * t / 2
    c = [tuple(p - h), tuple(q - h), tuple(q + h), tuple(p + h)]
    return [("L", c[i], c[(i + 1) % 4]) for i in range(4)]


def outline(axle: str, P: dict | None = None):
    """The plate's outline, round the eyes ``P`` (default: the design's)."""
    P, r = P or points(axle), R_OUT[axle]
    c = [(P["pivot"], r["pivot"]), (P["rod"], r["rod"])]
    c += [(np.array(q), v) for q, v in BULGE[axle]]
    lp = hull(c + [(P["damper"], r["damper"])])
    # the edge damper eye -> pivot, curved inwards: the coil-over's shoulder swings past it in droop
    i = len(lp) - 2
    if UNDERCUT[axle]:
        p, q = np.array(lp[0][1]), np.array(lp[0][2])
        n = unit(q - p)
        lp[0] = ("A", tuple(p), tuple(q), tuple((p + q) / 2 + UNDERCUT[axle] * np.array([-n[1], n[0]])))
    a, b = np.array(lp[i][1]), np.array(lp[i][2])
    if isinstance(RELIEF[axle], float):
        d = unit(b - a)
        lp[i] = ("A", tuple(a), tuple(b), tuple((a + b) / 2 + RELIEF[axle] * np.array([-d[1], d[0]])))
        return lp
    big, small, end = RELIEF[axle]
    o, rp = P["pivot"], r["pivot"]
    q = np.array(lp[i + 1][2]) - o
    t0, t1 = math.radians(end), math.atan2(q[1], q[0]) % (2 * math.pi)

    def on(t):
        return o + rp * np.array([math.cos(t), math.sin(t)])
    b = on(t0)
    f = o + (rp + small) / rp * (b - o)                         # fillet centre: touches the pivot circle at b
    v = f - a                                                   # curve centre: big from a, big - small from f
    L = np.linalg.norm(v)
    s = (big ** 2 - (big - small) ** 2 + L ** 2) / (2 * L)
    c = a + s * v / L - math.sqrt(big ** 2 - s ** 2) * np.array([-v[1], v[0]]) / L
    t = c + big * unit(f - c)                                   # where the curve runs into the fillet
    lp[i:i + 2] = [("A", tuple(a), tuple(t), tuple(c + big * unit((a + t) / 2 - c))),
                   ("A", tuple(t), tuple(b), tuple(f + small * unit((t + b) / 2 - f))),
                   ("A", tuple(b), lp[i + 1][2], tuple(on((t0 + t1) / 2)))]
    return lp


def window(axle: str):
    return [hull([(np.array(q), v) for q, v in WINDOW[axle]])] if WINDOW[axle] else []


def polyline(loop, n=16):
    """Points along a loop of lines and arcs."""
    pts = []
    for e in loop:
        if e[0] == "L":
            a, b = np.array(e[1]), np.array(e[2])
            pts += [a + (b - a) * t for t in np.linspace(0, 1, 4 * n, endpoint=False)]
        else:
            a, b, m = (np.array(v) for v in e[1:4])
            A = 2 * np.array([b - a, m - a])
            c = np.linalg.solve(A, [b @ b - a @ a, m @ m - a @ a])
            r = np.linalg.norm(a - c)
            t = [math.atan2(*(v - c)[::-1]) for v in (a, m, b)]
            sg = 1.0 if (m - a)[0] * (b - m)[1] - (m - a)[1] * (b - m)[0] > 0 else -1.0
            while sg * (t[1] - t[0]) < 0:
                t[1] += sg * 2 * math.pi
            while sg * (t[2] - t[1]) < 0:
                t[2] += sg * 2 * math.pi
            pts += [c + r * np.array([math.cos(q), math.sin(q)]) for q in np.linspace(t[0], t[2], n, endpoint=False)]
    return np.array(pts)


def inside(p, poly) -> bool:
    """Is the point ``p`` inside the closed polygon ``poly`` (n, 2)?"""
    a, b = poly, np.roll(poly, -1, 0)
    m = (a[:, 1] > p[1]) != (b[:, 1] > p[1])
    x = a[m, 0] + (p[1] - a[m, 1]) * (b[m, 0] - a[m, 0]) / (b[m, 1] - a[m, 1])
    return bool((x > p[0]).sum() % 2)


# ----------------------------------------------------------------------------------- loads
TRAVELS = (0.0, 18.0, 36.0)          # a 3 g bump anywhere from ride height to full bump
SIDE = 0.05                          # side load on the rod eye, share of the rod force (estimate)


def loads(axle: str) -> dict:
    """Forces the rod, the coil-over and the pivot put on the rocker, rocker frame, N, no safety
    factor: 3 g at the wheel (LOADS/upright_loads.json) through the linkage at each travel."""
    import rocker_clearance as K
    import rocker_plate_study as RP

    from apps.vdstudio.engine import geometry as G
    p = RP.project_with_steering()
    cid = "FL" if axle == "front" else "RL"
    geo = G.resolve(p)
    fz = -json.load(open(os.path.join(FOLDER, "LOADS", "upright_loads.json"), encoding="utf-8"))["cases"][cid]["bump_3g"]["tyre_force_N"][2]
    e = eyes(axle)
    sw, ps = K.poses(geo.corner(cid), e, list(TRAVELS))
    out = {"wheel_N": fz, "cases": []}
    for z, mr, rd, (_, R, r, d, m) in zip(TRAVELS, sw.motion_ratio, sw.rod_per_damper, ps):
        fd = fz / float(mr)
        damper = R @ (fd * unit(d - e["damper_chassis"]))
        rod = R @ (fd * float(rd) * unit((m - r) if axle == "front" else (r - m)))   # pullrod / pushrod
        P = points(axle)
        mz = float(sum(P[k][0] * f[1] - P[k][1] * f[0] for k, f in (("rod", rod), ("damper", damper))))
        r2 = float(np.linalg.norm(rod) * np.linalg.norm(P["rod"]))
        out["cases"].append({"travel_mm": z, "motion_ratio": round(float(mr), 4), "rod_N": rod.round(1).tolist(),
                             "damper_N": damper.round(1).tolist(), "pivot_N": (-(rod + damper)).round(1).tolist(),
                             "moment_error_pct": round(100 * abs(mz) / r2, 2)})
    return out


# ----------------------------------------------------------------------------------- joints
SY = {"1020": 210.0, "4130N": 435.0, "8.8": 640.0, "10.9": 900.0}     # MPa; 4130N: normalised, handbook
ROD = {"front": (16.0, 1.0), "rear": (16.0, 1.5)}                      # tube OD, wall (1020)
BUSH_LIMIT = 140.0            # composite (PTFE / bronze) bushing, moving load, MPa: typical catalogue value
AREA_M8 = 36.6                # thread stress area
TAB_EDGE = 11.0               # hole centre to the tab's edge
TAB_ROOT = 28.0               # the tab's width at the weld


def joints(axle: str) -> dict:
    """Hand checks of the parts round the rocker, 3 g bump x SF, worst of the travels.
    ``{name: (value, limit, unit, how)}``."""
    L = loads(axle)
    top = {k: SF * max(float(np.linalg.norm(c[k + "_N"])) for c in L["cases"]) for k in ("rod", "damper", "pivot")}
    e = eyes(axle)
    ln = float(np.linalg.norm(e["rocker_rod"] - e["rod_mount"]))
    inertia = math.pi / 64 * 12 ** 4                # sleeve and bolt side by side fill the Ø 12 circle
    out = {}
    # rod eye bolt: as if the stack were loose (worst): half the force, from the middle half of the ring to 2 mm into the boss
    m = top["rod"] / 2 * (2 + SPACER + ROD_END_W / 4)
    out["rod bolt M8 10.9, bending with the stack loose"] = (32 * m / (math.pi * BOLT ** 3), SY["10.9"], "MPa")
    # coil-over eye: 24 mm wide load on sleeve + bolt, held 1.5 mm outside its ends
    m = top["damper"] / 2 * (24 / 4 + 0.5 + 1.0)
    out["coil-over eye sleeve Ø 12 x 8 (1020), bending"] = (m * 6 / inertia, SY["1020"], "MPa")
    # pivot: each bushing's middle to its tab
    m = top["pivot"] / 2 * (SLEEVE_LEN / 2 - (HUB_LEN / 2 - BUSH_LEN / 2))
    out["pivot sleeve Ø 12 x 8 (4130N), bending"] = (m * 6 / inertia, SY["4130N"], "MPa")
    out["pivot bolt M8 8.8, bending inside the sleeve"] = (m * 4 / inertia, SY["8.8"], "MPa")
    out["pivot bolt M8 8.8, shear"] = (top["pivot"] / 2 / AREA_M8, 0.577 * SY["8.8"], "MPa")
    out["bushings 12 x 14 x 12, pressure"] = (top["pivot"] / (2 * BUSH_ID * BUSH_LEN), BUSH_LIMIT, "MPa")
    if axle == "front":
        f = top["pivot"] / 2
        out["pivot tab 4 mm (1020), tear-out"] = (f / (2 * TAB_T * (TAB_EDGE - BOLT / 2)), 0.577 * SY["1020"], "MPa")
        # pull along the tab (away from the tube) + the sideways share bending it at the weld, 16 mm below the hole
        away = np.array([-23.42, 0.0, -18.21]) / math.hypot(23.42, 18.21)
        R, _ = frame(axle)
        s = 0.0
        for c in L["cases"]:
            q = -SF / 2 * (np.array(c["pivot_N"]) @ R)
            n = float(q @ away)
            s = max(s, abs(n) / (TAB_ROOT * TAB_T) + float(np.linalg.norm(q - n * away)) * 16 * 6 / (TAB_T * TAB_ROOT ** 2))
        out["pivot tab 4 mm (1020), pull + bending at the weld"] = (s, SY["1020"], "MPa")
        out["pivot tab 4 mm (1020), bearing"] = (f / (BOLT * TAB_T), 1.5 * SY["1020"], "MPa")
    od, w = ROD[axle]
    di = od - 2 * w
    out[f"rod tube Ø {od:g} x {w:g} (1020), {'tension' if axle == 'front' else 'compression'}"] = (
        top["rod"] / (math.pi / 4 * (od ** 2 - di ** 2)), SY["1020"], "MPa")
    if axle == "rear":
        out["rod buckling (pinned ends)"] = (top["rod"], math.pi ** 2 * 205000 * math.pi / 64 * (od ** 4 - di ** 4) / ln ** 2, "N")
    out["M8 rod-end thread, axial (8.8)"] = (top["rod"] / AREA_M8, SY["8.8"], "MPa")
    return {"forces_with_SF_N": {k: round(v) for k, v in top.items()}, "rod_length_mm": round(ln, 1),
            "checks": {k: {"value": round(v[0], 1), "limit": round(v[1], 1), "unit": v[2], "use_pct": round(100 * v[0] / v[1])} for k, v in out.items()}}


if __name__ == "__main__":
    for ax in ("front", "rear"):
        J = joints(ax)
        print(ax, J["forces_with_SF_N"], "rod", J["rod_length_mm"], "mm")
        for k, v in J["checks"].items():
            print(f"    {k:58s} {v['value']:8.1f} / {v['limit']:8.1f} {v['unit']}  {v['use_pct']} %")
