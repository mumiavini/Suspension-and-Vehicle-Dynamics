r"""
Front coil-over BETWEEN THE WISHBONES (direct acting, no rod or rocker), evaluated on the
project's own kinematics: DWSolver poses of the lower wishbone (vdcore.analysis.rocker.body_transform),
the CAD frame model and the estimates of scripts/rocker_concepts.py.

Layout (left corner; the right is the mirror):
  lower eye  on a bracket on top of the LCA REAR leg (behind the tie rod), at fraction s of the
             leg from its inboard pivot toward the ball joint, BRACKET_MM above the leg;
  upper eye  on a chassis bracket at (x_u, y_u, z_u); z_u is set so the damper sits at mid stroke
             at ride (equal droop / bump margins, 191.5 mm eye to eye);
  s          is solved so the motion ratio (damper / wheel) is TARGET_MR at ride, like every other
             concept (a comparison query, not a choice).

Checked over +-36 mm of wheel travel and, for the steered members, +-38 mm of rack:
  coil-over body (spring OD 66 mm: the real Amortecedor's, not the 55 mm drawing) and eyes
  against the frame tubes, the UCA legs, the LCA front leg, the tie rod and the 13" rim; the
  damper's length against its 165..220 mm range; the bracket lengths to the nearest tube / node.

Usage:  python direct_acting_front.py <out.json> [x_u,y_u ...]
"""
import json
import math
import sys
from pathlib import Path

REPO = Path(r"C:\soft\FSAE\Suspension and Vehicle Dynamics")
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "scripts"))

import numpy as np  # noqa: E402

import rocker_concepts as R  # noqa: E402
from vdcore.analysis.rocker import body_transform  # noqa: E402
from vdcore.geometry.solver import DWSolver  # noqa: E402

TARGET_MR = 0.506
BRACKET_MM = 30.0
SPRING_R = 33.0            # real damper spring OD 66 mm
EYE_R = 20.0
BODY_FROM_EYE = 20.0       # full OD starts this far from each eye (drawing: (260-220)/2)
EXT, STROKE = 220.0, 57.0
RIDE_LEN = EXT - STROKE / 2.0
TRAVELS = (-36.0, -18.0, 0.0, 18.0, 36.0)


def P(p):
    return np.array([p.x_mm, p.y_mm, p.z_mm], float)


class Corner:
    def __init__(self, ctx):
        self.ctx = ctx
        self.c = ctx.geo.corner("FL")
        self.solver = DWSolver(self.c)
        self.cache = {}

    def solve(self, z, rack=0.0):
        k = (round(z, 3), round(rack, 3))
        if k not in self.cache:
            res = self.solver.solve(wheel_travel_mm=z, rack_mm=rack)
            if not res.converged:
                raise RuntimeError(f"no solve at {z:+.1f} mm, rack {rack:+.1f}")
            self.cache[k] = res
        return self.cache[k]

    def lca_point(self, p, z):
        rot, t = body_transform(self.c, self.solve(z), z, "lca")
        return rot @ p + t

    def lower_point(self, s):
        a, b = P(self.c.lca_inboard_rear), P(self.c.lca_outboard)
        return a + s * (b - a) + np.array([0.0, 0.0, BRACKET_MM])

    def upper_for(self, low, x_u, y_u):
        dxy = math.hypot(x_u - low[0], y_u - low[1])
        if dxy >= RIDE_LEN:
            return None
        return np.array([x_u, y_u, low[2] + math.sqrt(RIDE_LEN ** 2 - dxy ** 2)])

    def mr(self, low, up, z=0.0, h=0.5):
        l1 = np.linalg.norm(up - self.lca_point(low, z + h))
        l0 = np.linalg.norm(up - self.lca_point(low, z - h))
        return -(l1 - l0) / (2 * h)


def gaps(cr, low, up):
    ctx, c = cr.ctx, cr.c
    E = R.ESTIMATES
    out = {}

    def keep(k, v, where):
        if k not in out or v < out[k][0]:
            out[k] = (v, where)

    tube_r = E["frame_tube_od_mm"] / 2.0
    wish_r = E["wishbone_od_mm"] / 2.0
    tie_r = E["tie_rod_od_mm"] / 2.0
    r_rim = ctx.geo.axle_inputs("front").rim_diameter_in * 25.4 / 2.0
    lengths = []
    for z in TRAVELS:
        lo = cr.lca_point(low, z)
        lengths.append(float(np.linalg.norm(up - lo)))
        b0, b1 = R.trim(lo, up, BODY_FROM_EYE, BODY_FROM_EYE)
        parts = [("coil-over", b0, b1, SPRING_R), ("upper eye", up, up, EYE_R), ("lower eye", lo, lo, EYE_R)]
        for name, a, b, r in parts:
            for m in [m for m in ctx.members if not m.reference]:
                if name == "upper eye":
                    continue                     # it sits on its own bracket
                keep("gap_frame", R.seg_seg(a, b, m.a, m.b) - r - tube_r, f"{name} vs {m.name} at {z:+.0f}")
        for rack in np.linspace(-38.0, 38.0, 5):
            res = cr.solve(z, float(rack))
            lift = np.array([0.0, 0.0, z])
            legs = [("UCA front leg", P(c.uca_inboard_front), P(res.ubj) + lift),
                    ("UCA rear leg", P(c.uca_inboard_rear), P(res.ubj) + lift),
                    ("LCA front leg", P(c.lca_inboard_front), P(res.lbj) + lift)]
            tin = P(c.tie_rod_inboard) + np.array([0.0, rack, 0.0])
            tout = P(res.tro) + lift
            for name, a, b, r in parts:
                for ln, pa, pb in legs:
                    keep("gap_wishbones", R.seg_seg(a, b, pa, pb) - r - wish_r, f"{name} vs {ln} at {z:+.0f}")
                keep("gap_tie_rod", R.seg_seg(a, b, tin, tout) - r - tie_r,
                     f"{name} vs tie rod at {z:+.0f}, rack {rack:+.0f}")
            # the rim: a cylinder of the bead-seat radius on the spin axis, over the rim width
            rot, t = body_transform(c, res, z, "upright")
            wc = rot @ P(c.wheel_center) + t
            ax = rot @ np.array([0.0, 1.0, 0.0])
            for name, a, b, r in parts:
                for f in np.linspace(0.0, 1.0, 9):
                    q = a + f * (b - a)
                    d = q - wc
                    along = float(d @ ax)
                    radial = float(np.linalg.norm(d - along * ax))
                    if -80.0 <= along <= 80.0:
                        keep("gap_rim", radial - r_rim - r, f"{name} at {z:+.0f}, rack {rack:+.0f}")
        # the coil-over body against its own LCA rear leg, away from the bracket
        lp = (cr.lca_point(P(c.lca_inboard_rear), z), cr.lca_point(P(c.lca_outboard), z))
        keep("gap_own_leg", R.seg_seg(b0, b1, *lp) - SPRING_R - wish_r, f"coil-over vs LCA rear leg at {z:+.0f}")
    out = {k: (round(v, 1), w) for k, (v, w) in out.items()}
    out["eye_to_eye_mm"] = [round(x, 1) for x in lengths]
    out["margin_bump_mm"] = round(min(lengths) - (EXT - STROKE), 1)
    out["margin_droop_mm"] = round(EXT - max(lengths), 1)
    out["mr"] = [round(cr.mr(low, up, z), 3) for z in (-25.0, 0.0, 25.0)]
    out["damper_incl_deg"] = round(math.degrees(math.asin((up[2] - low[2]) / RIDE_LEN)), 1)
    br = R.bracket(ctx, up)
    out["upper_bracket"] = {k: (round(v, 1) if isinstance(v, float) else v) for k, v in br.items()}
    nd, node = R.nearest_node(ctx, up)
    out["upper_node_mm"] = round(nd, 1)
    return out


def design(cr, x_u, y_u):
    """s for TARGET_MR at ride (bisection), with the upper eye at (x_u, y_u, mid stroke)."""
    def f(s):
        low = cr.lower_point(s)
        up = cr.upper_for(low, x_u, y_u)
        return None if up is None else cr.mr(low, up) - TARGET_MR
    grid = [(s, f(s)) for s in np.linspace(0.2, 0.95, 16)]
    grid = [(s, v) for s, v in grid if v is not None]
    for (s0, v0), (s1, v1) in zip(grid, grid[1:]):
        if v0 * v1 <= 0:
            for _ in range(40):
                sm = 0.5 * (s0 + s1)
                vm = f(sm)
                if vm is None:
                    break
                if v0 * vm <= 0:
                    s1, v1 = sm, vm
                else:
                    s0, v0 = sm, vm
            s = 0.5 * (s0 + s1)
            low = cr.lower_point(s)
            return s, low, cr.upper_for(low, x_u, y_u)
    return None


def main(out, points):
    ctx = R.load_ctx()
    cr = Corner(ctx)
    rows = []
    for x_u, y_u in points:
        d = design(cr, x_u, y_u)
        if d is None:
            rows.append({"upper_xy": [x_u, y_u], "error": f"MR {TARGET_MR} not reachable"})
            print(rows[-1], flush=True)
            continue
        s, low, up = d
        g = gaps(cr, low, up)
        row = {"upper_xy": [x_u, y_u], "s": round(s, 3), "lower": [round(v, 1) for v in low],
               "upper": [round(v, 1) for v in up], **g}
        rows.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)
    json.dump(rows, open(out, "w", encoding="utf-8"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    pts = [tuple(float(v) for v in a.split(",")) for a in sys.argv[2:]] or \
          [(x, y) for x in (-60.0, -30.0, 0.0) for y in (255.0, 280.0, 305.0)]
    main(sys.argv[1], pts)
