"""The rear rocker's pivot bracket on the frame (left; the right one is its mirror image but for tube T1's direction): shape only.

Two 4 mm tabs hold the pivot sleeve. The front tab is coped and welded to the frame's upright tube V and
to tube T1, which leaves the same node and passes 7 mm from the bolt; a boss fills the space between tab and T1. Nothing of the frame lies behind that node, and the
rocker's mid-plane is 26 mm behind it, so the rear tab is tied to tube V by a small welded box: two webs that
land near the tube's top and bottom (they carry the offset moment as a pair of forces) and two end caps.

Frame: the rear rocker's (``rocker_weldment.frame("rear")``): x to the rod eye, y towards the damper eye
(inboard), z along the pivot axis, forward on the left side. All sizes are design_intent, mm.
"""
from __future__ import annotations

import numpy as np
import rocker_weldment as W

T = 4.0                                    # webs and caps
T_TAB = 6.0
R_EYE = 14.0
Z0 = W.SLEEVE_LEN / 2                      # inner face of each tab
Z1 = Z0 + T_TAB
# tubes, axes fitted to the chassis part's surface: (point, direction, outer radius, wall); the stubs of the
# stress check run from the first to the second distance along the axis, nearly to the next node
TUBES = {"V": ((-30.46, -43.97, 22.28), (-0.9940, -0.0606, 0.0909), 12.7, 1.9, (-15.0, 185.0)),
         "T1": ((-30.16, -44.53, 26.23), (0.4066, 0.8246, 0.3936), 12.7, 1.9, (0.0, 200.0)),
         "T2": ((-30.15, -44.53, 26.23), (0.7520, 0.4180, 0.5100), 12.7, 1.9, (0.0, 70.0)),
         "D": ((-30.14, -44.54, 26.22), (0.0982, -0.1433, 0.9848), 12.7, 1.9, (0.0, 115.0))}
# the chassis part is not symmetric here: on the right, T1 leans 2.35 deg away from the left one's mirror image (3 mm at
# the saddle). Direction in the left frame, i.e. mirrored back; V, T2 and D match within 0.1 mm
T1_RIGHT = (0.3840, 0.8470, 0.3676)
REAR = [((0.0, 0.0), R_EYE), ((-70.0, -40.0), 5.0), ((-70.0, -54.0), 5.0), ((-17.0, -54.0), 5.0)]
FRONT = [((0.0, 0.0), 16.0), ((-70.0, -24.0), 4.0), ((-70.0, -40.0), 4.0), ((-20.0, -38.0), 4.0)]
WEB_Y = {"web_top": -36.0, "web_bottom": -54.0}     # mid-planes
WEB_X = (-71.0, -16.0)
CAP_X = {"cap_low": -69.0, "cap_high": -18.0}
# saddles, parts of a split tube on the rear side of tubes V and T1, so that webs and boss do not dent the 1.9 mm walls:
# (thickness, half angle either side of straight back, distances along the tube)
SADDLES = {"V": (3.0, 65.0, (-14.0, 42.0)), "T1": (4.0, 70.0, (42.0, 110.0))}
# the designer's choice of 2026-12-23, provisional until the whole geometry is done: the frame tubes that meet at this
# node in 4130 (normalised, handbook yield in rocker_weldment.SY). The bracket itself stays 1020
FRAME_STEEL = "4130N"
STUBS = ("V", "T1", "D")                       # tubes in the stress model (T2 and T1 nearly touch: no mesh)
GAP = 1.0                                          # kept free to tube T2
# boss between the front tab and the underside of tube T1, tapped M8 (with the tab) for the pivot bolt. T1 runs almost
# along the pivot's load, so the front half of it goes into the tube as tension
BOSS_R, BOSS_TOP = 11.0, 40.0
TAP = 6.8
# optional frame tube joining the left and right rear tabs, across the car: (outer diameter, wall, distance of its
# axis from the bolt's, seen along the bolt: room for the bolt head and a socket)
CROSS = (19.0, 1.5, 20.0)


def tube(n: str, side: str = "L"):
    """Ends of the axis, outer radius, wall; "V saddle" is the tube with its saddle on, "T1 gap" with the free gap."""
    n, _, more = n.partition(" ")
    gap = {"": 0.0, "gap": GAP, "saddle": SADDLES[n][0] if n in SADDLES else 0.0}[more]
    p, d, r, w, s = TUBES[n]
    d = T1_RIGHT if (n, side) == ("T1", "R") else d
    r += gap
    d = W.unit(d)
    return np.array(p) + s[0] * d, np.array(p) + s[1] * d, r, w


def cross():
    """The cross tube on the rear tab: (point beside the bolt on its axis, direction to the car's middle, length to it)."""
    od, _, off = CROSS
    R, o = W.frame("rear")
    d = R @ np.array([1.0, 0, 0])
    side = W.unit([-d[1], d[0]])                                # square to the tube, away from the rod eye
    p = np.array([*(off * side), -Z1 - od / 2])
    return p, d, abs(float(o[0] + (p @ R)[0]))


def outline(circles):
    return W.hull([(np.array(c), r) for c, r in circles])


def rect(x0, x1, y0, y1):
    p = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [("L", p[i], p[(i + 1) % 4]) for i in range(4)]


def saddle(q: str, side: str = "L"):
    """``(axis start, axis end, straight-back direction, sideways direction, outline)``; outline in (sideways, back)."""
    t, half, s = SADDLES[q]
    p, d, r, *_ = TUBES[q]
    d = T1_RIGHT if (q, side) == ("T1", "R") else d
    d = W.unit(d)
    back = W.unit(np.array([0, 0, -1.0]) + d[2] * d)
    h = np.radians(half)

    def on(a, k):
        return (k * np.sin(a), k * np.cos(a))
    R = r + t
    return np.array(p) + s[0] * d, np.array(p) + s[1] * d, back, np.cross(d, back), [
        ("A", on(h, R), on(-h, R), on(0, R)), ("L", on(-h, R), on(-h, r)), ("A", on(-h, r), on(h, r), on(0, r)), ("L", on(h, r), on(h, R))]


def pieces():
    """``(name, axis the plate is square to, position along it, thickness, outline, tubes that cope it)``.
    Outline coordinates: axis v -> (x, y), f -> (x, z), s -> (y, z), as build_upright's planes."""
    lo, hi = min(WEB_Y.values()) + T / 2, max(WEB_Y.values()) - T / 2
    out = [("tab_rear", "v", -(Z0 + Z1) / 2, T_TAB, outline(REAR), ()),
           ("tab_front", "v", (Z0 + Z1) / 2, T_TAB, outline(FRONT), ("V", "T1", "T2 gap")),
           ("boss", "v", (Z1 + BOSS_TOP) / 2, BOSS_TOP - Z1, [("A", (BOSS_R, 0.0), (-BOSS_R, 0.0), (0.0, BOSS_R)), ("A", (-BOSS_R, 0.0), (BOSS_R, 0.0), (0.0, -BOSS_R))],
            ("T1 saddle", "T2 gap"))]
    out += [(n, "f", y, T, rect(*WEB_X, -Z0, 24.0), ("V saddle",)) for n, y in WEB_Y.items()]
    out += [(n, "s", x, T, rect(lo, hi, -Z0, 24.0), ("V saddle",)) for n, x in CAP_X.items()]
    return out
