"""Clearance of a rocker, its coil-over and its rod to the frame, over the wheel travel, measured on
the real surfaces: the chassis part's (``Xasis 35.SLDPRT``) and the team's coil-over model's (shaft
half on the rocker eye, body half on the chassis eye), both exported as STL by
``build_rockers.py --stl``. Gaps are distances between surface points about 1.5-3 mm apart (good to
about 0.3 mm) and unsigned: near 0 means touching or overlapping.

Usage: python rocker_clearance.py [front|rear]
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import rocker_weldment as W
import x35geo
from scipy.spatial import cKDTree

from apps.vdstudio.engine import geometry as G
from vdcore.analysis.rocker import RockerLayout, rocker_sweep

STL = os.path.join(W.FOLDER, "TO", "run", "clearance")          # git-ignored
TRAVELS = (-36, -24, -12, 0, 12, 24, 36)     # and the coil-over's two end stops, found per axle
DAMPER_EYE = 220.0            # Amortecedor.SLDPRT: eyes at part y 0 (shaft) and 220 (body)
DAMPER_SPLIT = 95.0           # below: moves with the shaft eye


def cloud(stl: str, h: float, box=None) -> np.ndarray:
    """Points on an STL's surface, at most ``h`` apart (mm), inside ``box`` = (lo, hi)."""
    raw = open(stl, "rb").read()
    n = int.from_bytes(raw[80:84], "little")
    a = np.frombuffer(raw[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n)["v"].astype(float)
    if np.ptp(a) < 50:                                       # metres
        a = a * 1000
    lo, hi = box or (a.min((0, 1)) - 1, a.max((0, 1)) + 1)
    a = a[np.all(a.max(1) > lo, 1) & np.all(a.min(1) < hi, 1)]
    out = []
    for t in a:
        k = max(1, math.ceil(max(np.linalg.norm(t[i] - t[i - 1]) for i in range(3)) / h))
        i, j = np.meshgrid(range(k + 1), range(k + 1))
        m = i + j <= k
        q = t[0] + (i[m] / k)[:, None] * (t[1] - t[0]) + (j[m] / k)[:, None] * (t[2] - t[0])
        out.append(q[np.all(q > lo, 1) & np.all(q < hi, 1)])
    p = np.vstack(out)
    return p[np.unique((p / (h / 2)).round().astype(int), axis=0, return_index=True)[1]]


def layout(e: dict, z_ch) -> RockerLayout:
    iso = {k: tuple(np.asarray(x35geo.ch_to_iso(v), float)) for k, v in e.items()}
    ax = np.asarray(x35geo.ch_to_iso(e["rocker_pivot"] + z_ch), float) - np.asarray(iso["rocker_pivot"])
    return RockerLayout(mount_body="uca", rocker_axis=tuple(ax), **iso)


def poses(corner, e: dict, travels):
    """Per travel: the state, the rocker's rows/origin and the points of its eyes (chassis frame)."""
    u = W.unit
    o = e["rocker_pivot"]
    z0 = u(np.cross(e["rocker_rod"] - o, e["rocker_damper"] - o))
    sw = rocker_sweep(corner, layout(e, z0), travels)
    out = []
    for s in sw.states:
        r, d, m = (np.asarray(x35geo.iso_to_ch(v), float) for v in (s.rocker_rod, s.rocker_damper, s.rod_mount))
        x = u(r - o)
        z = u(np.cross(x, d - o))
        out.append((s, np.array([x, np.cross(z, x), z]), r, d, m))
    return sw, out


def stops(corner, e: dict) -> tuple[float, float]:
    """Wheel travel (mm) at the coil-over's full extension (wheel hanging) and fully compressed
    on its bump rubber."""
    import rocker_plate_study as RP
    from scipy.optimize import brentq
    d = RP.project_with_steering().damper
    lay = layout(e, W.unit(np.cross(e["rocker_rod"] - e["rocker_pivot"], e["rocker_damper"] - e["rocker_pivot"])))

    def f(z):
        return float(rocker_sweep(corner, lay, [z]).damper_length_mm[0])
    ext, short = d.eye_to_eye_extended_mm, d.eye_to_eye_extended_mm - d.stroke_mm + d.bump_rubber_mm
    return brentq(lambda z: f(z) - ext, -20, -75, xtol=0.2), brentq(lambda z: f(z) - short, 20, 70, xtol=0.2)


def check(axle: str) -> dict:
    """Smallest gap (mm) and the travel where it happens, for each pair."""
    import rocker_plate_study as RP
    e = W.eyes(axle)
    o, end = e["rocker_pivot"], e["damper_chassis"]
    pts = np.array([o, e["rocker_rod"], e["rocker_damper"], end])
    frame = cKDTree(cloud(os.path.join(STL, "chassi.STL"), 1.5, (pts.min(0) - 70, pts.max(0) + 70)))
    D = cloud(os.path.join(STL, "amortecedor.STL"), 3.0)
    rack = None
    if axle == "front":
        with open(os.path.join(W.FOLDER, "DIRECAO", "steering.json"), encoding="utf-8") as f:
            st = json.load(f)
        rack = cKDTree(cloud(os.path.join(STL, "cremalheira.STL"), 2.0) @ np.array(st["rack_rows"], float).reshape(3, 3) + np.array(st["rack_centre"]))
    lo = D[:, 1] < DAMPER_SPLIT
    poly = W.polyline(W.outline(axle), 24)
    h0, h1, r = W.GAP / 2, W.GAP / 2 + W.T_PLATE, W.HUB_OD[axle] / 2
    th = np.linspace(0, 2 * math.pi, 72)
    plates = np.vstack([np.c_[poly, np.full(len(poly), s * k)] for s in (-1, 1) for k in np.linspace(h0, h1, 4)])
    hub = np.vstack([np.c_[r * np.cos(th), r * np.sin(th), 0 * th + k] for k in np.linspace(-W.HUB_LEN / 2, W.HUB_LEN / 2, 27)])
    geo = G.resolve(RP.project_with_steering())
    corner = geo.corner("FL" if axle == "front" else "RL")
    lo_z, hi_z = (round(v, 1) for v in stops(corner, e))
    travels = sorted({*TRAVELS, lo_z, hi_z})
    _, ps = poses(corner, e, travels)
    out = {"stops_mm": (lo_z, hi_z)}

    def note(k, v, z):
        if k not in out or v < out[k][0]:
            out[k] = (round(float(v), 1), z)
    for z, (_, R, rr, d, m) in zip(travels, ps):
        y = W.unit(end - d)
        q = W.unit(R[2] - (R[2] @ y) * y)
        T = np.array([np.cross(y, q), y, q])
        co = np.vstack([D[lo] @ T + d, (D[~lo] - [0, DAMPER_EYE, 0]) @ T + end])
        rod = np.vstack([m + t * (rr - m) + 8 * np.array([0, np.cos(a), np.sin(a)]) for t in np.linspace(0.15, 1, 40) for a in np.linspace(0, 6, 8)])
        for k, v in (("plates to frame", plates @ R + o), ("hub to frame", hub @ R + o), ("coil-over to frame", co), ("rod to frame", rod)):
            note(k, frame.query(v)[0].min(), z)
        if rack is not None:
            note("coil-over to steering rack", rack.query(co)[0].min(), z)
        c = (co - o) @ R.T
        s = c[(np.abs(c[:, 2]) > h0 - 0.1) & (np.abs(c[:, 2]) < h1 + 0.1), :2]
        s = s[np.linalg.norm(s, axis=1) < 200]
        g = np.linalg.norm(s[:, None] - poly[None], axis=2).min(1)
        note("coil-over to its rocker's plates", np.where([W.inside(p, poly) for p in s], -g, g).min(), z)
        s = c[np.abs(c[:, 2]) < W.HUB_LEN / 2]
        note("coil-over to its rocker's hub", np.linalg.norm(s[:, :2], axis=1).min() - r, z)
    return out


if __name__ == "__main__":
    os.makedirs(STL, exist_ok=True)
    for ax in sys.argv[1:] or ("front", "rear"):
        res = check(ax)
        with open(os.path.join(STL, f"{ax}.json"), "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1)
        print(ax, res)
