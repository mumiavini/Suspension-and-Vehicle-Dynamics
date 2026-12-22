r"""
The uprights as fabricated parts: the shape the topology optimisation drew, redrawn as plates and
turned pieces that can be laser cut, folded and TIG welded. This module is the definition only
(no SolidWorks): every plate's outline, in mm, for the left corners. ``build_upright.py`` draws it,
``check_upright.py`` solves it.

Upright frame (the part's own axes; the bearing axis is the part's X axis, so it can be machined
from it): s = outboard along the spindle, f = rearward, v = up; the origin is the wheel centre.
The right upright is the left one with f -> -f, which keeps the part's axes right-handed.

Every size here is a design choice (design_intent), checked by ``check_upright.py``; the joint
centres, the bearing seat and the caliper bolts come from ``TO\design_space.json``.
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FOLDER = os.path.dirname(HERE)
DS = json.load(open(os.path.join(FOLDER, "TO", "design_space.json"), encoding="utf-8"))


class Frame:
    """Chassis frame <-> upright frame (s, f, v) of a left corner."""

    def __init__(self, cid: str):
        c = DS["corners"][cid]
        self.W = np.array(c["wheel_centre"], float)
        o = np.array(c["outboard"], float)
        o /= np.linalg.norm(o)
        y = np.array([0.0, 1.0, 0.0])
        self.R = np.array([o, y, np.cross(o, y)])      # rows: s, f, v in chassis axes

    def to_local(self, p):
        return (np.asarray(p, float) - self.W) @ self.R.T

    def vec(self, d):
        return np.asarray(d, float) @ self.R.T

    def to_chassis(self, p):
        return np.asarray(p, float) @ self.R + self.W


# ----------------------------------------------------------------------------- outline helpers
def rounded(pts):
    """Closed outline from (u, v, radius) corners -> list of ('L', p, q) / ('A', p, q, mid)."""
    n = len(pts)
    P = [np.array(p[:2], float) for p in pts]
    R = [p[2] if len(p) > 2 else 0.0 for p in pts]
    ends = []
    for i in range(n):
        a, b, c = P[i - 1], P[i], P[(i + 1) % n]
        u, w = (a - b) / np.linalg.norm(a - b), (c - b) / np.linalg.norm(c - b)
        ang = math.acos(max(-1.0, min(1.0, float(u @ w))))
        if R[i] <= 0 or ang > math.pi - 1e-3:
            ends.append((b, b, None))
            continue
        d = R[i] / math.tan(ang / 2)
        if d > min(np.linalg.norm(a - b), np.linalg.norm(c - b)) + 1e-9:
            raise ValueError(f"corner {i} {pts[i]}: radius {R[i]} does not fit (needs {d:.1f} mm)")
        bis = (u + w) / np.linalg.norm(u + w)
        o = b + bis * R[i] / math.sin(ang / 2)
        ends.append((b + d * u, b + d * w, o - bis * R[i]))
    out = []
    for i in range(n):
        p, q, m = ends[i]
        if m is not None:
            out.append(("A", tuple(p), tuple(q), tuple(m)))
        nx = ends[(i + 1) % n][0]
        if np.linalg.norm(nx - q) < -1e-9 or np.linalg.norm(nx - q) > 1e-6:
            out.append(("L", tuple(q), tuple(nx)))
    return out


def circle(c, r):
    return [("C", tuple(map(float, c)), float(r))]


def offset(path, dist):
    """An open polyline moved ``dist`` to its left, corners mitred."""
    P = [np.array(p, float) for p in path]
    d = [(q - p) / np.linalg.norm(q - p) for p, q in zip(P, P[1:])]
    n = [np.array([-x[1], x[0]]) for x in d]
    out = [P[0] + dist * n[0]]
    for i in range(1, len(P) - 1):
        m = n[i - 1] + n[i]
        m /= np.linalg.norm(m)
        out.append(P[i] + dist * m / float(m @ n[i]))
    out.append(P[-1] + dist * n[-1])
    return [tuple(map(float, p)) for p in out]


BEND_R = 4.0                                                    # inside bend radius, mm


def strip(path, t, r_in=BEND_R):
    """A folded sheet's section: ``path`` is its mid line, t its thickness, r_in the inside bend
    radius. Closed outline with round bends."""
    P = [np.array(p, float) for p in path]
    d = [(q - p) / np.linalg.norm(q - p) for p, q in zip(P, P[1:])]
    nrm = [np.array([-x[1], x[0]]) for x in d]
    sides = []
    for sg in (1, -1):
        row = [(*(P[0] + sg * t / 2 * nrm[0]), 0.0)]
        for i in range(1, len(P) - 1):
            m = nrm[i - 1] + nrm[i]
            m /= m @ nrm[i]
            turn = d[i - 1][0] * d[i][1] - d[i - 1][1] * d[i][0]     # > 0: left turn
            inner = (turn > 0) == (sg > 0)
            row.append((*(P[i] + sg * t / 2 * m), r_in if inner else r_in + t))
        row.append((*(P[-1] + sg * t / 2 * nrm[-1]), 0.0))
        sides.append(row)
    return rounded(sides[0] + sides[1][::-1])


def tab(c, r, p, q, back=None, flare=None):
    """An ear: the convex outline round a circle of radius r about c and the edge p - q, less the
    edge itself; ``back`` = (coordinate index, value): the plate runs on, square, from p - q to
    this value of that coordinate. ``flare`` = (radius, degrees): on q's side the plate first widens
    along this arc, so it meets the plate it is welded to at an angle, not square."""
    from scipy.spatial import ConvexHull
    c, p, q = (np.array(x, float) for x in (c, p, q))
    th = np.linspace(0, 2 * math.pi, 1440, endpoint=False)
    pts = np.vstack([p, q, c + r * np.stack([np.cos(th), np.sin(th)], 1)])
    h = list(ConvexHull(pts).vertices)
    if 0 not in h or 1 not in h:
        raise ValueError("tab: a root corner lies inside the ear's outline")
    h = h[h.index(0):] + h[:h.index(0)]                         # from p, round
    k = h.index(1)
    ways = [h[:k + 1], [h[0], *h[k:][::-1]]]                    # both ways round from p to q
    if back is None:
        h = max(ways, key=len)
    else:                                                       # the one away from the plate's root
        h = max(ways, key=lambda w: abs(pts[w[len(w) // 2]][back[0]] - back[1]) if len(w) > 2 else -1.0)

    def exact(p0, near):
        v = c - p0
        L = np.linalg.norm(v)
        al = math.asin(r / L)
        ts = [p0 + np.array([math.cos(k) * v[0] - math.sin(k) * v[1], math.sin(k) * v[0] + math.cos(k) * v[1]])
              / L * math.sqrt(L * L - r * r) for k in (al, -al)]
        return min(ts, key=lambda t: np.linalg.norm(t - near))
    a, b, mid = exact(p, pts[h[1]]), exact(q, pts[h[-2]]), pts[h[len(h) // 2]]
    root = [("L", tuple(q), tuple(p))]
    if back is not None:
        p1, q1 = p.copy(), q.copy()
        p1[back[0]] = q1[back[0]] = back[1]
        first = []
        if flare is not None:
            R, th = flare[0], math.radians(flare[1])
            k = back[0]
            on, side = np.zeros(2), np.zeros(2)
            on[k] = np.sign(back[1] - q[k])                      # toward the root
            side[1 - k] = np.sign(q[1 - k] - p[1 - k])           # away from p
            arc = [q + R * math.sin(t) * on + R * (1 - math.cos(t)) * side for t in (th / 2, th)]
            first = [("A", tuple(q), tuple(arc[1]), tuple(arc[0]))]
            q1 = arc[1].copy()
            q1[k] = back[1]
        root = [*first, ("L", first[0][2] if first else tuple(q), tuple(q1)), ("L", tuple(q1), tuple(p1)),
                ("L", tuple(p1), tuple(p))]
    return [*root, ("L", tuple(p), tuple(a)), ("A", tuple(a), tuple(b), tuple(mid)), ("L", tuple(b), tuple(q))]


# ----------------------------------------------------------------------------- the two uprights
T_WEB = 3.0
T_FLG = 3.0
T_EAR = 6.0


def gap(front, rear, v0, v1):
    """The space between the side plates from v0 to v1, (f, v): their inner faces, bends included,
    so a plate cut to it lies on them exactly. ``front``/``rear``: outer faces, top to bottom."""
    rows = []
    for face, sg in ((front, 1.0), (rear, -1.0)):               # top to bottom: left is +f
        P = [np.array(p, float) for p in face]                  # run both ends on past the plate
        P[0] = P[0] + 30 * (P[0] - P[1]) / np.linalg.norm(P[0] - P[1])
        P[-1] = P[-1] + 30 * (P[-1] - P[-2]) / np.linalg.norm(P[-1] - P[-2])
        inner = offset(P, sg * T_WEB)
        ends = [(web_f(inner, v), v, 0.0) for v in (v1, v0)]
        rows.append([ends[0], *[(f, v, BEND_R) for f, v in inner[1:-1] if v0 + 2 < v < v1 - 2], ends[1]])
    return rounded(rows[0] + rows[1][::-1])


def web_f(faces, v, t=0.0):
    """f of a web's outer-face polyline [(f, v), ...] at height v."""
    pts = sorted(faces, key=lambda p: p[1])
    return float(np.interp(v, [p[1] for p in pts], [p[0] for p in pts]))


def definition(cid: str) -> dict:
    """The left corner's pieces. Plate = (name, axis the sketch is normal to, centre along that
    axis, thickness/depth, outline, holes). Outline coordinates: axis 's' -> (f, v),
    'f' -> (s, v), 'v' -> (s, f)."""
    fr = Frame(cid)
    c = DS["corners"][cid]
    L = fr.to_local
    j = {k: L(v["centre"]) for k, v in c["joints"].items()}
    bg = c["bearing"]
    # rounded: a face 0.3 um off its neighbour leaves a film of metal across a hole
    sa, sb, s_in, s_out = (round(float(L(bg[k])[0]), 2) for k in ("a", "b", "inner_face", "outer_face"))
    lug = [(L(l["a"]) + L(l["b"])) / 2 for l in c["brake"]["lugs"]]
    lug_s = sorted(round(float(L(c["brake"]["lugs"][0][k])[0]), 2) for k in "ab")
    d = {"cid": cid, "frame": fr, "joints": j,
         "ring": {"s": (sa, sb), "r": bg["ring_r"], "bore": bg["bore_r"], "seat": (s_in, s_out),
                  "shoulder": bg["shoulder_r"]},
         "lugs": [(float(p[1]), float(p[2])) for p in lug], "lug_s": lug_s}
    lb, lk = j["LBJ"], j["LINK"]
    if cid == "FL":
        front = [(-3.0, 121.0), (-43.0, 38.0), (-43.0, -38.0), (-29.0, -125.0)]     # outer faces
        rear = [(23.0, 121.0), (43.0, 38.0), (43.0, -38.0), (9.0, -125.0)]
        web_out = [(-58, 121, 4), (-8, 37, 10), (-8, -40, 10), (-4, -90, 10), (-4, -125, 0), (-34, -125, 0),
                   (-34, -112, 5), (-41, -98, 5), (-60, -50, 8), (-60, 46, 8), (-89, 107, 3),
                   (-83, 119, 0), (-80, 121, 0)]
        win_up = [(-75, 97, 5), (-60, 97, 5), (-32, 52, 5), (-53, 52, 5)]
        win_lo = [(-43, -60, 7), (-22, -60, 7), (-22, -84, 7), (-35, -84, 5)]
        windows = {"front": [win_up], "rear": [win_up, win_lo]}
        flanges = {
            "outer_top": [(-60.5, 117), (-9, 30)],
            "inner_top": [(-85, 106), (-57, 47), (-57 + 6, 38.5), (-30.5, 38.5)],
            "outer_bot": [(-11, -30), (-7, -90), (-7, -125)],
            "inner_bot": [(-30.5, -38.5), (-51, -38.5), (-57, -47), (-38, -95), (-37, -100)],
        }
        # its two long edges run on as near tangents to the housing: ending on it square, they
        # were the braking case's hot spots
        lug_plate = [(-40, 22, 0), (6, 73, 9), (27, 73, 9), (45, 37, 8), (48, 23, 4), (57, 22, 6), (57, -2, 9), (30, -38, 0)]
        lug_win = None
        # tie-rod arm: two ears through slots in the front web, and a back plate between them. The ears
        # flare from 20 to 28 mm where they meet the side plate: ending square they left a hot spot
        arm = {"web": "front", "base": ((-10, -66), (-30, -54)), "flare": (22, 50), "back": (1, -29), "back_s": -12.5,
               "back_f": (lk[1] - 8, -34)}
        ubj, ring_plates = "stud", []
        flange_windows = {"outer_top": [(-24, 58, 7), (24, 58, 7), (15, 98, 7), (2, 98, 6)],
                          "outer_bot": [(-23, -60, 7), (18, -60, 7), (8, -88, 7), (-18, -88, 7)]}
    else:
        front = [(-11.5, 119.0), (-48.5, 38.0), (-48.5, -38.0), (-18.0, -125.0)]
        rear = [(16.5, 119.0), (48.5, 38.0), (48.5, -38.0), (20.0, -125.0)]
        # below the housing both side plates share an outline; beside it the rear one gives way to the caliper
        low = [(-4, -94, 10), (-4, -125, 0), (-33, -125, 0), (-33, -112, 5), (-41, -98, 5), (-62, -53, 8),
               (-65, 50, 25), (-88, 107, 4), (-88, 119, 0)]
        web_out = {"front": [(-56, 119, 4), (-5, 48.5, 10), (9, 43.5, 4), (9, -53, 6), *low],
                   "rear": [(-56, 119, 4), (-5, 37, 10), (-5, -16, 0), (9, -25, 4), (9, -53, 6), *low[:5],
                            (-72, -78, 8), (-72, -38, 12), *low[6:]]}   # wider where the toe-link ears end on it
        win_up = [(-71, 95, 5), (-59, 95, 5), (-35, 58, 5), (-50, 58, 5)]
        win_lo = [(-44, -60, 7), (-22, -60, 7), (-22, -84, 7), (-35, -84, 5)]
        windows = {"front": [win_up, win_lo], "rear": [win_up]}
        flanges = {
            "outer_top": [(-58.5, 119), (-10.4, 34.5)],
            "inner_top": [(-85, 107), (-59, 55), (-52, 49), (-28, 49)],
            "outer_bot": [(6, -48.2), (-7, -90), (-7, -125)],
            "inner_bot": [(-28, -49), (-52, -49), (-59, -56), (-38, -96), (-37, -100)],
        }
        lug_plate = [(8, 40, 0), (27, 71, 9), (45, 71, 9), (52.5, 44, 15), (58, 22, 8), (80, 12, 8), (80, -7, 9), (40, -14, 0)]
        lug_win = None
        arm = {"web": "rear", "base": ((-60, 41), (-34, 41)), "back": (1, 12), "back_s": -57.0, "back_f": (41, lk[1] + 8)}
        ubj = "clevis"
        flange_windows = {"outer_top": [(-25, 62, 7), (25, 62, 7), (10, 100, 6), (-6, 100, 6)],
                          "outer_bot": [(-24, -62, 7), (24, -62, 7), (14, -88, 7), (-13, -88, 7)]}
        # the CV joint keeps the side plates 45.5 mm off the axis, where they only graze the round
        # housing: a ring plate at each end of it fills the four corners
        ring_plates = [{"s": -26.2, "t": 4.0, "v": (-50.5, 50.5)},
                       {"s": 6.0, "t": 3.0, "v": (-50.5, 41.5), "clear": (-5, -26)}]
        d["ring"]["r"] = 47.0         # 1 mm more wall than the optimisation's ring: a wider weld to the side plates
    d.update(webs={"front": front, "rear": rear},
             web_out=web_out if isinstance(web_out, dict) else {"front": web_out, "rear": web_out}, windows=windows, flanges=flanges,
             lug_plate=lug_plate, lug_win=lug_win, arm=arm, ubj=ubj, ring_plates=ring_plates, flange_windows=flange_windows)
    # wishbone's lower ears: the upper one between the webs, the lower one under them
    d["lbj_ears"] = {
        "upper": {"v": lb[2] + 12.0, "base": (-40.0, -8.0)},
        "lower": {"v": lb[2] - 12.0, "base": (-34.0, -4.0)}}
    d["link_ears_v"] = (lk[2] + 12.0, lk[2] - 12.0)
    return d
