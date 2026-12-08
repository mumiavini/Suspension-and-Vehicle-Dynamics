"""Static tilt table: wheel loads, first wheel lift and the tip angle.

The car stands on a table tilted by θ about an axis parallel to its X axis;
gravity has a component ``W·cos θ`` normal to the table and ``W·sin θ`` along
it, toward the downhill side. Quasi-static: nothing moves but the suspension.

Tip angle (the car rotates about the line through its two downhill contact
patches)::

    tan θ_tip = (y_line(x_cg) − Δy(θ)) / (h_cg + Δh(θ))

``y_line(x_cg)`` is the downhill tipping line's lateral distance from the CG
at the CG station (between the front and rear half-tracks), ``Δy`` the CG's
shift toward that line and ``Δh`` its rise. Rigid car: Δy = Δh = 0.

Body roll φ and heave: the sprung body rolls about a body-fixed roll axis
(through the static roll centres; their migration relative to the body is
neglected) and heaves on its springs. ``(heave F, heave R, φ)`` is the minimum
of the small-angle potential: the four corner springs (wheel rate ``k·MR²`` at
``±T/2``), the total roll stiffness ``K`` (springs + anti-roll bars) and the
sprung weight's ``cos θ`` / ``sin θ`` components. ``K`` is the stiffness the
roll gradient implies on level ground, with the pendulum term,
``K = W_s·d·(1/g + 1)`` (``g`` in rad per g; the roll budget's definition), so
the gradient stays the designer's input. Free (no corner at its droop limit):

* heave ``e = sag·(1 − cos θ)`` per axle -- the load normal to the table drops
  to ``cos θ`` and the springs extend; ``sag`` = sprung corner load / wheel
  rate. The lateral load transfer does not change it (one side gains what the
  other loses; a symmetric anti-roll bar carries no heave load);
* roll ``φ = sin θ / (1/g + 1 − cos θ)`` ≈ ``gradient·sin θ``.

Droop limit: the uphill corner droops ``e + φ·T/2``; it cannot go past its
limit ``D`` (the damper's full extension, or a droop limiter set shorter,
``TiltInputs.droop_limit_mm``). A held axle has ``e = D − φ·T/2``, and the roll
then follows from ``φ·(K − W_s·d·cos θ + Σ 2k·(T/2)²) = W_s·d·sin θ +
Σ 2k·(T/2)·(D − e_free)``: holding a corner stiffens the roll as well as
stopping the rise. Active set over the four held/free combinations.
Cross-checked against an independent energy minimisation to 0.002°.

The body's heave at the sprung CG station lifts the whole-car CG by
``(W_s/W)·e``; body roll moves the sprung CG ``d·φ`` downhill, so
``Δy = (W_s/W)·d·φ``. Linear springs at the ride-height rate. Not modelled:
the tyres' radial unloading, jacking from the roll centres (both lift the CG
a little more) and the tyres' lateral deflection (no tyre data) --
``cg_rise_mm`` (carried by the body and its roll axis) and
``lateral_shift_mm`` are extra inputs to show their effect.

Wheel loads (normal to the table) use the maneuver page's per-axle
decomposition (Milliken RCVD Ch.18): geometric (roll centre, risen with the
body), elastic (roll stiffness share, with the pendulum term) and unsprung,
with the lateral load ``sin θ`` and the normal load ``cos θ``. Their sum about
the tipping line agrees with the tip angle. With a corner held, the per-axle
split ignores the limiter's force. One uphill wheel lifting is not the tip:
on three wheels the chassis still stands until the tip angle.

Nothing here judges the result: it reports angles, loads and margins.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache

from scipy.optimize import brentq

from vdcore.analysis.rocker import RockerSolveError, rocker_sweep

from . import mass
from .geometry import CarGeometry
from .kpis import GRAVITY
from .project import RockerSpec

CORNER_SIDE = {"FL": ("front", +1), "FR": ("front", -1), "RL": ("rear", +1), "RR": ("rear", -1)}


AXLES = ("front", "rear")
AXLE_CORNER = {"front": "FL", "rear": "RL"}
LB_IN_TO_N_MM = 0.17512683


@dataclass(frozen=True)
class SpringSag:
    """How far each axle's body sits down on its springs at ride (level ground).

    ``sag_mm`` = sprung corner load / ride-height wheel rate: the heave the body
    would make if the springs were fully unloaded. ``topout_mm`` is the wheel
    droop from ride to the damper's full extension (linear in the ride motion
    ratio). Empty dicts and an ``error`` when a rate cannot be had.
    """

    sag_mm: dict[str, float] = field(default_factory=dict)
    wheel_rate_n_mm: dict[str, float] = field(default_factory=dict)
    motion_ratio: dict[str, float] = field(default_factory=dict)
    spring_lb_in: dict[str, float] = field(default_factory=dict)
    topout_mm: dict[str, float] = field(default_factory=dict)
    error: str = ""

    @property
    def ok(self) -> bool:
        return not self.error and set(self.sag_mm) == set(AXLES)


_RIDE_CACHE: dict[tuple, tuple[float, float]] = {}


def _ride_linkage(geo: CarGeometry, axle: str, spec: RockerSpec) -> tuple[float, float]:
    """(motion ratio, damper length) at ride on the axle's LEFT corner; cached.

    The linkage only depends on the corner's points, its alignment and the
    rocker, so the what-if engine's many re-solves of one car reuse it.
    """
    from .suspension import layout_for       # suspension imports kpis, which imports us lazily

    cid = AXLE_CORNER[axle]
    key = (cid, tuple(sorted(geo.points[cid].items())), geo.axles[axle], spec)
    hit = _RIDE_CACHE.get(key)
    if hit is not None:
        return hit
    sw = rocker_sweep(geo.corner(cid), layout_for(spec, cid), [0.0])
    out = (float(sw.motion_ratio[0]), float(sw.damper_length_mm[0]))
    if len(_RIDE_CACHE) > 256:
        _RIDE_CACHE.clear()
    _RIDE_CACHE[key] = out
    return out


def spring_sag(geo: CarGeometry) -> SpringSag:
    """Static sprung sag per axle from the fitted springs and the rocker at ride."""
    veh = geo.vehicle_data
    L = geo.wheelbase_mm
    a = veh.cg_from_front_axle_mm * L / veh.wheelbase_mm
    try:
        sm = mass.sprung_mass(veh.total_mass_kg, veh.unsprung_mass_kg, veh.cg_height_mm, a, L,
                              geo.axles["front"].loaded_radius_mm,
                              geo.axles["rear"].loaded_radius_mm)
    except ValueError as exc:
        return SpringSag(error=str(exc))
    out = SpringSag()
    for axle in AXLES:
        spec = geo.rockers.get(axle)
        if spec is None or not spec.enabled:
            return SpringSag(error=f"no rocker on the {axle} axle, so no wheel rate")
        lb = geo.springs.front_lb_in if axle == "front" else geo.springs.rear_lb_in
        try:
            mr, l_ride = _ride_linkage(geo, axle, spec)
        except (RockerSolveError, ValueError, RuntimeError) as exc:
            return SpringSag(error=f"{axle} rocker: {exc}")
        kw = lb * LB_IN_TO_N_MM * mr * mr
        if not (lb > 0 and math.isfinite(kw) and kw > 0):
            return SpringSag(error=f"{axle} wheel rate is {kw:g} N/mm ({lb:g} lb/in, MR {mr:g})")
        share = sm.front_share if axle == "front" else 1.0 - sm.front_share
        fz_s = sm.mass_kg * share / 2.0 * GRAVITY
        out.sag_mm[axle] = fz_s / kw
        out.wheel_rate_n_mm[axle] = kw
        out.motion_ratio[axle] = mr
        out.spring_lb_in[axle] = lb
        out.topout_mm[axle] = (geo.damper.eye_to_eye_extended_mm - l_ride) / mr \
            if mr > 0 else math.inf
    return out


@dataclass(frozen=True)
class TiltInputs:
    angle_deg: float = 60.0
    roll_gradient_deg_per_g: float = 1.0      # design_intent
    roll_stiffness_front_share: float = 0.50  # design_intent
    springs: SpringSag | None = None          # spring rise; None = rigid body in heave
    # wheel droop from ride at which each uphill corner stops (front, rear), e.g. a droop
    # limiter; None = the damper's full extension only. Needs ``springs``.
    droop_limit_mm: tuple[float, float] | None = None
    cg_rise_mm: float = 0.0                   # extra whole-car CG rise (tyres, jacking, ...)
    lateral_shift_mm: float = 0.0             # tyre lateral deflection etc., not modelled
    cg_height_mm: float | None = None         # override the vehicle data's (sensitivity)


@dataclass
class TiltResult:
    inputs: TiltInputs
    wheel_fz_N: dict[str, float]              # normal to the table, downhill = RIGHT side
    roll_deg: float
    cg_shift_mm: float                        # Δy toward the downhill line
    tip_line_mm: float                        # y_line at the CG station
    cg_height_mm: float                       # h_cg + rise, at the table angle
    tip_angle_deg: float                      # with the compliance terms
    tip_angle_rigid_deg: float
    first_lift: tuple[str, float] | None      # (corner, angle) of the first uphill wheel lift
    max_cg_height_mm: float                   # h at which the car tips exactly at angle_deg
    rc_mm: dict[str, float]
    roll_arm_mm: float                        # d
    sprung_fraction: float                    # W_s / W
    spring_rise_mm: float = 0.0               # whole-car CG rise from the springs, at the angle
    heave_mm: dict[str, float] = field(default_factory=dict)       # body heave per axle
    uphill_droop_mm: dict[str, float] = field(default_factory=dict)  # heave + roll, uphill
    droop_limit_mm: dict[str, float] = field(default_factory=dict)   # the limit used
    topped_out: dict[str, bool] = field(default_factory=dict)        # uphill corner held
    notes: list[str] = field(default_factory=list)

    @property
    def margin_deg(self) -> float:
        return self.tip_angle_deg - self.inputs.angle_deg


def tilt_table(geo: CarGeometry, rc_static: dict[str, float], inp: TiltInputs) -> TiltResult:
    """The car on the table, downhill on its RIGHT (ISO: −Y). Symmetric car: either side."""
    veh = geo.vehicle_data
    L = geo.wheelbase_mm
    a = veh.cg_from_front_axle_mm * L / veh.wheelbase_mm
    h = veh.cg_height_mm if inp.cg_height_mm is None else inp.cg_height_mm
    if not h > 0:
        raise ValueError(f"CG height must be > 0 mm, got {h:g}")
    sp = inp.springs
    if sp is not None and not sp.ok:
        raise ValueError(f"spring rise unavailable: {sp.error or 'incomplete'}")
    if inp.droop_limit_mm is not None and sp is None:
        raise ValueError("a droop limit needs the spring rise (TiltInputs.springs)")
    axles = ("front", "rear")
    limit = {ax: math.inf for ax in axles}
    if sp is not None:
        for i, ax in enumerate(axles):
            user = math.inf if inp.droop_limit_mm is None else float(inp.droop_limit_mm[i])
            if not user >= 0.0:
                raise ValueError(f"{ax} droop limit must be ≥ 0 mm, got {user:g}")
            limit[ax] = min(sp.topout_mm[ax], user)
    t = {ax: geo.track_mm(ax) for ax in axles}
    half = {ax: t[ax] / 2.0 for ax in axles}
    grad = inp.roll_gradient_deg_per_g
    if grad < 0:
        raise ValueError(f"roll gradient must be ≥ 0 deg/g, got {grad:g}")

    h_u = {ax: geo.axles[ax].loaded_radius_mm for ax in axles}
    sm = mass.sprung_mass(veh.total_mass_kg, veh.unsprung_mass_kg, h, a, L,
                          h_u["front"], h_u["rear"])
    m_frac = sm.mass_kg / veh.total_mass_kg              # W_s / W
    # the extra whole-car rise (an input) is carried by the body: it rises cg_rise·W/W_s
    extra_body = inp.cg_rise_mm / m_frac
    f_cg = sm.cg_from_front_axle_mm / L                  # sprung CG station, 0 = front axle
    W = veh.total_mass_kg * GRAVITY
    W_s = sm.mass_kg * GRAVITY
    m_u = {"front": sm.unsprung_front_kg, "rear": sm.unsprung_rear_kg}
    rc = dict(rc_static)
    if not all(math.isfinite(v) for v in rc.values()):
        raise ValueError("static roll centre heights are not finite")
    h_axis = rc["front"] + (rc["rear"] - rc["front"]) * f_cg
    # sprung CG over the roll axis; the axis is taken as body-fixed, so neither the
    # springs' heave nor the extra rise changes d (the RC's own migration relative to
    # the body is small: validated to ~0.01°)
    d = sm.cg_height_mm - h_axis
    # total roll stiffness the gradient implies on level ground, with the pendulum term:
    # K = W_s·d·(1/g + 1), g in rad per g of lateral load (the roll budget's definition)
    g_rad = math.radians(grad)
    K = W_s * d * (1.0 / g_rad + 1.0) if g_rad > 0 else math.inf

    @lru_cache(maxsize=4096)
    def state(theta: float) -> tuple[float, float, float, bool, bool]:
        """(heave F, heave R, roll φ [rad], front held, rear held) at the table angle.

        Minimum of the (small-angle) potential: corner springs ``k`` at ``±T/2``, the
        roll stiffness ``K`` (springs + ARB), the sprung weight's cos θ / sin θ
        components, each uphill corner's droop ``z + φ·T/2 ≤ D`` (active set).
        Free axle: ``z = sag·(1 − cos θ)``; free roll: ``φ = s / (1/g + 1 − c)``.
        Held axles: ``z = D − φ·T/2`` and
        ``φ·(K − W_s·d·c + Σ 2k·h²) = W_s·d·s + Σ 2k·h·(D − z_free)``.
        """
        s, c = math.sin(theta), math.cos(theta)
        z_free = {ax: (sp.sag_mm[ax] * (1.0 - c) if sp is not None else 0.0) for ax in axles}
        k = {ax: (sp.wheel_rate_n_mm[ax] if sp is not None else math.inf) for ax in axles}
        best: tuple[float, tuple[float, float, float, bool, bool]] | None = None
        faces = [()] if sp is None else [(), ("front",), ("rear",), ("front", "rear")]
        for held in faces:
            if math.isinf(K):
                ph = 0.0
            elif not held:
                ph = s / (1.0 / g_rad + 1.0 - c) if g_rad > 0 else 0.0
            else:
                den = K - W_s * d * c + sum(2.0 * k[j] * half[j] ** 2 for j in held)
                if not den > 0:
                    raise ValueError(f"no stable roll with {', '.join(held)} held "
                                     f"(d = {d:.1f} mm)")
                ph = (W_s * d * s + sum(2.0 * k[j] * half[j] * (limit[j] - z_free[j])
                                        for j in held)) / den
            z = {ax: (limit[ax] - half[ax] * ph if ax in held else z_free[ax]) for ax in axles}
            if any(z[ax] + half[ax] * ph > limit[ax] + 1e-9 for ax in axles):
                continue                                  # infeasible face
            if sp is None:
                v = 0.0
            else:
                v = sum(k[ax] * (z[ax] ** 2 - 2.0 * z_free[ax] * z[ax]) for ax in axles)
                if not math.isinf(K):
                    v += 0.5 * (K - W_s * d * c) * ph * ph - W_s * d * s * ph
            cand = (z["front"], z["rear"], ph, "front" in held, "rear" in held)
            if best is None or v < best[0] - 1e-12:
                best = (v, cand)
        if best is None:                                  # cannot happen: limits ≥ 0
            raise ValueError("no feasible equilibrium on the table")
        return best[1]

    def heave(theta: float) -> dict[str, float]:
        zf, zr, *_ = state(theta)
        return {"front": zf, "rear": zr}

    def phi(theta: float) -> float:
        return state(theta)[2]

    def rise(theta: float) -> float:
        """Whole-car CG rise: the body's heave at its CG station, plus the extra input."""
        e = heave(theta)
        return m_frac * (e["front"] + (e["rear"] - e["front"]) * f_cg) + inp.cg_rise_mm

    def h_eff(theta: float) -> float:
        return h + rise(theta)

    share = {"front": inp.roll_stiffness_front_share,
             "rear": 1.0 - inp.roll_stiffness_front_share}
    mshare = {"front": sm.front_share, "rear": 1.0 - sm.front_share}

    def loads(theta: float) -> dict[str, float]:
        s, c = math.sin(theta), math.cos(theta)
        e = heave(theta)                   # the roll centres ride up with the body
        e = {ax: e[ax] + extra_body for ax in axles}
        out = {}
        static = {"front": W * c * (1.0 - a / L) / 2.0, "rear": W * c * (a / L) / 2.0}
        for cid, (ax, side) in CORNER_SIDE.items():
            dfz = (W_s * mshare[ax] * s * (rc[ax] + e[ax]) / t[ax]
                   + share[ax] * W_s * (s + c * phi(theta)) * d / t[ax]
                   + m_u[ax] * GRAVITY * s * h_u[ax] / t[ax])
            out[cid] = static[ax] + (dfz if side < 0 else -dfz)   # right side is downhill
        return out

    # tipping line through the downhill (right) patches, at the CG station
    pf, pr = geo.p("FR", "CONTACT_PATCH"), geo.p("RR", "CONTACT_PATCH")
    x_cg = -a
    f = (x_cg - pf[0]) / (pr[0] - pf[0])
    y_line = -(pf[1] + f * (pr[1] - pf[1]))          # distance from the centreline, mm

    def shift(theta: float) -> float:
        return m_frac * d * phi(theta) + inp.lateral_shift_mm

    def tip_residual(theta: float) -> float:
        return math.tan(theta) * h_eff(theta) - (y_line - shift(theta))

    lo, hi = math.radians(1e-3), math.radians(89.0)
    notes: list[str] = []
    try:
        tip = math.degrees(brentq(tip_residual, lo, hi, xtol=1e-12))
    except ValueError:
        tip = float("nan")
        notes.append("tip angle not bracketed in (0°, 89°)")
    rigid = math.degrees(math.atan2(y_line, h))

    first: tuple[str, float] | None = None
    for cid in ("FL", "RL"):                         # uphill wheels
        def fz(theta: float, cid: str = cid) -> float:
            return loads(theta)[cid]
        if fz(hi) < 0:
            ang = math.degrees(brentq(fz, lo, hi, xtol=1e-12))
            if first is None or ang < first[1]:
                first = (cid, ang)

    th = math.radians(inp.angle_deg)
    max_h = (y_line - shift(th)) / math.tan(th) - rise(th)
    if d <= 0:
        notes.append(f"roll axis at/above the sprung CG (d = {d:.1f} mm)")
    zf, zr, ph_th, held_f, held_r = state(th)
    e = {"front": zf, "rear": zr}
    held = {"front": held_f, "rear": held_r}
    # uphill wheel droop at the angle: body heave + roll (the body rolls φ toward downhill)
    droop = {ax: e[ax] + ph_th * half[ax] for ax in axles}
    spring_rise = rise(th) - inp.cg_rise_mm
    if sp is not None:
        for ax in axles:
            if held[ax]:
                what = ("droop limit" if limit[ax] < sp.topout_mm[ax]
                        else "damper's full extension")
                notes.append(
                    f"{ax} uphill wheel is at its {what} ({limit[ax]:.1f} mm from ride) at "
                    f"{inp.angle_deg:g}°: heave and roll are solved with it held (heave "
                    f"{e[ax]:+.1f} mm); the wheel loads still use the free load split")
        k_springs = sum(sp.wheel_rate_n_mm[ax] * t[ax] ** 2 / 2.0 for ax in axles)
        if k_springs > K:
            notes.append(
                f"the springs alone give {k_springs * math.pi / 180e3:.0f} N·m/° of roll "
                f"stiffness, more than the roll gradient's {K * math.pi / 180e3:.0f}: the "
                "gradient input is softer than the springs allow")
    return TiltResult(inp, loads(th), math.degrees(ph_th), shift(th), y_line, h_eff(th), tip,
                      rigid, first, max_h, rc, d, m_frac, spring_rise, e, droop, limit, held,
                      notes)
