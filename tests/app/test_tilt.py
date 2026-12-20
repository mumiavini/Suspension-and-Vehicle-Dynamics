"""Tilt table (engine/tilt.py): tip angle, wheel loads, sensitivities, KPI."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from apps.vdstudio.engine import geometry as G
from apps.vdstudio.engine import kpis as K
from apps.vdstudio.engine import mass
from apps.vdstudio.engine import suspension as S
from apps.vdstudio.engine.project import Project, load_project
from apps.vdstudio.engine.tilt import SpringSag, TiltInputs, spring_sag, tilt_table

TEAM = Path(__file__).resolve().parents[2] / "projects" / "FSAE_2027.vdproj.json"


@pytest.fixture(scope="module")
def setup():
    geo = G.resolve(Project())
    st = K.compute_static(geo)
    return geo, {"front": st.value("front.rc_static"), "rear": st.value("rear.rc_static")}


def test_rigid_car_tips_at_atan_of_half_track_over_cg_height(setup) -> None:
    geo, rc = setup
    veh = geo.vehicle_data
    r = tilt_table(geo, rc, TiltInputs(roll_gradient_deg_per_g=0.0))
    a = veh.cg_from_front_axle_mm
    y = (geo.track_mm("front") / 2) + (geo.track_mm("rear") / 2 - geo.track_mm("front") / 2) * \
        a / geo.wheelbase_mm                         # half track at the CG station
    assert r.tip_line_mm == pytest.approx(y)
    assert r.tip_angle_deg == pytest.approx(math.degrees(math.atan(y / veh.cg_height_mm)))
    assert r.tip_angle_deg == pytest.approx(r.tip_angle_rigid_deg)
    assert r.cg_shift_mm == 0.0 and r.roll_deg == 0.0
    # the CG height at which a rigid car tips exactly at the test angle
    assert r.max_cg_height_mm == pytest.approx(y / math.tan(math.radians(60.0)))


def test_wheel_loads_balance_force_and_moment(setup) -> None:
    """Σ Fz = W·cos θ, and Σ ΔFz·T = W·sin θ·h + W_s·cos θ·d·φ (Milliken RCVD Ch.18)."""
    geo, rc = setup
    veh = geo.vehicle_data
    th = math.radians(60.0)
    r = tilt_table(geo, rc, TiltInputs())
    W = veh.total_mass_kg * K.GRAVITY
    assert sum(r.wheel_fz_N.values()) == pytest.approx(W * math.cos(th), rel=1e-12)
    moment = sum((r.wheel_fz_N[o] - r.wheel_fz_N[i]) / 2 * geo.track_mm(ax)
                 for ax, o, i in (("front", "FR", "FL"), ("rear", "RR", "RL")))
    sm = mass.sprung_mass(veh.total_mass_kg, veh.unsprung_mass_kg, veh.cg_height_mm,
                          veh.cg_from_front_axle_mm, geo.wheelbase_mm,
                          geo.axles["front"].loaded_radius_mm, geo.axles["rear"].loaded_radius_mm)
    phi = math.radians(r.roll_deg)
    want = W * math.sin(th) * veh.cg_height_mm + sm.mass_kg * K.GRAVITY * math.cos(th) * \
        r.roll_arm_mm * phi
    assert moment == pytest.approx(want, rel=1e-9)
    # downhill (right) wheels carry more; level table = static split
    assert r.wheel_fz_N["FR"] > r.wheel_fz_N["FL"] and r.wheel_fz_N["RR"] > r.wheel_fz_N["RL"]
    flat = tilt_table(geo, rc, TiltInputs(angle_deg=1e-9))
    assert flat.wheel_fz_N["FL"] == pytest.approx(flat.wheel_fz_N["FR"], rel=1e-9)


def test_compliance_and_sensitivities_lower_the_tip_angle(setup) -> None:
    geo, rc = setup
    base = tilt_table(geo, rc, TiltInputs())
    assert base.tip_angle_deg < base.tip_angle_rigid_deg            # body roll moves the CG
    # roll from the stiffness the 1 °/g gradient implies (with the pendulum term):
    # φ = sin θ / (1/g + 1 − cos θ), g in rad per g -- ≈ gradient·sin θ
    g = math.radians(1.0)
    th60 = math.radians(60.0)
    assert base.roll_deg == pytest.approx(
        math.degrees(math.sin(th60) / (1 / g + 1 - math.cos(th60))), rel=1e-12)
    assert base.roll_deg == pytest.approx(math.sin(th60), rel=0.01)
    risen = tilt_table(geo, rc, TiltInputs(cg_rise_mm=10.0))
    shifted = tilt_table(geo, rc, TiltInputs(lateral_shift_mm=10.0))
    assert risen.tip_angle_deg < base.tip_angle_deg and shifted.tip_angle_deg < base.tip_angle_deg
    # at the tip, the CG is over the tipping line moved in by the roll shift and the 10 mm
    th = math.radians(shifted.tip_angle_deg)
    roll_shift = base.sprung_fraction * base.roll_arm_mm *         math.sin(th) / (1 / g + 1 - math.cos(th))
    assert math.tan(th) * geo.vehicle_data.cg_height_mm == pytest.approx(
        base.tip_line_mm - roll_shift - 10.0, abs=1e-6)


def test_first_lift_depends_on_the_roll_stiffness_split(setup) -> None:
    geo, rc = setup
    lifts = {s: tilt_table(geo, rc, TiltInputs(roll_stiffness_front_share=s)).first_lift
             for s in (0.3, 0.5, 0.7)}
    assert lifts[0.3][0] == "RL" and lifts[0.7][0] == "FL"          # the stiffer end lifts
    for share, (corner, ang) in lifts.items():
        r = tilt_table(geo, rc, TiltInputs(angle_deg=ang, roll_stiffness_front_share=share))
        assert r.wheel_fz_N[corner] == pytest.approx(0.0, abs=1e-6)


def test_kpi(setup) -> None:
    geo, _rc = setup
    k = K.compute_static(geo).get("vehicle.tilt_angle")
    assert k.ok and k.unit == "deg" and k.band == (60.0, 90.0)
    assert k.value == pytest.approx(62.13, abs=0.01) and "rigid 62.28°" in k.note
    taller = replace(Project(), vehicle=replace(Project().vehicle, cg_height_mm=360.0))
    assert K.compute_static(G.resolve(taller)).get("vehicle.tilt_angle").value < 60.0
    assert np.isfinite(k.value)


def test_cg_rise_moves_loads_and_tip_consistently(setup) -> None:
    """The rise lifts the body: Σ ΔFz·T follows the risen CG, and the tip condition with it."""
    geo, rc = setup
    veh = geo.vehicle_data
    th = math.radians(60.0)
    r0 = tilt_table(geo, rc, TiltInputs())
    r = tilt_table(geo, rc, TiltInputs(cg_rise_mm=25.0))
    assert r.cg_height_mm == pytest.approx(veh.cg_height_mm + 25.0)
    assert r.wheel_fz_N["FL"] < r0.wheel_fz_N["FL"]                     # more transfer
    W = veh.total_mass_kg * K.GRAVITY
    moment = sum((r.wheel_fz_N[o] - r.wheel_fz_N[i]) / 2 * geo.track_mm(ax)
                 for ax, o, i in (("front", "FR", "FL"), ("rear", "RR", "RL")))
    want = W * math.sin(th) * r.cg_height_mm + r.sprung_fraction * W * math.cos(th) * \
        r.roll_arm_mm * math.radians(r.roll_deg)
    assert moment == pytest.approx(want, rel=1e-9)
    assert r.tip_angle_rigid_deg == pytest.approx(r0.tip_angle_rigid_deg)  # rigid: no rise


@pytest.fixture(scope="module")
def team():
    project = load_project(TEAM)
    geo = G.resolve(project)
    st = K.compute_static(geo)
    rc = {"front": st.value("front.rc_static"), "rear": st.value("rear.rc_static")}
    return project, geo, rc, st


def test_spring_sag_is_sprung_corner_load_over_the_suspension_pages_wheel_rate(team) -> None:
    """One wheel rate in the app: the tilt table's equals the rocker page's fitted spring."""
    project, geo, rc, _st = team
    sag = spring_sag(geo)
    assert sag.ok, sag.error
    rep = S.suspension_report(geo, project, rc)
    for ax, a in (("front", rep.front), ("rear", rep.rear)):
        fitted = [o for o in a.springs if o.fitted][0]
        assert sag.motion_ratio[ax] == pytest.approx(a.mr_ride, rel=1e-9)
        assert sag.wheel_rate_n_mm[ax] == pytest.approx(fitted.wheel_rate_n_mm, rel=1e-9)
        assert sag.sag_mm[ax] == pytest.approx(a.sprung_corner_kg * K.GRAVITY
                                               / fitted.wheel_rate_n_mm, rel=1e-9)
        # full damper extension, from ride: the page's droop margin at full design droop,
        # carried on at the ride MR. The tilt model is linear in the ride MR, so it agrees
        # to within the linkage's progression (~0.4 mm here), not exactly
        assert sag.topout_mm[ax] == pytest.approx(-a.droop_mm + a.droop_margin_mm / a.mr_ride,
                                                  abs=1.0)


def test_no_rocker_no_spring_rise() -> None:
    sag = spring_sag(G.resolve(Project()))
    assert not sag.ok and "no rocker" in sag.error
    geo = G.resolve(Project())
    with pytest.raises(ValueError, match="spring rise unavailable"):
        tilt_table(geo, {"front": 30.0, "rear": 50.0}, TiltInputs(springs=sag))


def test_springs_lift_the_body_by_sag_times_one_minus_cos(team) -> None:
    _project, geo, rc, _st = team
    veh = geo.vehicle_data
    sag = spring_sag(geo)
    rigid = tilt_table(geo, rc, TiltInputs())
    r = tilt_table(geo, rc, TiltInputs(springs=sag))
    th = math.radians(60.0)
    for ax in ("front", "rear"):
        assert r.heave_mm[ax] == pytest.approx(sag.sag_mm[ax] * (1 - math.cos(th)))
    sm = mass.sprung_mass(veh.total_mass_kg, veh.unsprung_mass_kg, veh.cg_height_mm,
                          veh.cg_from_front_axle_mm, geo.wheelbase_mm,
                          geo.axles["front"].loaded_radius_mm, geo.axles["rear"].loaded_radius_mm)
    f = sm.cg_from_front_axle_mm / geo.wheelbase_mm
    body = r.heave_mm["front"] + (r.heave_mm["rear"] - r.heave_mm["front"]) * f
    assert r.spring_rise_mm == pytest.approx(r.sprung_fraction * body)
    assert r.cg_height_mm == pytest.approx(veh.cg_height_mm + r.spring_rise_mm)
    # the roll axis rides up with the body: the springs' heave leaves d unchanged
    assert r.roll_arm_mm == pytest.approx(rigid.roll_arm_mm)
    assert body > 10.0
    assert r.tip_angle_deg < rigid.tip_angle_deg
    assert r.max_cg_height_mm == pytest.approx(rigid.max_cg_height_mm - r.spring_rise_mm,
                                               abs=0.5)
    # at the tip the CG is over the tipping line, with the rise and roll of that angle
    at_tip = tilt_table(geo, rc, TiltInputs(angle_deg=r.tip_angle_deg, springs=sag))
    assert math.tan(math.radians(r.tip_angle_deg)) * at_tip.cg_height_mm == pytest.approx(
        r.tip_line_mm - at_tip.cg_shift_mm, abs=1e-6)
    # a constant rise equal to the springs' rise at the tip angle tips at the same angle
    const = tilt_table(geo, rc, TiltInputs(cg_rise_mm=at_tip.spring_rise_mm))
    assert const.tip_angle_deg == pytest.approx(r.tip_angle_deg, abs=1e-6)
    # the wheel loads still balance, about the risen CG
    W = veh.total_mass_kg * K.GRAVITY
    moment = sum((r.wheel_fz_N[o] - r.wheel_fz_N[i]) / 2 * geo.track_mm(ax)
                 for ax, o, i in (("front", "FR", "FL"), ("rear", "RR", "RL")))
    want = W * math.sin(th) * r.cg_height_mm + r.sprung_fraction * W * math.cos(th) *         r.roll_arm_mm * math.radians(r.roll_deg)
    assert moment == pytest.approx(want, rel=1e-9)
    assert sum(r.wheel_fz_N.values()) == pytest.approx(W * math.cos(th), rel=1e-12)


def test_uphill_droop_is_heave_plus_roll_and_within_full_extension(team) -> None:
    _project, geo, rc, _st = team
    sag = spring_sag(geo)
    r = tilt_table(geo, rc, TiltInputs(springs=sag))
    for ax in ("front", "rear"):
        assert r.uphill_droop_mm[ax] == pytest.approx(
            r.heave_mm[ax] + math.radians(r.roll_deg) * geo.track_mm(ax) / 2)
        assert r.uphill_droop_mm[ax] < sag.topout_mm[ax] == r.droop_limit_mm[ax]
        assert not r.topped_out[ax]
    assert not r.notes


def test_droop_limit_holds_the_uphill_corner(team) -> None:
    """At the limit the uphill side is held: e = D − φ·T/2, and the tip angle rises."""
    _project, geo, rc, _st = team
    sag = spring_sag(geo)
    free = tilt_table(geo, rc, TiltInputs(springs=sag))
    tips = {}
    for lim in (0.0, 5.0, 10.0):
        r = tilt_table(geo, rc, TiltInputs(springs=sag, droop_limit_mm=(lim, lim)))
        phi = math.radians(r.roll_deg)
        for ax in ("front", "rear"):
            want = min(free.heave_mm[ax], lim - phi * geo.track_mm(ax) / 2)
            assert r.heave_mm[ax] == pytest.approx(want)
            assert r.topped_out[ax]
            assert r.uphill_droop_mm[ax] == pytest.approx(lim)
        assert len(r.notes) == 2 and "droop limit (" in r.notes[0]
        # the tip condition holds with the held heave of the tip angle
        at_tip = tilt_table(geo, rc, TiltInputs(angle_deg=r.tip_angle_deg, springs=sag,
                                                droop_limit_mm=(lim, lim)))
        assert math.tan(math.radians(r.tip_angle_deg)) * at_tip.cg_height_mm == pytest.approx(
            r.tip_line_mm - at_tip.cg_shift_mm, abs=1e-6)
        tips[lim] = r.tip_angle_deg
    assert tips[0.0] > tips[5.0] > tips[10.0] > free.tip_angle_deg
    # zero droop: roll alone pulls the body down, so it beats a body rigid in heave
    assert tips[0.0] > tilt_table(geo, rc, TiltInputs()).tip_angle_deg
    # a limit past the damper's full extension changes nothing
    far = tilt_table(geo, rc, TiltInputs(springs=sag, droop_limit_mm=(500.0, 500.0)))
    assert far.tip_angle_deg == pytest.approx(free.tip_angle_deg, abs=1e-12)
    # the damper's own full extension is a limit too, and says so
    short = SpringSag(sag.sag_mm, sag.wheel_rate_n_mm, sag.motion_ratio, sag.spring_lb_in,
                      {"front": 5.0, "rear": sag.topout_mm["rear"]})
    r = tilt_table(geo, rc, TiltInputs(springs=short))
    assert r.topped_out == {"front": True, "rear": False}
    assert len(r.notes) == 1 and r.notes[0].startswith(
        "front uphill wheel is at its damper's full extension (5.0 mm")


def _potential(geo, r, sag, theta, zf, zr, ph):
    """Small-angle potential the equilibrium minimises (independent of tilt_table)."""
    k = sag.wheel_rate_n_mm
    s, c = math.sin(theta), math.cos(theta)
    W_s = r.sprung_fraction * geo.vehicle_data.total_mass_kg * K.GRAVITY
    d = r.roll_arm_mm
    K_roll = W_s * d * (1 / math.radians(1.0) + 1)
    v = 0.0
    for ax, z in (("front", zf), ("rear", zr)):
        h = geo.track_mm(ax) / 2
        for e in (z + h * ph, z - h * ph):              # uphill, downhill corner
            v += 0.5 * k[ax] * e * e - k[ax] * sag.sag_mm[ax] * e
    # K_roll is springs + ARB; the corner springs above already carry their own share
    k_springs = sum(k[ax] * geo.track_mm(ax) ** 2 / 2 for ax in ("front", "rear"))
    v += 0.5 * (K_roll - k_springs) * ph * ph
    sm = mass.sprung_mass(geo.vehicle_data.total_mass_kg, geo.vehicle_data.unsprung_mass_kg,
                          geo.vehicle_data.cg_height_mm, geo.vehicle_data.cg_from_front_axle_mm,
                          geo.wheelbase_mm, geo.axles["front"].loaded_radius_mm,
                          geo.axles["rear"].loaded_radius_mm)
    fs = sm.cg_from_front_axle_mm / geo.wheelbase_mm
    zc = zf + (zr - zf) * fs
    return v + W_s * (c * (zc + d * math.cos(ph)) - s * d * math.sin(ph))


@pytest.mark.parametrize("lim", [None, 20.0, 10.0, 0.0])
def test_tilt_state_is_the_constrained_energy_minimum(team, lim) -> None:
    """No feasible nudge of (heave F, heave R, roll) lowers the potential."""
    _project, geo, rc, _st = team
    sag = spring_sag(geo)
    th = math.radians(60.0)
    r = tilt_table(geo, rc, TiltInputs(springs=sag, droop_limit_mm=None if lim is None
                                       else (lim, lim)))
    x0 = (r.heave_mm["front"], r.heave_mm["rear"], math.radians(r.roll_deg))
    v0 = _potential(geo, r, sag, th, *x0)

    def feasible(x):
        return all(x[i] + geo.track_mm(ax) / 2 * x[2] <= r.droop_limit_mm[ax] + 1e-9
                   for i, ax in enumerate(("front", "rear")))

    rng = np.random.default_rng(0)
    worse = 0
    for _ in range(400):
        dx = rng.normal(size=3) * np.array([0.05, 0.05, 1e-4])
        x = tuple(np.array(x0) + dx)
        if feasible(x):
            # small-angle model vs the exact cos/sin: allow the O(φ³) difference
            assert _potential(geo, r, sag, th, *x) >= v0 - 1e-3
            worse += 1
    assert worse > 50


def test_wheel_loads_agree_with_the_tip_criterion(team) -> None:
    """At the tip angle the uphill wheels carry (almost) nothing, springs or not."""
    _project, geo, rc, _st = team
    for springs in (None, spring_sag(geo)):
        tip = tilt_table(geo, rc, TiltInputs(springs=springs)).tip_angle_deg
        at = tilt_table(geo, rc, TiltInputs(angle_deg=tip, springs=springs))
        up = at.wheel_fz_N["FL"] + at.wheel_fz_N["RL"]
        assert abs(up) < 1.0                                  # N, of ~1450 N on the table


def test_droop_limit_input_checks(team) -> None:
    _project, geo, rc, _st = team
    with pytest.raises(ValueError, match="needs the spring rise"):
        tilt_table(geo, rc, TiltInputs(droop_limit_mm=(5.0, 5.0)))
    with pytest.raises(ValueError, match="rear droop limit must be"):
        tilt_table(geo, rc, TiltInputs(springs=spring_sag(geo), droop_limit_mm=(5.0, -1.0)))


def test_kpi_includes_the_springs(team) -> None:
    _project, _geo, _rc, st = team
    k = st.get("vehicle.tilt_angle")
    assert k.ok and k.value == pytest.approx(61.246, abs=0.001)
    assert "lift the CG 11.7 mm at 60°" in k.note and "wheel rate F 24.7" in k.note
    plain = K.compute_static(G.resolve(Project())).get("vehicle.tilt_angle")
    assert "springs NOT included (no rocker" in plain.note


@pytest.fixture(scope="module")
def qapp():
    pytest.importorskip("PySide6")
    import os

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    os.environ.setdefault("VDSTUDIO_NO_GL", "1")
    from PySide6 import QtWidgets

    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def test_tilt_page(qapp) -> None:
    from apps.vdstudio.ui.controller import ProjectController
    from apps.vdstudio.ui.main_window import NAV
    from apps.vdstudio.ui.pages.tilt import TiltPage

    assert ("Simulation & analysis", "tilt", "Tilt table", "tilt", "TiltPage") in NAV
    ctrl = ProjectController()
    ctrl.recompute()
    page = TiltPage(ctrl)
    try:
        page.show()
        page._run()
        assert "stays on its wheels at 60°" in page.verdict.text()
        rows = {page.summary.item(i, 0).text(): page.summary.item(i, 1).text()
                for i in range(page.summary.rowCount())}
        assert rows["Tip angle (body roll + springs)"] == "62.13°"   # no rocker
        assert "Springs not included (no rocker" in page.warn.label.text()
        assert rows["First uphill wheel lift"].startswith("FL at 61.0")
        assert page.wheels.rowCount() == 4
        page.inp["cg_rise_mm"].setValue(40.0)               # what-if: tips before 60°
        assert "tips before 60°" in page.verdict.text()
        # the table angle and CG height are project fields (saved, undoable)
        ctrl.set_value("vehicle.tilt_test_angle_deg", 55.0)
        page.on_project()
        page._run()
        assert "at 55°" in page.verdict.text()
        ctrl.undo()
        assert ctrl.project.vehicle.tilt_test_angle_deg == 60.0
    finally:
        ctrl.shutdown()
        page.close()


def test_tilt_page_with_springs(qapp) -> None:
    """The team project has rockers: the page shows the springs' rise and the KPI's angle."""
    from apps.vdstudio.ui.controller import ProjectController
    from apps.vdstudio.ui.pages.tilt import TiltPage

    ctrl = ProjectController(load_project(TEAM))
    ctrl.recompute()
    page = TiltPage(ctrl)
    try:
        page.show()
        page._run()
        rows = {page.summary.item(i, 0).text(): page.summary.item(i, 1).text()
                for i in range(page.summary.rowCount())}
        kpi = f"{ctrl.static.value('vehicle.tilt_angle'):.2f}°"
        assert rows["Tip angle (body roll + springs)"] == kpi == "61.25°"
        assert rows["CG rise from the springs at 60°"] == "11.7 mm"
        assert rows["Wheel rates used (ride MR)"] == "F 24.7 / R 24.7 N/mm"
        assert not page.warn.isVisible()
        # what-if: a 5 mm droop limiter on both axles holds both uphill corners
        page.droop["front"].setValue(5.0)
        page.droop["rear"].setValue(5.0)
        rows = {page.summary.item(i, 0).text(): page.summary.item(i, 1).text()
                for i in range(page.summary.rowCount())}
        assert rows["Tip angle (body roll + springs)"] == "62.01°"
        assert rows["Body heave at 60°"].endswith("(held: front, rear)")
        assert page.warn.isVisible() and "droop limit (5.0 mm" in page.warn.label.text()
        page.droop["front"].setValue(-1.0)                 # "none": damper full extension
        page.droop["rear"].setValue(-1.0)
        assert page._droop_limit() is None
    finally:
        ctrl.shutdown()
        page.close()
