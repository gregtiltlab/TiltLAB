"""v0.3 checks: rotor in inclined flow, full-range wing, transition, tilt configurations,
numerical best-range speed.

Expected values are derived by hand in the comments from docs/physics-model.md (sections 4, 5.2,
6.6). Reference aircraft as in test_climb_loiter_range.py: 5 kg, 4 x 15 in rotors, S = 0.45 m^2,
AR 9, e 0.8, CD0 0.03, CL_max 1.3, sea level (rho = 1.225), ideal drive, no avionics.
"""

from math import atan, cos, degrees, hypot, isclose, radians, sin, sqrt
from pathlib import Path

import pytest

from tiltlab import (Battery, Motor, Propeller, Propulsor, Rotor, Wing, hover_power,
                     load_uiuc_performance, load_uiuc_static)
from tiltlab.aero import (drag, flat_plate_cd_max, lift_slope, min_drag_speed, section_force,
                          stall_angle, stall_speed, wing_coefficients)
from tiltlab.atmosphere import G
from tiltlab.mission import (Aircraft, Cruise, Hover, Transition, TransitionPlaceholder,
                             max_cruise_range_m, run_mission)
from tiltlab.rotor import (inclined_induced_velocity, inclined_rotor_power,
                           profile_factor)
from tiltlab.transition import slipstream_geometry, transition_point, transition_profile

DATA = Path(__file__).parent / "data"
RHO = 1.225
WING = dict(area_m2=0.45, aspect_ratio=9.0, cd0=0.03, oswald=0.8, cl_max=1.3)


def _ac(configuration="quadplane", **kw):
    base = dict(mass_kg=5.0, n_lift_rotors=4, lift_rotor=Rotor.from_inches(15, 0.55),
                wing=Wing(**WING), battery=Battery(6, 16.0, max_c_rate=3.0),
                eta_motor=1.0, eta_esc=1.0, avionics_power_w=0.0,
                configuration=configuration)
    base.update(kw)
    return Aircraft(**base)


# ================================================================ rotor in inclined flow

def test_inclined_inflow_reduces_to_hover():
    # V = 0: v_i = v_h = 6.6246 m/s (see test_climb_loiter_range.py header)
    assert isclose(inclined_induced_velocity(12.2583, 0.114009, RHO, 0.0, radians(90)), 6.6246,
                   rel_tol=1e-4)


def test_inclined_inflow_reduces_to_axial_climb():
    # tilt 0 = pure axial flow at V: v_i = -V/2 + sqrt((V/2)^2 + v_h^2)
    # V = 2: -1 + sqrt(1 + 43.885) = -1 + 6.6996 = 5.6996
    assert isclose(inclined_induced_velocity(12.2583, 0.114009, RHO, 2.0, 0.0), 5.6996, rel_tol=1e-4)


def test_edgewise_inflow_high_speed_limit():
    # Edgewise (tilt 90 deg) at V >> v_h: v_i -> v_h^2 / V = 43.885 / 60 = 0.7314
    vi = inclined_induced_velocity(12.2583, 0.114009, RHO, 60.0, radians(90))
    assert isclose(vi, 0.7314, rel_tol=2e-3)


def test_edgewise_inflow_satisfies_glauert():
    vh2 = 12.2583 / (2 * RHO * 0.114009)
    vi = inclined_induced_velocity(12.2583, 0.114009, RHO, 8.0, radians(70))
    v_ax, v_ip = 8.0 * cos(radians(70)), 8.0 * sin(radians(70))
    assert isclose(vi * sqrt(v_ip**2 + (v_ax + vi) ** 2), vh2, rel_tol=1e-9)


def test_inclined_power_equals_hover_power_at_zero_speed():
    r = Rotor.from_inches(15, 0.55)
    assert isclose(inclined_rotor_power(12.2583, r, RHO, 0.0, radians(90)),
                   hover_power(12.2583, r, RHO), rel_tol=1e-9)


def test_inclined_power_hand_calculation():
    # Edgewise at V = 10 m/s, T = 12.2583 N, FM 0.55, tip speed 100 m/s.
    # v_i: solve v sqrt(100 + v^2) = 43.886 -> x = v^2: x^2 + 100 x - 1926.0 = 0
    #      -> x = (-100 + sqrt(10000 + 7704.0)) / 2 = 16.528 -> v = 4.0655 m/s
    # P_ind  = 12.2583 * 4.0655                      = 49.836 W
    # P_prof = 81.207 * (1/0.55 - 1) = 66.442 W, times (1 + 3*0.01 + 0.375*1e-4) = 1.030038
    #        = 68.438 W
    # P = 118.27 W (hover: 147.65 W -> edgewise flight needs less power)
    p = inclined_rotor_power(12.2583, Rotor.from_inches(15, 0.55), RHO, 10.0, radians(90))
    assert isclose(p, 118.27, rel_tol=1e-3)


def test_profile_factor():
    assert profile_factor(0.0) == 1.0
    assert isclose(profile_factor(0.2), 1 + 3 * 0.04 + 0.375 * 0.0016)


# ================================================================ wing at any angle

def test_lift_slope_and_stall_angle():
    # a = 2 pi / (1 + 2 / (0.8 * 9)) = 6.2832 / 1.27778 = 4.9173 /rad
    # alpha_s = 1.3 / 4.9173 = 0.26437 rad = 15.15 deg
    w = Wing(**WING)
    assert isclose(lift_slope(w), 4.9173, rel_tol=1e-4)
    assert isclose(degrees(stall_angle(w)), 15.147, rel_tol=1e-3)


def test_wing_coefficients_linear_and_flat_plate():
    w = Wing(**WING)
    cl, cd, st = wing_coefficients(radians(5), w)
    assert isclose(cl, 4.9173 * radians(5), rel_tol=1e-4) and not st
    assert isclose(cd, w.k * cl**2)
    cl90, cd90, st90 = wing_coefficients(radians(90), w)
    # CD_max = 1.11 + 0.018 * 9 = 1.272
    assert isclose(flat_plate_cd_max(w), 1.272)
    assert abs(cl90) < 1e-12 and isclose(cd90, 1.272) and st90
    cl45, cd45, _ = wing_coefficients(radians(45), w)
    assert isclose(cl45, 0.636) and isclose(cd45, 0.636)


def test_wing_coefficients_are_continuous_and_symmetric():
    w = Wing(**WING)
    a_s = stall_angle(w)
    for a in (a_s, a_s + radians(10)):
        lo, hi = wing_coefficients(a - 1e-9, w), wing_coefficients(a + 1e-9, w)
        assert isclose(lo[0], hi[0], abs_tol=1e-6) and isclose(lo[1], hi[1], abs_tol=1e-6)
    p, m = wing_coefficients(radians(30), w), wing_coefficients(radians(-30), w)
    assert isclose(p[0], -m[0]) and isclose(p[1], m[1])


def test_section_force_in_level_freestream():
    # Chord at 4 deg, freestream 15 m/s: lift up = q S CL, drag backwards = q S k CL^2
    w = Wing(**WING)
    fx, fz, alpha, _ = section_force(-15.0, 0.0, radians(4), 0.45, RHO, w)
    q_s = 0.5 * RHO * 225 * 0.45
    cl = lift_slope(w) * radians(4)
    assert isclose(degrees(alpha), 4.0)
    assert isclose(fz, q_s * cl) and isclose(fx, -q_s * w.k * cl**2)


# ================================================================ transition, fixed wing

def test_tiltrotor_tilt_at_zero_speed():
    # V = 0: no wing force. Fx = m a = 7.5 N, Fz = W = 49.033 N
    # tilt = atan(Fz / Fx) = atan(g / a) = atan(6.5378) = 81.30 deg, T = m sqrt(g^2 + a^2) = 49.604 N
    pt = transition_point(_ac("tiltrotor"), 0.0, 1.5)
    assert isclose(pt.tilt_deg, degrees(atan(G / 1.5)), rel_tol=1e-9)
    assert isclose(pt.rotor_thrust_n, 5.0 * hypot(G, 1.5), rel_tol=1e-9)


def test_quadplane_forces_at_zero_speed():
    pt = transition_point(_ac(cruise_rotor=Rotor.from_inches(13, 0.5)), 0.0, 1.5)
    assert isclose(pt.rotor_thrust_n, 5.0 * G) and isclose(pt.cruise_thrust_n, 7.5)
    assert pt.tilt_deg == 90.0


def test_wing_carries_weight_at_end_of_transition():
    # v_end = 1.2 V_s, CL_transition = CL_max / 1.44 -> L = W exactly; rotors give D + m a
    ac = _ac("tiltrotor")
    v = 1.2 * stall_speed(ac.weight_n, ac.wing, ac.rho)
    pt = transition_point(ac, v, 1.5)
    assert isclose(pt.wing_lift_n, ac.weight_n, rel_tol=1e-9)
    assert abs(pt.tilt_deg) < 1e-9
    assert isclose(pt.rotor_thrust_n, drag(ac.weight_n, ac.wing, RHO, v) + 7.5, rel_tol=1e-9)


def test_transition_duration_and_distance():
    # constant a: t = V_end / a, x = V_end^2 / (2 a). V_s = 11.70 m/s -> V_end = 14.04 m/s
    r = transition_profile(_ac("tiltrotor"), "out", 1.5, n_steps=10)
    assert isclose(r.v_end_ms, 14.04, rel_tol=1e-3)
    assert isclose(r.duration_s, r.v_end_ms / 1.5, rel_tol=1e-9)
    assert isclose(r.distance_m, r.v_end_ms**2 / 3.0, rel_tol=1e-9)


def test_back_transition_deceleration_limited_by_drag_at_v_end():
    # At V_end the wing carries all weight, so no thrust can tilt back: a = -D / m
    ac = _ac("tiltrotor")
    r = transition_profile(ac, "in", 1.5, n_steps=6)
    first = r.points[0]
    assert isclose(first.accel_ms2, -drag(ac.weight_n, ac.wing, RHO, first.speed_ms) / 5.0,
                   rel_tol=1e-9)
    assert r.duration_s > r.v_end_ms / 1.5
    assert any("acceleration" in w for w in r.warnings)


def test_transition_energy_is_less_than_placeholder_for_tiltrotor():
    # Not a law of physics, a plausibility check: the wing takes over the weight, so the average
    # power during transition lies below hover power.
    ac = _ac("tiltrotor")
    p_avg, t, _ = Transition(n_steps=10).evaluate(ac)
    p_hover = Hover(1).evaluate(ac)[0]
    assert p_avg < p_hover
    assert isclose(t, 14.04 / 1.5, rel_tol=1e-3)


def test_old_transition_call_points_to_placeholder():
    with pytest.raises(ValueError, match="TransitionPlaceholder"):
        Transition(15)
    p, t, note = TransitionPlaceholder(duration_s=15).evaluate(_ac())
    assert t == 15 and "placeholder" in note


def test_peak_current_is_checked():
    ac = _ac("tiltrotor", battery=Battery(6, 16.0, max_c_rate=1.0))   # 16 A limit
    r = run_mission(ac, [Transition(n_steps=6)])
    assert any(w.startswith("OVERCURRENT (peak)") for w in r.warnings)
    assert not r.feasible


# ================================================================ tiltwing

def test_slipstream_geometry():
    # z = 0.5 R: k = 1 + 0.5 / sqrt(1.25) = 1.44721
    # D_s = 0.381 / sqrt(1.44721) = 0.31671 m; 4 D_s = 1.26684; span = sqrt(9 * 0.45) = 2.01246
    # fraction = 0.62950
    kz, frac = slipstream_geometry(_ac("tiltwing"))
    assert isclose(kz, 1.44721, rel_tol=1e-5)
    assert isclose(frac, 0.62950, rel_tol=1e-4)


def test_tiltwing_at_zero_speed_matches_tiltrotor():
    # In hover the wing is aligned with its own slipstream (alpha 0): no wing force
    tw = transition_point(_ac("tiltwing"), 0.0, 1.5, prev_tilt_deg=90.0)   # coming from hover
    tr = transition_point(_ac("tiltrotor"), 0.0, 1.5)
    assert isclose(tw.tilt_deg, tr.tilt_deg, rel_tol=1e-6)
    assert isclose(tw.rotor_thrust_n, tr.rotor_thrust_n, rel_tol=1e-6)


def test_tiltwing_force_balance_holds():
    from tiltlab.transition import _tiltwing_forces
    ac = _ac("tiltwing")
    for v in (4.0, 9.0, 13.0):
        pt = transition_point(ac, v, 1.5)
        fx, fz, *_ = _tiltwing_forces(ac, v, radians(pt.tilt_deg), pt.rotor_thrust_n)
        assert isclose(fz, ac.weight_n, rel_tol=1e-4)
        assert isclose(fx, 5.0 * pt.accel_ms2, abs_tol=1e-3 * ac.weight_n)


def test_tiltwing_tilt_schedule_is_continuous_and_rate_is_reported():
    # Choosing the balance closest to the previous tilt keeps the schedule continuous where the
    # physics allows; the largest tilt rate is reported so it can be compared with the actuator.
    r = transition_profile(_ac("tiltwing"), "out", 1.5, n_steps=20)
    steps = [abs(b.tilt_deg - a.tilt_deg) for a, b in zip(r.points, r.points[1:])]
    assert max(steps) < 30.0
    assert 0 < r.max_tilt_rate_deg_s < 60.0
    assert all(1.5 * (1 - 1e-6) <= p.accel_ms2 <= 3.0 * (1 + 1e-6) for p in r.points)


def test_tiltwing_wing_angle_in_slipstream_is_below_tilt():
    # the slipstream turns the flow toward the chord: alpha_slipstream < tilt
    pt = transition_point(_ac("tiltwing"), 6.0, 1.5)
    assert 0 < pt.alpha_deg < pt.tilt_deg


# ================================================================ configurations

def test_tilt_configuration_rejects_cruise_propulsor():
    prop = Propeller("synthetic", 0.381, load_uiuc_static(DATA / "synthetic_static.txt"))
    with pytest.raises(ValueError):
        _ac("tiltrotor", cruise_propulsor=Propulsor(prop, Motor(400, 0.08, 0.7)))
    with pytest.raises(ValueError):
        _ac("helicopter")


def test_tilt_cruise_v01_matches_quadplane_formula():
    # v0.1 path: cruise power D V / eta_prop does not depend on how many rotors share it
    assert isclose(_ac("tiltrotor").forward_power(16.0)[0], _ac().forward_power(16.0)[0])


def _prop(d=0.381):
    return Propeller("synthetic", d, load_uiuc_static(DATA / "synthetic_static.txt"),
                     [load_uiuc_performance(DATA / "synthetic_5000.txt", 5000)])


def test_inclined_propulsor_equals_axial_data_when_axial():
    # tilt 0 (pure axial): the momentum correction must give back the measured power exactly
    p = Propulsor(_prop(), Motor(400, 0.08, 0.7))
    a = p.operate(8.0, 12.0, RHO)
    b = p.operate_inclined(8.0, 12.0, 0.0, RHO)
    assert isclose(a.battery_power_w, b.battery_power_w, rel_tol=1e-9)
    c = p.operate(12.0, 0.0, RHO)
    d = p.operate_inclined(12.0, 0.0, radians(90), RHO)
    assert isclose(c.battery_power_w, d.battery_power_w, rel_tol=1e-9)


def test_tiltrotor_mass_budget_and_cruise_on_tilting_rotors():
    ac = Aircraft(airframe_mass_kg=3.0, payload_kg=0.5, n_lift_rotors=4, configuration="tiltrotor",
                  lift_propulsor=Propulsor(_prop(), Motor(400, 0.08, 0.7, mass_kg=0.15)),
                  wing=Wing(**WING), battery=Battery(6, 10.0, max_c_rate=10.0, mass_kg=1.0))
    assert "tilting motors" in ac.mass_breakdown()
    assert isclose(ac.total_mass_kg, 3.0 + 0.5 + 1.0 + 4 * 0.15)
    r = run_mission(ac, [Cruise(2000)])
    assert "rpm" in r.segments[0].note


# ================================================================ best range / endurance speed

def test_best_range_speed_is_v_md_without_avionics():
    ac = _ac()
    assert isclose(ac.best_range_speed(), min_drag_speed(ac.weight_n, ac.wing, RHO), rel_tol=1e-4)


def test_best_range_speed_with_avionics_meets_optimality_condition():
    # minimise (D V / eta + P_a) / V  ->  dD/dV = eta P_a / V^2  (physics-model.md 5.2)
    ac = _ac(avionics_power_w=50.0)
    v = ac.best_range_speed()
    h = 1e-4
    dd = (drag(ac.weight_n, ac.wing, RHO, v + h) - drag(ac.weight_n, ac.wing, RHO, v - h)) / (2 * h)
    assert isclose(dd, 0.65 * 50.0 / v**2, rel_tol=1e-3)


def test_best_endurance_speed_v01():
    # cd0 = 0.01: V_mp = V_md / 3^(1/4) = 14.70 > 1.2 V_s = 14.04 -> V_mp
    ac = _ac(wing=Wing(**{**WING, "cd0": 0.01}))
    v_mp = min_drag_speed(ac.weight_n, ac.wing, RHO) / 3**0.25
    assert isclose(ac.best_endurance_speed(), v_mp, rel_tol=1e-4)
    # cd0 = 0.03: V_mp = 11.17 < 14.04 -> clamped to 1.2 V_s
    ac = _ac()
    assert isclose(ac.best_endurance_speed(), 1.2 * stall_speed(ac.weight_n, ac.wing, RHO),
                   rel_tol=1e-6)


def test_best_range_v02_beats_neighbouring_speeds():
    ac = Aircraft(airframe_mass_kg=3.0, payload_kg=0.5, n_lift_rotors=4,
                  lift_propulsor=Propulsor(_prop(), Motor(400, 0.08, 0.7, mass_kg=0.15)),
                  cruise_propulsor=Propulsor(_prop(0.33), Motor(600, 0.08, 0.7, mass_kg=0.15)),
                  wing=Wing(**WING), battery=Battery(6, 10.0, max_c_rate=10.0, mass_kg=1.0))
    best = max_cruise_range_m(ac, [])
    v = ac.best_range_speed()
    for dv in (-0.5, 0.5, 2.0):
        if v + dv > 1.2 * stall_speed(ac.weight_n, ac.wing, RHO):
            assert best >= max_cruise_range_m(ac, [], speed_ms=v + dv)


def test_tilt_rate_ignores_idle_rotors():
    """While thrust is below the threshold the tilt is free; the rate uses all elapsed time."""
    from tiltlab.transition import TransitionPoint, _max_tilt_rate

    def pt(v, tilt, thrust):
        return TransitionPoint(v, -1.0, tilt, thrust, 0.0, 0.0, 0.0)
    # 15 -> 14 -> 13 m/s at 1 m/s^2: 1 s per step. Idle at 14 m/s, pinned at 13 m/s.
    flight = [pt(15, 0.0, 0.0), pt(14, 105.0, 1.0), pt(13, 105.0, 20.0)]
    assert isclose(_max_tilt_rate(flight, 5.0), 105.0 / 2.0)
    # Same points with all thrust significant: the jump happens in one second.
    flight = [pt(15, 0.0, 30.0), pt(14, 105.0, 30.0), pt(13, 105.0, 30.0)]
    assert isclose(_max_tilt_rate(flight, 5.0), 105.0)
