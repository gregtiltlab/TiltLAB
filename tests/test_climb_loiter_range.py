"""Hand-checked tests for the Climb segment, Loiter speed selection and max_cruise_range_m.

Every expected number below is derived by hand in the comments, step by step, from the
formulas in docs/physics-model.md. The code is NOT used to produce the expected values.

Reference aircraft ("hand-calc aircraft"), sea-level ISA (rho = 1.225 kg/m^3):
    mass 5 kg              -> W = 5 * 9.80665          = 49.0333 N
    4 lift rotors, 15 in   -> T per rotor = W / 4      = 12.2583 N
                              D = 15 * 0.0254          = 0.381 m
                              A = pi * D^2 / 4         = 0.114009 m^2
    hover induced velocity -> v_h = sqrt(T / (2 rho A)) = sqrt(12.2583 / 0.279322) = 6.6246 m/s
    ideal hover power/rotor-> P_h = T * v_h            = 81.207 W
    wing S = 0.45 m^2, AR = 9, e = 0.8 -> k = 1 / (pi * 9 * 0.8) = 0.044210
    battery 6S, 16 Ah, 85 % usable -> 6 * 3.7 * 16 * 0.85 = 301.92 Wh

To isolate the physics, the drive train is made ideal (eta_motor = eta_esc = 1) and the
avionics load is set to zero, unless a test says otherwise.
"""

from math import isclose, sqrt

import pytest

from tiltlab import Battery, Rotor, Wing
from tiltlab.aero import cruise_power, stall_speed
from tiltlab.mission import (
    Aircraft,
    Climb,
    Cruise,
    Hover,
    Loiter,
    max_cruise_range_m,
    run_mission,
)

REL = 1e-3  # hand calculations are rounded to ~5 significant figures


def _ac(cd0=0.03, fm=0.55, ideal_drive=True, **kw):
    base = dict(
        mass_kg=5.0,
        n_lift_rotors=4,
        lift_rotor=Rotor.from_inches(15, fm),
        wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=cd0, oswald=0.8, cl_max=1.3),
        battery=Battery(cells_series=6, capacity_ah=16.0, usable_fraction=0.85, max_c_rate=3.0),
    )
    if ideal_drive:
        base.update(eta_motor=1.0, eta_esc=1.0, avionics_power_w=0.0)
    base.update(kw)
    return Aircraft(**base)


# ================================================================ Climb


def test_climb_power_hand_calculation():
    # Axial-climb momentum theory, per rotor:
    #   P = T * (Vc/2 + sqrt((Vc/2)^2 + v_h^2))
    # Vc = 2 m/s:  sqrt(1^2 + 6.6246^2) = sqrt(44.885) = 6.6996
    #   P_ideal = 12.2583 * (1 + 6.6996) = 94.385 W per rotor
    # 4 rotors, FM = 0.55:  4 * 94.385 / 0.55 = 686.44 W shaft (= electrical, ideal drive)
    # Duration: 30 m / 2 m/s = 15 s
    p_el, t, _ = Climb(height_m=30.0, rate_ms=2.0).evaluate(_ac())
    assert isclose(p_el, 686.44, rel_tol=REL)
    assert isclose(t, 15.0)


def test_climb_energy_in_mission():
    # E = P * t = 686.44 W * 15 s / 3600 = 2.8602 Wh
    r = run_mission(_ac(), [Climb(height_m=30.0, rate_ms=2.0)])
    assert isclose(r.segments[0].energy_wh, 2.8602, rel_tol=REL)


def test_climb_tends_to_hover_for_zero_climb_rate():
    # Vc -> 0: P = T * sqrt(v_h^2) = T * v_h, i.e. exactly hover power.
    ac = _ac()
    p_hover = Hover(1).evaluate(ac)[0]
    p_climb = Climb(height_m=1.0, rate_ms=1e-6).evaluate(ac)[0]
    assert isclose(p_climb, p_hover, rel_tol=1e-6)


def test_slow_climb_extra_power_is_half_of_t_times_vc():
    # For Vc << v_h a Taylor expansion gives P ~= T*v_h + T*Vc/2:
    # only HALF of the potential-energy rate T*Vc has to be added, because the
    # climb also lowers the induced velocity. Per rotor at Vc = 0.1 m/s:
    #   exact:  12.2583 * (0.05 + sqrt(0.05^2 + 6.6246^2)) - 81.207 = 0.6131 W
    #   approx: 12.2583 * 0.1 / 2 = 0.6129 W
    ac = _ac(fm=1.0)
    vc = 0.1
    t_rotor = ac.weight_n / 4
    extra = (Climb(1.0, vc).evaluate(ac)[0] - Hover(1).evaluate(ac)[0]) / 4
    assert isclose(extra, t_rotor * vc / 2, rel_tol=2e-2)


def test_fast_climb_extra_power_approaches_t_times_vc():
    # For Vc >> v_h:  P -> T*Vc (all power goes into lifting the weight).
    # At Vc = 100 m/s (unphysical, but a clean limit): P/(T*Vc) = 0.5 + sqrt(0.25 + (v_h/Vc)^2)
    #   = 0.5 + sqrt(0.25 + 0.004389) = 1.00436
    ac = _ac(fm=1.0)
    t_rotor = ac.weight_n / 4
    p_rotor = Climb(1.0, 100.0).evaluate(ac)[0] / 4
    assert isclose(p_rotor / (t_rotor * 100.0), 1.00436, rel_tol=1e-4)


def test_climb_electrical_chain():
    # Same climb with the default drive train: eta = 0.85 * 0.95 = 0.8075, avionics 10 W.
    #   P_el = 686.44 / 0.8075 + 10 = 860.07 W
    p_el, _, _ = Climb(30.0, 2.0).evaluate(_ac(ideal_drive=False))
    assert isclose(p_el, 860.07, rel_tol=REL)


# ================================================================ Loiter speed selection
#
# Minimum-power speed for a parabolic polar: V_mp = V_md / 3^(1/4), where CL_mp = sqrt(3 CD0 / k).
# The code flies max(V_mp, 1.2 V_s). At 1.2 V_s the lift coefficient is CL_max / 1.44.
# So the stall margin takes over whenever  sqrt(3 CD0 / k) > CL_max / 1.44.
#
#   V_s = sqrt(2W / (rho S CL_max)) = sqrt(98.0665 / (1.225 * 0.45 * 1.3)) = 11.698 m/s
#   1.2 V_s = 14.038 m/s


def test_loiter_uses_v_mp_when_it_is_above_stall_margin():
    # CD0 = 0.01:  CL_mp = sqrt(0.03 / 0.044210) = 0.8238  <  1.3/1.44 = 0.9028  -> V_mp wins
    #   V_md = sqrt(2W/(rho S)) * (k/CD0)^(1/4) = 13.338 * 1.4500 = 19.340 m/s
    #   V_mp = 19.340 / 1.31607 = 14.696 m/s   (> 14.038)
    # Power: at V_mp the induced drag is 3x the zero-lift drag, so CD = 4 * CD0 = 0.040
    #   D = 0.5 * 1.225 * 14.696^2 * 0.45 * 0.040 = 2.3810 N
    #   P = D V / eta_prop = 2.3810 * 14.696 / 0.65 = 53.83 W
    p_el, _, note = Loiter(600).evaluate(_ac(cd0=0.01))
    assert note == "14.7 m/s"
    assert isclose(p_el, 53.83, rel_tol=REL)


def test_loiter_is_clamped_to_1_2_stall_speed():
    # CD0 = 0.03:  CL_mp = sqrt(0.09 / 0.044210) = 1.4268  >  0.9028  -> clamp active
    #   V_mp = 14.696 * (0.01/0.03)^(1/4) = 11.166 m/s, which is even BELOW V_s (11.698)!
    #   -> loiter at 1.2 V_s = 14.038 m/s
    # Power: CL = 0.9028, CD = 0.03 + 0.044210 * 0.9028^2 = 0.066031
    #   D = 0.5 * 1.225 * 14.038^2 * 0.45 * 0.066031 = 3.5864 N
    #   P = 3.5864 * 14.038 / 0.65 = 77.45 W
    p_el, _, note = Loiter(600).evaluate(_ac(cd0=0.03))
    assert note == "14.0 m/s"
    assert isclose(p_el, 77.45, rel_tol=REL)


def test_v_mp_is_really_the_minimum_power_speed():
    # Independent of the formula: power at V_mp must be lower than 5 % slower or faster.
    ac = _ac(cd0=0.01)
    v_mp = 14.6955
    p = lambda v: cruise_power(ac.weight_n, ac.wing, ac.rho, v, ac.eta_cruise_prop)
    assert p(v_mp) < p(0.95 * v_mp)
    assert p(v_mp) < p(1.05 * v_mp)


def test_loiter_with_explicit_speed_ignores_selection():
    ac = _ac(cd0=0.03)
    p_el, t, note = Loiter(600, speed_ms=18.0).evaluate(ac)
    assert note == "18.0 m/s"
    assert t == 600
    assert isclose(p_el, cruise_power(ac.weight_n, ac.wing, ac.rho, 18.0, ac.eta_cruise_prop))


# ================================================================ max_cruise_range_m
#
# Electric "Breguet" range at the minimum-drag speed (constant mass, ideal drive, no avionics):
#   P = D V / eta_prop  and  D = W / (L/D)  ->  R = E * eta_prop * (L/D)_max / W
#   (L/D)_max = 1 / (2 sqrt(CD0 k)) = 1 / (2 sqrt(0.03 * 0.044210)) = 13.729


def test_max_range_without_vtol_segments():
    # E = 301.92 Wh = 1 086 912 J
    # R = 1 086 912 * 0.65 * 13.729 / 49.0333 = 197.81 km
    r = max_cruise_range_m(_ac(), [])
    assert isclose(r, 197_810, rel_tol=REL)


def test_max_range_after_hover():
    # Hover 60 s: 4 * 81.207 / 0.55 = 590.60 W -> 590.60 * 60 / 3600 = 9.8433 Wh
    # Left: 301.92 - 9.8433 = 292.08 Wh = 1 051 476 J
    # R = 1 051 476 * 0.65 * 13.729 / 49.0333 = 191.37 km
    r = max_cruise_range_m(_ac(), [Hover(60)])
    assert isclose(r, 191_370, rel_tol=REL)


def test_max_range_is_zero_when_vtol_uses_all_energy():
    # 301.92 Wh / 590.60 W = 1840 s of hover; 2000 s leaves nothing -> range clipped to 0.
    assert max_cruise_range_m(_ac(), [Hover(2000)]) == 0.0


def test_max_range_is_consistent_with_run_mission():
    # Flying exactly the computed range must leave (numerically) zero reserve.
    ac = _ac(ideal_drive=False)
    vtol = [Hover(30), Climb(30, 2.0)]
    r = max_cruise_range_m(ac, vtol)
    result = run_mission(ac, vtol + [Cruise(r)])
    assert abs(result.reserve_wh) < 1e-6


def test_max_range_is_best_at_v_md_without_avionics():
    # With no constant power load, minimum drag = maximum range.
    ac = _ac()
    r_md = max_cruise_range_m(ac, [])
    assert r_md > max_cruise_range_m(ac, [], speed_ms=14.0)
    assert r_md > max_cruise_range_m(ac, [], speed_ms=16.0)


def test_avionics_load_shifts_best_range_speed_upwards():
    # With a constant avionics load the true best-range speed is ABOVE V_md (flying faster
    # spends less time powering the avionics). v0.1/v0.2 used V_md and were beaten by 16 m/s;
    # since v0.3 the default speed is found numerically and is at least as good.
    ac = _ac(avionics_power_w=50.0)
    v_md = 14.70   # sqrt(2 W / (rho S)) * (k / CD0)^(1/4) = 13.342 * 1.1018
    assert ac.best_range_speed() > v_md * 1.02
    best = max_cruise_range_m(ac, [])
    for v in (14.7, 16.0, 17.0, 18.0):
        assert best >= max_cruise_range_m(ac, [], speed_ms=v)
