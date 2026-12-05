"""Physics sanity checks: known values, scaling laws and limits."""

from math import isclose, pi, sqrt

import pytest

from tiltlab import Battery, Rotor, Wing, density, hover_power, best_range_speed
from tiltlab.aero import drag, stall_speed
from tiltlab.mission import Aircraft, Climb, Cruise, Hover, run_mission


def test_isa_sea_level_density():
    assert isclose(density(0.0), 1.225, rel_tol=1e-6)


def test_isa_density_at_5000_m():
    # ISA table value: 0.7364 kg/m^3
    assert isclose(density(5000.0), 0.7364, rel_tol=2e-3)


def test_hot_day_lowers_density():
    assert density(0.0, delta_isa_k=20.0) < density(0.0)


def test_altitude_out_of_range():
    with pytest.raises(ValueError):
        density(12_000.0)


def test_hover_power_matches_momentum_theory():
    rotor = Rotor(diameter_m=0.4, figure_of_merit=1.0)
    t, rho = 20.0, 1.225
    expected = t**1.5 / sqrt(2 * rho * pi * 0.2**2)
    assert isclose(hover_power(t, rotor, rho), expected, rel_tol=1e-9)


def test_hover_power_scales_with_thrust_to_the_1_5():
    rotor = Rotor(0.4, 0.6)
    ratio = hover_power(40.0, rotor, 1.225) / hover_power(20.0, rotor, 1.225)
    assert isclose(ratio, 2**1.5, rel_tol=1e-9)


def test_bigger_rotor_needs_less_hover_power():
    assert hover_power(20.0, Rotor(0.5), 1.225) < hover_power(20.0, Rotor(0.3), 1.225)


def test_best_range_speed_is_minimum_drag():
    wing = Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.03)
    w, rho = 51.0, 1.225
    v = best_range_speed(w, wing, rho)
    d = drag(w, wing, rho, v)
    assert d < drag(w, wing, rho, 0.95 * v)
    assert d < drag(w, wing, rho, 1.05 * v)


def test_battery_energy():
    b = Battery(cells_series=6, capacity_ah=10.0, usable_fraction=0.8)
    assert isclose(b.energy_wh, 6 * 3.7 * 10.0)
    assert isclose(b.usable_energy_wh, 0.8 * 6 * 3.7 * 10.0)


def _aircraft(**kw):
    base = dict(
        mass_kg=5.0,
        n_lift_rotors=4,
        lift_rotor=Rotor.from_inches(15, 0.55),
        wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.03, cl_max=1.3),
        battery=Battery(cells_series=6, capacity_ah=16.0, max_c_rate=3.0),
    )
    base.update(kw)
    return Aircraft(**base)


def test_mission_energy_is_sum_of_segments():
    ac = _aircraft()
    r = run_mission(ac, [Hover(60), Cruise(10_000)])
    assert isclose(r.total_energy_wh, sum(s.energy_wh for s in r.segments))
    assert r.reserve_wh > 0


def test_climb_costs_more_than_hover():
    ac = _aircraft()
    p_hover = Hover(1).evaluate(ac)[0]
    p_climb = Climb(10, rate_ms=3.0).evaluate(ac)[0]
    assert p_climb > p_hover


def test_overcurrent_is_flagged():
    ac = _aircraft(battery=Battery(cells_series=6, capacity_ah=4.0, max_c_rate=2.0))
    r = run_mission(ac, [Hover(30)])
    assert not r.feasible
    assert any("OVERCURRENT" in w for w in r.warnings)


def test_cruise_below_stall_is_rejected():
    ac = _aircraft()
    v_stall = stall_speed(ac.weight_n, ac.wing, ac.rho)
    with pytest.raises(ValueError):
        run_mission(ac, [Cruise(1000, speed_ms=0.9 * v_stall)])
