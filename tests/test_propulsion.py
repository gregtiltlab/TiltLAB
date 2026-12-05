"""v0.2 checks: motor model, propeller tables, propulsor chain, mass budget."""

from math import isclose, pi, sqrt
from pathlib import Path

import pytest

from tiltlab import (Battery, Motor, Propeller, Propulsor, Rotor, Wing, hover_power,
                     load_uiuc_performance, load_uiuc_static, static_figure_of_merit)
from tiltlab.mission import Aircraft, Cruise, Hover, run_mission

DATA = Path(__file__).parent / "data"


def _prop(diameter_m=0.381):
    return Propeller("synthetic", diameter_m, load_uiuc_static(DATA / "synthetic_static.txt"),
                     [load_uiuc_performance(DATA / "synthetic_5000.txt", 5000)])


# ---------------------------------------------------------------- motor

def test_motor_back_emf_at_no_load():
    m = Motor(kv_rpm_per_v=500, r_m_ohm=0.1, i0_a=1.0)
    op = m.operating_point(0.0, 5000)
    assert isclose(op.voltage_v, 5000 / 500 + 1.0 * 0.1)   # V = rpm/Kv + I0 R
    assert isclose(op.current_a, 1.0)
    assert op.efficiency == 0.0


def test_motor_torque_constant():
    m = Motor(kv_rpm_per_v=500, r_m_ohm=0.0, i0_a=0.0)
    assert isclose(m.torque_constant_nm_per_a, 60 / (2 * pi * 500))


def test_lossless_motor_is_100_percent():
    m = Motor(kv_rpm_per_v=400, r_m_ohm=0.0, i0_a=0.0)
    assert isclose(m.operating_point(0.5, 6000).efficiency, 1.0)


def test_motor_energy_balance():
    m = Motor(kv_rpm_per_v=400, r_m_ohm=0.08, i0_a=0.7)
    op = m.operating_point(0.6, 6000)
    copper = op.current_a**2 * m.r_m_ohm
    no_load = m.i0_a * 6000 / m.kv_rpm_per_v      # I0 times back-EMF
    assert isclose(op.electrical_power_w, op.shaft_power_w + copper + no_load, rel_tol=1e-9)


# ---------------------------------------------------------------- propeller

def test_loader_skips_comments_and_header():
    st = load_uiuc_static(DATA / "synthetic_static.txt")
    assert st.rpm == [2000.0, 8000.0]


def test_static_operating_point_by_hand():
    prop, rho, t = _prop(), 1.225, 10.0
    op = prop.operating_point(t, 0.0, rho)
    n = sqrt(t / (0.1 * rho * prop.diameter_m**4))       # invert T = CT rho n^2 D^4
    assert isclose(op.rpm, 60 * n, rel_tol=1e-6)
    assert isclose(op.shaft_power_w, 0.05 * rho * n**3 * prop.diameter_m**5, rel_tol=1e-6)


def test_static_fm_matches_momentum_theory():
    prop, rho, t = _prop(), 1.225, 10.0
    op = prop.operating_point(t, 0.0, rho)
    fm_direct = hover_power(t, Rotor(prop.diameter_m, 1.0), rho) / op.shaft_power_w
    assert isclose(op.figure_of_merit, fm_direct, rel_tol=1e-6)
    assert isclose(static_figure_of_merit(0.1, 0.05), 0.1**1.5 / (0.05 * sqrt(pi / 2)))


def test_forward_flight_efficiency_is_jct_over_cp():
    op = _prop().operating_point(5.0, 15.0, 1.225)
    assert isclose(op.efficiency, op.j * op.ct / op.cp, rel_tol=1e-9)
    assert 0.1 < op.j < 0.9


def test_thrust_below_data_range_is_rejected():
    with pytest.raises(ValueError):
        _prop().operating_point(0.01, 30.0, 1.225)


def test_flight_without_performance_data_is_rejected():
    prop = Propeller("static only", 0.381, load_uiuc_static(DATA / "synthetic_static.txt"))
    with pytest.raises(ValueError):
        prop.operating_point(5.0, 10.0, 1.225)


# ---------------------------------------------------------------- propulsor and aircraft

def _motor(**kw):
    return Motor(**{**dict(kv_rpm_per_v=400, r_m_ohm=0.08, i0_a=0.7, mass_kg=0.15), **kw})


def test_propulsor_flags_overvoltage():
    p = Propulsor(_prop(), _motor(kv_rpm_per_v=100))
    op = p.operate(15.0, 0.0, 1.225, supply_voltage_v=22.2)
    assert any(w.startswith("OVERVOLTAGE") for w in op.warnings)


def _ac(**kw):
    base = dict(
        airframe_mass_kg=3.0, payload_kg=0.5, n_lift_rotors=4,
        lift_propulsor=Propulsor(_prop(), _motor()),
        cruise_propulsor=Propulsor(_prop(0.33), _motor(kv_rpm_per_v=600)),
        wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.03, cl_max=1.3),
        battery=Battery(cells_series=6, capacity_ah=10.0, max_c_rate=10.0, mass_kg=1.0),
    )
    base.update(kw)
    return Aircraft(**base)


def test_mass_budget_counts_battery_and_motors():
    ac = _ac()
    assert isclose(ac.total_mass_kg, 3.0 + 0.5 + 1.0 + 5 * 0.15)


def test_heavier_battery_needs_more_hover_power():
    light = Hover(1).evaluate(_ac())[0]
    heavy = Hover(1).evaluate(_ac(battery=Battery(6, 10.0, max_c_rate=10.0, mass_kg=1.5)))[0]
    assert heavy > light


def test_mass_budget_requires_battery_mass():
    with pytest.raises(ValueError):
        _ac(battery=Battery(6, 10.0))


def test_cannot_give_total_mass_and_budget():
    with pytest.raises(ValueError):
        _ac(mass_kg=5.0)


def test_v02_mission_runs():
    r = run_mission(_ac(), [Hover(30), Cruise(5000)])
    assert r.total_energy_wh > 0
    assert "rpm" in r.segments[0].note
