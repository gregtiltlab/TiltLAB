"""Checks for the helper formulas in validation/run_validation.py (hand-checkable)."""

import sys
from math import pi, sqrt
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "validation"))

import run_validation as rv  # noqa: E402
from tiltlab import Motor  # noqa: E402
from tiltlab.atmosphere import G  # noqa: E402


def test_ideal_hover_power_by_hand():
    # 1 kg on one 0.3 m rotor: T = 9.80665 N, A = pi*0.15^2 = 0.070686 m^2
    t, a = 9.80665, pi * 0.15**2
    expected = t**1.5 / sqrt(2 * 1.225 * a)          # = 73.8 W
    assert rv.ideal_hover_power(1.0, 1, 0.3, rho=1.225) == pytest.approx(expected)
    assert expected == pytest.approx(73.8, abs=0.1)


def test_ideal_hover_power_splits_over_rotors():
    # n rotors carrying W share T = W/n: total power scales as n * (W/n)^1.5 = W^1.5 / sqrt(n)
    p1 = rv.ideal_hover_power(4.0, 1, 0.3)
    p4 = rv.ideal_hover_power(4.0, 4, 0.3)
    assert p4 == pytest.approx(p1 / 2.0)


def test_reverse_motor_model_round_trip():
    """Forward Drela model -> battery power -> reverse solve must give back the shaft power."""
    motor = Motor(kv_rpm_per_v=700, r_m_ohm=0.092, i0_a=0.3)
    op = motor.operating_point(torque_nm=0.12, rpm=5000)
    eta_esc = 0.95
    p_batt = op.electrical_power_w / eta_esc
    assert rv.implied_shaft_power(p_batt, 5000, motor, eta_esc) == pytest.approx(op.shaft_power_w, rel=1e-9)


def test_implied_cd0_reproduces_claimed_endurance():
    for case in rv.ENDURANCE_CASES:
        cd0 = rv.implied_cd0(case)
        t, _, _ = rv.predicted_endurance_min(case, cd0)
        assert t == pytest.approx(case.endurance_min, rel=1e-4)


def test_lift_to_drag_times_efficiency_identity():
    # (L/D)*eta = W V / P: DeltaQuad Evo numbers, 8.8 kg at 16.54 m/s and 194 W
    assert 8.8 * G * 16.54 / 194.0 == pytest.approx(7.36, abs=0.01)


def test_report_runs(capsys):
    rv.main()
    out = capsys.readouterr().out
    assert "T-Motor" in out and "DeltaQuad" in out
