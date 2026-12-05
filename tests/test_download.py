"""Hand checks for the hover download model (tiltlab/download.py)."""

from math import exp, pi

import pytest

from tiltlab import Battery, Rotor, Wing
from tiltlab.download import (Obstruction, circle_rectangle_overlap, download_fraction,
                              hover_power_factor, thrust_factor, wake_radius_ratio,
                              wake_velocity_ratio)
from tiltlab.mission import Aircraft


def test_wake_velocity_limits_match_momentum_theory():
    # disk: v = v_h; far wake: v = 2 v_h
    assert wake_velocity_ratio(0.0) == pytest.approx(1.0)
    assert wake_velocity_ratio(50.0) == pytest.approx(2.0)
    # one radius below the disk: 2 - exp(-1.19706) = 1.698
    assert wake_velocity_ratio(1.0) == pytest.approx(2.0 - exp(-1.19706))


def test_wake_contraction_conserves_mass_flow():
    for z in (0.0, 0.3, 1.0, 3.0):
        assert wake_velocity_ratio(z) * wake_radius_ratio(z) ** 2 == pytest.approx(1.0)
    assert wake_radius_ratio(50.0) == pytest.approx(0.7071, abs=1e-4)


def test_overlap_whole_circle():
    assert circle_rectangle_overlap(1.0, -2, 2, -2, 2) == pytest.approx(pi, rel=1e-3)


def test_overlap_half_circle():
    assert circle_rectangle_overlap(1.0, 0, 2, -2, 2) == pytest.approx(pi / 2, rel=1e-3)


def test_overlap_rectangle_inside():
    assert circle_rectangle_overlap(1.0, -0.2, 0.3, -0.1, 0.1) == pytest.approx(0.1, rel=1e-6)


def test_overlap_outside_is_zero():
    assert circle_rectangle_overlap(1.0, 1.5, 2.0, -1, 1) == 0.0


def test_download_fraction_by_hand_at_disk_plane():
    # At z = 0: kappa = 1, no contraction. Strip 0.1 x 0.2 m fully inside a D = 1 m disk, cd = 1.5:
    # k = 1.5 * 0.02 / (4 * pi * 0.25) = 0.009549
    ob = Obstruction(-0.05, 0.05, -0.1, 0.1, z_m=0.0, cd=1.5)
    assert download_fraction(1.0, [ob]) == pytest.approx(0.03 / pi, rel=1e-6)


def test_download_grows_with_depth_for_central_strip():
    near = Obstruction(-0.05, 0.05, -0.1, 0.1, z_m=0.05)
    far = Obstruction(-0.05, 0.05, -0.1, 0.1, z_m=0.5)
    assert download_fraction(1.0, [far]) > download_fraction(1.0, [near])


def test_factors():
    assert thrust_factor(0.1) == pytest.approx(1 / 0.9)
    assert hover_power_factor(0.1) == pytest.approx((1 / 0.9) ** 1.5)
    with pytest.raises(ValueError):
        thrust_factor(1.0)


def _aircraft(k):
    return Aircraft(mass_kg=5.0, n_lift_rotors=4, lift_rotor=Rotor.from_inches(15),
                    wing=Wing(area_m2=0.5, aspect_ratio=8, cd0=0.03),
                    battery=Battery(cells_series=6, capacity_ah=10), avionics_power_w=0.0,
                    download_fraction=k)


def test_aircraft_hover_power_scales_with_download():
    p0 = _aircraft(0.0).vtol_power(0.0)[0]
    p1 = _aircraft(0.1).vtol_power(0.0)[0]
    assert p1 / p0 == pytest.approx(hover_power_factor(0.1))


def test_aircraft_default_has_no_download():
    assert _aircraft(0.0).hover_shaft_power() == pytest.approx(
        Aircraft(mass_kg=5.0, n_lift_rotors=4, lift_rotor=Rotor.from_inches(15),
                 wing=Wing(area_m2=0.5, aspect_ratio=8, cd0=0.03),
                 battery=Battery(cells_series=6, capacity_ah=10)).hover_shaft_power())


def test_aircraft_rejects_bad_download():
    with pytest.raises(ValueError):
        _aircraft(1.0)
