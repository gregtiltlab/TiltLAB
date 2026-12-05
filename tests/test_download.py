"""Hand checks for the hover download model (tiltlab/download.py)."""

from math import exp, pi

import pytest

from tiltlab import Battery, Rotor, Wing
from tiltlab.download import (LAMBDA_STAGNATION, Obstruction, circle_rectangle_overlap, download_fraction,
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


def test_dynamic_method_by_hand_at_disk_plane():
    # At z = 0: kappa = 1, no contraction. Strip 0.1 x 0.2 m fully inside a D = 1 m disk, cd = 1.5:
    # k = 1.5 * 0.02 / (4 * pi * 0.25) = 0.009549
    ob = Obstruction(-0.05, 0.05, -0.1, 0.1, z_m=0.0, cd=1.5)
    assert download_fraction(1.0, [ob], method="dynamic") == pytest.approx(0.03 / pi, rel=1e-6)


def test_stagnation_method_by_hand():
    # k = lambda * cd * A / A_disk = 0.69 * 1.5 * 0.02 / (pi * 0.25), independent of depth
    # while the strip stays inside the contracted wake
    expected = LAMBDA_STAGNATION * 1.5 * 0.02 / (pi * 0.25)
    for z in (0.0, 0.2, 1.0):
        ob = Obstruction(-0.05, 0.05, -0.1, 0.1, z_m=z, cd=1.5)
        assert download_fraction(1.0, [ob]) == pytest.approx(expected, rel=1e-6)


def test_stagnation_band_across_wake_falls_with_depth():
    # Felker & Light (1986): a wing through the wake centre gets LESS download further down,
    # because the wake contracts while its total head stays the same.
    ks = [download_fraction(1.0, [Obstruction(-2, 2, -0.1, 0.1, z_m=z)]) for z in (0.1, 0.2, 0.33)]
    assert ks[0] > ks[1] > ks[2]


def test_dynamic_central_strip_grows_with_depth():
    near = Obstruction(-0.05, 0.05, -0.1, 0.1, z_m=0.05)
    far = Obstruction(-0.05, 0.05, -0.1, 0.1, z_m=0.5)
    assert download_fraction(1.0, [far], method="dynamic") > download_fraction(1.0, [near], method="dynamic")


def test_xv15_calibration_point():
    # Jordan et al. (1986): XV-15, R = 12.5 ft, chord 5.25 ft, wing 4.67 ft below, flap 0: 13.2 %
    ft = 0.3048
    r, c = 12.5 * ft, 5.25 * ft
    wing = Obstruction(0.0, 3 * r, -c / 2, c / 2, z_m=4.67 * ft, cd=1.69)
    assert download_fraction(2 * r, [wing]) == pytest.approx(0.132, abs=0.002)


def test_unknown_method_rejected():
    with pytest.raises(ValueError):
        download_fraction(1.0, [Obstruction(0, 1, 0, 1, 0.1)], method="magic")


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
