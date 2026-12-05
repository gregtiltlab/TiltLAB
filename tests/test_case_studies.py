"""Smoke tests and invariants for the worked case studies (case_studies/)."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "case_studies"))

import case_2_delivery as c2  # noqa: E402
import case_3_transition as c3  # noqa: E402
from common import CONFIGS, download_k, group_energy, make  # noqa: E402

from tiltlab.mission import Climb, Hover, Transition, run_mission  # noqa: E402


@pytest.mark.parametrize("cfg", CONFIGS)
def test_study_aircraft_mass_budget(cfg):
    ac = make(cfg)
    assert 5.5 < ac.total_mass_kg < 6.0
    assert ac.configuration == cfg
    assert 0.0 <= ac.download_fraction < 0.2


def test_download_ordering():
    # Vertical tiltwing wing sits parallel to the wake: no download in this model.
    assert download_k("tiltwing") == 0.0
    assert download_k("quadplane") > 0.05 and download_k("tiltrotor") > 0.05


def test_override_changes_only_named_value():
    a, b = make("tiltrotor"), make("tiltrotor", eta_cruise_prop=0.65)
    assert b.eta_cruise_prop == 0.65 and a.eta_cruise_prop == 0.55
    assert a.total_mass_kg == b.total_mass_kg


def test_group_energy_adds_up():
    ac = make("quadplane")
    r = run_mission(ac, [Climb(30, 2.0), Transition("out", 1.5), Hover(30)])
    assert math.isclose(sum(group_energy(r).values()), r.total_energy_wh)


@pytest.mark.parametrize("cfg", ["quadplane", "tiltrotor"])
def test_delivery_energy_split_matches_full_mission(cfg):
    c = c2.coefficients(cfg)
    assert c2.check_split(cfg, c) < 1e-9
    # More hover or more distance always costs more and gives fewer deliveries.
    assert c2.deliveries_per_charge(c, 5, 3) < c2.deliveries_per_charge(c, 5, 1)
    assert c2.deliveries_per_charge(c, 10, 3) < c2.deliveries_per_charge(c, 5, 3)


def test_dropping_payload_lowers_return_energy():
    out = run_mission(make("quadplane"), [Hover(60)]).total_energy_wh
    back = run_mission(make("quadplane", payload_kg=0.0), [Hover(60)]).total_energy_wh
    assert back < out


def test_faster_transition_is_shorter_and_needs_more_peak_power():
    slow = c3.evaluate("quadplane", "out", 0.75)
    fast = c3.evaluate("quadplane", "out", 3.0)
    assert fast["duration_s"] < slow["duration_s"]
    assert fast["peak_w"] > slow["peak_w"]
    assert fast["energy_wh"] < slow["energy_wh"]


def test_transition_cheaper_than_hovering_same_time():
    r = c3.evaluate("tiltrotor", "out", 1.5)
    assert r["energy_wh"] < r["hover_w"] * r["duration_s"] / 3600
