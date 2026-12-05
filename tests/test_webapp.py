"""Web UI prototype: the scenario layer (webapp/scenario.py). Streamlit is not needed here."""

import copy
from math import isclose

import pytest

from tiltlab.mission import Climb, Cruise, Hover, Transition, run_mission
from webapp.scenario import (DEFAULT_SCENARIO, UNCERTAINTY, build_aircraft, build_mission,
                             run_scenario, varied)


def _s(**kw):
    s = copy.deepcopy(DEFAULT_SCENARIO)
    s.update(kw)
    return s


def test_default_scenario_matches_core_api():
    # The UI must give exactly what the Python API gives for the same inputs
    s = _s()
    r = run_scenario(s, with_band=False)
    core = run_mission(build_aircraft(s), build_mission(s))
    assert r.ok
    assert isclose(r.totals["energy [Wh]"], core.total_energy_wh)
    assert [seg["segment"] for seg in r.segments] == [g["name"] for g in s["mission"]]


def test_mission_builder_types():
    segs = build_mission(_s(mission=[
        {"type": "hover", "duration_s": 10},
        {"type": "climb", "height_m": 20, "rate_ms": 2},
        {"type": "transition", "direction": "in", "accel_ms2": 1.0},
        {"type": "cruise", "distance_m": 1000},
    ]))
    assert [type(g) for g in segs] == [Hover, Climb, Transition, Cruise]
    assert segs[2].direction == "in" and segs[3].speed_ms is None


@pytest.mark.parametrize("cfg", ["quadplane", "tiltrotor", "tiltwing"])
def test_all_configurations_run(cfg):
    s = _s(configuration=cfg)
    for seg in s["mission"]:
        seg["n_steps"] = 8
    r = run_scenario(s)
    assert r.ok, r.error
    assert len(r.transitions) == 2
    assert set(r.band) == {"pess", "opt"}


def test_band_brackets_nominal():
    r = run_scenario(_s())
    lo, mid, hi = (r.band["pess"]["energy [Wh]"], r.totals["energy [Wh]"],
                   r.band["opt"]["energy [Wh]"])
    assert hi < mid < lo
    assert r.band["pess"]["max cruise range [km]"] < r.totals["max cruise range [km]"] \
        < r.band["opt"]["max cruise range [km]"]


def test_varied_moves_every_uncertain_input():
    s = _s()
    p = varied(s, "pess")
    assert isclose(p["figure_of_merit"], s["figure_of_merit"] + UNCERTAINTY["figure_of_merit"]["pess"])
    assert isclose(p["cd0"], s["cd0"] * UNCERTAINTY["cd0"]["pess"])
    assert s["cd0"] == DEFAULT_SCENARIO["cd0"]          # original untouched


def test_mass_budget_mode():
    r = run_scenario(_s(mass_mode="budget", airframe_mass_kg=3.0, payload_kg=0.5,
                        battery_mass_kg=1.7), with_band=False)
    assert r.ok and isclose(r.aircraft["total mass [kg]"], 5.2)


def test_bad_input_is_reported_not_raised():
    r = run_scenario(_s(mission=[]))
    assert not r.ok and "no segments" in r.error
    r = run_scenario(_s(mission=[{"type": "cruise", "distance_m": 1000, "speed_ms": 5.0}]))
    assert not r.ok and "stall" in r.error


def test_notes_flag_tiltwing_guesses():
    notes = run_scenario(_s(configuration="tiltwing", mission=[{"type": "hover", "duration_s": 5}]),
                         with_band=False).notes
    assert any("NOT VALIDATED" in n for n in notes)
    assert any("Tiltwing" in n for n in notes)
