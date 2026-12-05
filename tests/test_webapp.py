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


# ---------------------------------------------------------------- propeller data in the UI layer

from pathlib import Path  # noqa: E402

from webapp.scenario import (SWEEPS, pack_specific_energy, propulsor_spec,  # noqa: E402
                             rpm_from_filename, sweep)

DATA = Path(__file__).parent / "data"


def _data_spec(d_in=15.0, kv=400.0):
    return propulsor_spec(name="synthetic", diameter_in=d_in,
                          static_text=(DATA / "synthetic_static.txt").read_text(),
                          performance=[{"rpm": 5000, "text": (DATA / "synthetic_5000.txt").read_text()}],
                          kv=kv, rm=0.08, i0=0.7, motor_mass_kg=0.15)


def test_rpm_from_uiuc_filename():
    assert rpm_from_filename("apcsp_10x7_2656rd_4018.txt") == 4018
    assert rpm_from_filename("apcsp_10x7_static_2654rd.txt") is None


def test_data_model_matches_core_propulsor():
    s = _s(propulsion_model="data", lift_data=_data_spec(), cruise_data=_data_spec(13.0, 600.0),
           mission=[{"type": "hover", "duration_s": 30}, {"type": "cruise", "distance_m": 5000}])
    r = run_scenario(s, with_band=False)
    assert r.ok, r.error
    ac = build_aircraft(s)
    assert ac.lift_propulsor is not None and ac.lift_rotor is None
    assert isclose(r.segments[0]["power [W]"], ac.vtol_power(0.0)[0])
    assert "rpm" in r.segments[0]["note"]
    assert any("UIUC" in n for n in r.notes)


def test_data_model_requires_files():
    r = run_scenario(_s(propulsion_model="data"), with_band=False)
    assert not r.ok and "no lift propeller data" in r.error
    r = run_scenario(_s(propulsion_model="data", lift_data=propulsor_spec()), with_band=False)
    assert not r.ok and "static" in r.error


# ---------------------------------------------------------------- design sweeps

def test_battery_sweep_keeps_specific_energy_and_reproduces_nominal():
    s = _s()
    e = pack_specific_energy(s)              # 6 * 3.7 * 16 / 1.7 = 208.9 Wh/kg
    assert isclose(e, 6 * 3.7 * 16 / 1.7)
    rows = sweep(s, "battery_mass_kg", [1.7], n_steps=40)
    nominal = run_scenario(s, with_band=False)
    assert isclose(rows[0]["max cruise range [km]"], nominal.totals["max cruise range [km]"],
                   rel_tol=1e-6)


def test_battery_sweep_trade_off():
    # more battery -> more energy, but hover power rises with W^1.5
    rows = sweep(_s(), "battery_mass_kg", [1.0, 2.0, 4.0])
    hp = [r["hover power [W]"] for r in rows]
    assert hp[0] < hp[1] < hp[2]
    m = [r["total mass [kg]"] for r in rows]
    av = DEFAULT_SCENARIO["avionics_power_w"]          # constant, not scaled with weight
    assert isclose((hp[2] - av) / (hp[0] - av), (m[2] / m[0]) ** 1.5, rel_tol=1e-6)  # P ~ W^1.5


def test_cruise_speed_sweep_minimum_is_best_range_speed():
    s = _s()
    v_br = build_aircraft(s).best_range_speed()
    rows = sweep(s, "cruise_speed_ms", [v_br - 1.0, v_br, v_br + 1.0])
    e = [r["energy per km [Wh/km]"] for r in rows]
    assert e[1] < e[0] and e[1] < e[2]


def test_wing_sweep_adds_wing_mass():
    rows = sweep(_s(), "wing_area_m2", [0.45, 0.65], wing_areal_mass_kg_m2=2.0)
    assert isclose(rows[1]["total mass [kg]"] - rows[0]["total mass [kg]"], 0.4)


def test_every_sweep_has_a_lesson():
    assert all(v["lesson"] and v["label"] for v in SWEEPS.values())


def test_sweep_explains_infeasible_points():
    # 0.5 kg battery: 0.5 * 208.9 / 22.2 = 4.7 Ah -> 3C limit 14.1 A, hover needs ~25 A
    row = sweep(_s(), "battery_mass_kg", [0.5])[0]
    assert not row["feasible"] and "C-rate" in row["why not feasible"]
