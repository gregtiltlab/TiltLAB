"""Scenario layer between the web UI and the TiltLab core (prototype, v1.0 direction).

A scenario is a plain dict (JSON-friendly) describing aircraft and mission. `run_scenario`
builds the TiltLab objects, runs the mission and returns plain data for display. No Streamlit
import here, so everything is testable without the UI. The core package is not modified.

Uncertainty: besides the nominal result, the mission is re-run with pessimistic and optimistic
values of the three least-certain inputs (figure of merit, zero-lift drag, cruise propeller
efficiency). This is a SENSITIVITY band from documented ranges, not a statistical confidence
interval (see UNCERTAINTY below and docs/physics-model.md).
"""

from __future__ import annotations

import copy
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path

from tiltlab import (Battery, Motor, Propeller, Propulsor, Rotor, Wing, load_uiuc_performance,
                     load_uiuc_static)
from tiltlab.aero import min_drag_speed, stall_speed
from tiltlab.mission import (Aircraft, Climb, Cruise, Hover, Loiter, Transition,
                             max_cruise_range_m, run_mission)
from tiltlab.transition import transition_profile

DEFAULT_SCENARIO: dict = {
    "configuration": "quadplane",
    "mass_mode": "total",             # "total" or "budget"
    "mass_kg": 5.2,
    "airframe_mass_kg": 3.0,
    "payload_kg": 0.5,
    "battery_mass_kg": 1.7,
    "n_rotors": 4,
    "rotor_diameter_in": 15.0,
    "figure_of_merit": 0.55,
    "tip_speed_ms": 100.0,
    "cruise_prop_diameter_in": 13.0,  # quadplane only
    "cruise_prop_fm": 0.5,
    "wing_area_m2": 0.45,
    "aspect_ratio": 9.0,
    "cd0": 0.030,
    "oswald": 0.8,
    "cl_max": 1.3,
    "cells_series": 6,
    "capacity_ah": 16.0,
    "cell_nominal_v": 3.7,
    "usable_fraction": 0.85,
    "max_c_rate": 3.0,
    "eta_cruise_prop": 0.65,
    "eta_motor": 0.85,
    "eta_esc": 0.95,
    "avionics_power_w": 10.0,
    "altitude_m": 0.0,
    "delta_isa_k": 0.0,
    "download_fraction": 0.0,
    # Propulsion model: "simple" (FM + constant efficiencies, v0.1) or "data" (UIUC propeller
    # files + motor model, v0.2). With "data", lift_data (and cruise_data for a quadplane) hold
    # the file texts and motor constants; see propulsor_spec() for the fields.
    "propulsion_model": "simple",
    "lift_data": None,
    "cruise_data": None,
    "mission": [
        {"type": "climb", "name": "Take-off climb", "height_m": 30.0, "rate_ms": 2.0},
        {"type": "transition", "name": "Transition out", "direction": "out", "accel_ms2": 1.5},
        {"type": "cruise", "name": "Cruise out", "distance_m": 15000.0, "speed_ms": None},
        {"type": "loiter", "name": "Survey loiter", "duration_s": 1200.0, "speed_ms": None},
        {"type": "cruise", "name": "Cruise back", "distance_m": 15000.0, "speed_ms": None},
        {"type": "transition", "name": "Transition in", "direction": "in", "accel_ms2": 1.5},
        {"type": "hover", "name": "Landing hover", "duration_s": 45.0},
    ],
}

SEGMENT_TYPES = ("hover", "climb", "transition", "cruise", "loiter")

# Pessimistic / optimistic variations, with where the range comes from.
UNCERTAINTY = {
    "figure_of_merit": dict(pess=-0.05, opt=+0.05, kind="add",
                            why="FM 0.5-0.7 for small propellers (physics-model.md 2); the first "
                                "validation found hover power underestimated by 10-20 %"),
    "cd0": dict(pess=1.30, opt=0.90, kind="mul",
                why="VTOL hardware adds about 30-35 % to C_D0 (physics-model.md 5.1)"),
    "eta_cruise_prop": dict(pess=-0.05, opt=+0.05, kind="add",
                            why="GUESS: constant propeller efficiency is a rough average"),
}


def _segment(spec: dict):
    t = spec["type"]
    name = spec.get("name") or t.capitalize()
    if t == "hover":
        return Hover(float(spec["duration_s"]), name=name)
    if t == "climb":
        return Climb(float(spec["height_m"]), float(spec.get("rate_ms", 2.0)), name=name)
    if t == "transition":
        return Transition(spec.get("direction", "out"), float(spec.get("accel_ms2", 1.5)),
                          name=name, n_steps=int(spec.get("n_steps", 30)))
    if t == "cruise":
        v = spec.get("speed_ms")
        return Cruise(float(spec["distance_m"]), float(v) if v else None, name=name)
    if t == "loiter":
        v = spec.get("speed_ms")
        return Loiter(float(spec["duration_s"]), float(v) if v else None, name=name)
    raise ValueError(f"unknown segment type {t!r}; use one of {SEGMENT_TYPES}")


def propulsor_spec(name="propeller", diameter_in=15.0, static_text="", performance=None,
                   kv=400.0, rm=0.08, i0=0.7, max_current=None, motor_mass_kg=None,
                   eta_esc=0.95) -> dict:
    """JSON-friendly description of a propulsor. performance: list of {"rpm": .., "text": ..}."""
    return {"name": name, "diameter_in": diameter_in, "static_text": static_text,
            "performance": performance or [], "kv": kv, "rm": rm, "i0": i0,
            "max_current": max_current, "motor_mass_kg": motor_mass_kg, "eta_esc": eta_esc}


def rpm_from_filename(filename: str) -> float | None:
    """UIUC wind-tunnel files end in _<rpm>.txt, e.g. apcsp_10x7_2656rd_4018.txt -> 4018."""
    m = re.search(r"_(\d{3,5})\.txt$", filename)
    return float(m.group(1)) if m else None


def _load_text(loader, text: str, *args):
    """The core loaders read files; write the uploaded text to a temporary file first."""
    with tempfile.TemporaryDirectory() as d:
        f = Path(d) / "uiuc.txt"
        f.write_text(text)
        return loader(f, *args)


def build_propulsor(spec: dict) -> Propulsor:
    if not spec.get("static_text"):
        raise ValueError(f"{spec.get('name', 'propeller')}: no static UIUC file loaded")
    static = _load_text(load_uiuc_static, spec["static_text"])
    perf = [_load_text(load_uiuc_performance, p["text"], float(p["rpm"]))
            for p in spec.get("performance", [])]
    prop = Propeller.from_inches(spec["name"], float(spec["diameter_in"]), static, perf)
    mc = spec.get("max_current")
    mm = spec.get("motor_mass_kg")
    motor = Motor(float(spec["kv"]), float(spec["rm"]), float(spec["i0"]),
                  max_current_a=float(mc) if mc else None, mass_kg=float(mm) if mm else None)
    return Propulsor(prop, motor, float(spec.get("eta_esc", 0.95)))


def build_aircraft(s: dict) -> Aircraft:
    cfg = s["configuration"]
    battery = Battery(int(s["cells_series"]), float(s["capacity_ah"]),
                      cell_nominal_v=float(s["cell_nominal_v"]),
                      usable_fraction=float(s["usable_fraction"]),
                      max_c_rate=float(s["max_c_rate"]),
                      mass_kg=float(s["battery_mass_kg"]) if s["mass_mode"] == "budget" else None)
    mass = (dict(mass_kg=float(s["mass_kg"])) if s["mass_mode"] == "total" else
            dict(airframe_mass_kg=float(s["airframe_mass_kg"]), payload_kg=float(s["payload_kg"])))
    rotor = Rotor.from_inches(float(s["rotor_diameter_in"]), float(s["figure_of_merit"]))
    rotor.tip_speed_ms = float(s["tip_speed_ms"])
    cruise_rotor = None
    if cfg == "quadplane" and s.get("cruise_prop_diameter_in"):
        cruise_rotor = Rotor.from_inches(float(s["cruise_prop_diameter_in"]),
                                         float(s["cruise_prop_fm"]))
    props = {}
    if s.get("propulsion_model") == "data":
        if not s.get("lift_data"):
            raise ValueError("propeller-data model chosen but no lift propeller data loaded")
        props["lift_propulsor"] = build_propulsor(s["lift_data"])
        if cfg == "quadplane":
            if not s.get("cruise_data"):
                raise ValueError("quadplane with propeller data needs cruise propeller data too")
            props["cruise_propulsor"] = build_propulsor(s["cruise_data"])
        rotor = None
    return Aircraft(
        configuration=cfg, **mass, **props,
        n_lift_rotors=int(s["n_rotors"]), lift_rotor=rotor, cruise_rotor=cruise_rotor,
        wing=Wing(float(s["wing_area_m2"]), float(s["aspect_ratio"]), float(s["cd0"]),
                  float(s["oswald"]), float(s["cl_max"])),
        battery=battery,
        eta_cruise_prop=float(s["eta_cruise_prop"]), eta_motor=float(s["eta_motor"]),
        eta_esc=float(s["eta_esc"]), avionics_power_w=float(s["avionics_power_w"]),
        altitude_m=float(s["altitude_m"]), delta_isa_k=float(s["delta_isa_k"]),
        download_fraction=float(s.get("download_fraction", 0.0)),
    )


def build_mission(s: dict) -> list:
    if not s["mission"]:
        raise ValueError("the mission has no segments")
    return [_segment(seg) for seg in s["mission"]]


def varied(s: dict, case: str) -> dict:
    """Copy of the scenario with every UNCERTAINTY input moved to its `case` ('pess'/'opt')."""
    out = copy.deepcopy(s)
    for key, u in UNCERTAINTY.items():
        v = float(s[key])
        out[key] = v + u[case] if u["kind"] == "add" else v * u[case]
    out["figure_of_merit"] = min(max(out["figure_of_merit"], 0.05), 1.0)
    out["eta_cruise_prop"] = min(max(out["eta_cruise_prop"], 0.05), 1.0)
    return out


@dataclass
class ScenarioResult:
    ok: bool
    error: str | None
    aircraft: dict
    segments: list[dict]
    totals: dict
    warnings: list[str]
    band: dict
    transitions: list[dict]
    notes: list[str]


def _run_core(s: dict):
    ac = build_aircraft(s)
    segs = build_mission(s)
    res = run_mission(ac, segs)
    vtol = [g for g in segs if not isinstance(g, (Cruise, Loiter))]
    try:
        rng = max_cruise_range_m(ac, vtol)
    except ValueError:
        rng = float("nan")
    return ac, segs, res, rng


def model_notes(s: dict) -> list[str]:
    """Plain-language list of what is temporary, guessed or unvalidated for this scenario."""
    notes = ["NOT VALIDATED: low-fidelity conceptual-design models. Do not use for flight-safety "
             "decisions."]
    if s.get("propulsion_model") == "data":
        notes += [
            "Propulsion: measured UIUC propeller data + first-order motor model (Kv, R_m, I_0). "
            "TEMPORARY: nearest-RPM wind-tunnel table (no interpolation between RPMs), constant "
            "I_0, R_m and ESC efficiency; voltage check uses the NOMINAL pack voltage (optimistic).",
            "Uncertainty band: the figure-of-merit and propeller-efficiency variations do not apply "
            "to propellers described by data; only the C_D0 variation acts.",
            "Transition with data: axial data + momentum-theory correction for the in-plane flow "
            "(physics-model.md 6.6).",
        ]
    else:
        notes.append("Rotors: momentum theory with a fixed figure of merit (v0.1 model), "
                     "constant motor, ESC and propeller efficiencies.")
    notes += [
        "Battery: constant voltage, no sag or temperature effects.",
        "Transition: quasi-steady force balance, constant altitude, no pitch dynamics or tilt-rate limit.",
        f"GUESS: blade tip speed {s['tip_speed_ms']:.0f} m/s (only affects the transition, slightly).",
    ]
    if s["configuration"] != "quadplane":
        notes.append("Tilting rotors also propel in cruise; eta_cruise_prop should reflect a large "
                     "hover rotor used as a propeller (usually worse than a dedicated cruise prop).")
    if s["configuration"] == "tiltwing":
        notes.append("Tiltwing: simple stall model (linear lift, then flat plate), no flaps; GUESS wing "
                     "0.5 R behind the rotors; the acceleration may vary up to 2x the request.")
    if float(s.get("download_fraction", 0.0)) > 0:
        notes.append("Download: applied in hover and climb only, not in the transition.")
    return notes


def run_scenario(s: dict, with_band: bool = True) -> ScenarioResult:
    try:
        ac, segs, res, rng = _run_core(s)
    except (ValueError, KeyError, TypeError) as e:
        return ScenarioResult(False, str(e), {}, [], {}, [], {}, [], model_notes(s))
    w, rho = ac.weight_n, ac.rho
    try:
        v_br, v_be = ac.best_range_speed(), ac.best_endurance_speed()
    except ValueError:
        v_br = v_be = float("nan")
    aircraft = {
        "total mass [kg]": ac.total_mass_kg,
        "weight [N]": w,
        "stall speed V_s [m/s]": stall_speed(w, ac.wing, rho),
        "min-drag speed V_md [m/s]": min_drag_speed(w, ac.wing, rho),
        "best-range speed [m/s]": v_br,
        "best-endurance speed [m/s]": v_be,
        "usable energy [Wh]": ac.battery.usable_energy_wh,
        "battery max current [A]": ac.battery.max_current_a,
    }
    segments = [{"segment": r.name, "time [s]": r.duration_s, "power [W]": r.electrical_power_w,
                 "current [A]": r.current_a, "energy [Wh]": r.energy_wh, "note": r.note}
                for r in res.segments]
    total_time = sum(r.duration_s for r in res.segments)
    totals = {"energy [Wh]": res.total_energy_wh, "usable [Wh]": res.usable_energy_wh,
              "reserve [Wh]": res.reserve_wh, "reserve [%]": 100 * res.reserve_fraction,
              "flight time [min]": total_time / 60.0, "feasible": res.feasible,
              "max cruise range [km]": rng / 1000.0}
    transitions = []
    for spec, seg in zip(s["mission"], segs):
        if isinstance(seg, Transition):
            prof = transition_profile(ac, seg.direction, seg.accel_ms2, seg.v_end_ms, seg.n_steps)
            transitions.append({"name": seg.name, "direction": seg.direction,
                                "points": [{"speed [m/s]": p.speed_ms, "tilt [deg]": p.tilt_deg,
                                            "power [W]": p.power_w, "wing lift [N]": p.wing_lift_n,
                                            "rotor thrust [N]": p.rotor_thrust_n}
                                           for p in prof.points],
                                "max tilt rate [deg/s]": prof.max_tilt_rate_deg_s})
    band = {}
    if with_band:
        for case in ("pess", "opt"):
            try:
                _, _, r2, rng2 = _run_core(varied(s, case))
                band[case] = {"energy [Wh]": r2.total_energy_wh, "reserve [Wh]": r2.reserve_wh,
                              "reserve [%]": 100 * r2.reserve_fraction, "feasible": r2.feasible,
                              "max cruise range [km]": rng2 / 1000.0}
            except ValueError as e:
                band[case] = {"error": str(e)}
    return ScenarioResult(True, None, aircraft, segments, totals, list(res.warnings), band,
                          transitions, model_notes(s))


# ---------------------------------------------------------------- design sweeps

SWEEPS = {
    "battery_mass_kg": dict(
        label="Battery mass [kg]",
        lesson="A heavier battery stores more energy, but every extra kilogram must also be lifted "
               "in hover, where power grows with W^1.5. Range first rises, then flattens and can "
               "even fall: past some point the battery mostly carries itself."),
    "wing_area_m2": dict(
        label="Wing area [m²]",
        lesson="A bigger wing lowers the stall speed and the induced drag, but adds zero-lift drag "
               "(C_D0 is referred to S, so ½ρV²S·C_D0 grows with S) and, if you give a wing areal "
               "mass, also weight. The best-range speed drops as S grows, so cruise takes longer."),
    "rotor_diameter_in": dict(
        label="Lift rotor diameter [in]",
        lesson="Larger rotors lower the disk loading T/A, so hover power drops roughly with 1/D "
               "(P_ideal = T^1.5 / √(2ρA)). The model does not add the extra drag and mass of larger "
               "rotors and booms in cruise; judge that yourself. Simple propulsion model only."),
    "cruise_speed_ms": dict(
        label="Cruise speed [m/s]",
        lesson="Energy per kilometre is P/V. At low speed induced drag dominates, at high speed "
               "zero-lift drag. The minimum lies at the best-range speed, slightly above the "
               "minimum-drag speed V_md when avionics draw constant power."),
}


def _with_battery_mass(s: dict, m_bat: float, specific_energy_wh_kg: float) -> dict:
    """Scenario with battery mass m_bat; capacity follows from the pack specific energy."""
    out = copy.deepcopy(s)
    if out["mass_mode"] == "total":                     # convert: everything else = airframe
        out["airframe_mass_kg"] = float(s["mass_kg"]) - float(s["battery_mass_kg"])
        out["payload_kg"] = 0.0
        out["mass_mode"] = "budget"
    out["battery_mass_kg"] = m_bat
    v_pack = int(out["cells_series"]) * float(out["cell_nominal_v"])
    out["capacity_ah"] = m_bat * specific_energy_wh_kg / v_pack
    return out


def pack_specific_energy(s: dict) -> float:
    """Pack specific energy [Wh/kg] implied by the scenario's capacity, voltage and battery mass."""
    return (int(s["cells_series"]) * float(s["cell_nominal_v"]) * float(s["capacity_ah"])
            / float(s["battery_mass_kg"]))


def sweep(s: dict, param: str, values: list[float], specific_energy_wh_kg: float | None = None,
          wing_areal_mass_kg_m2: float = 0.0, n_steps: int = 15) -> list[dict]:
    """Run the scenario for each value of one design parameter. Returns one row per value.

    battery_mass_kg: capacity = mass * specific energy / pack voltage (mass budget mode); the
    specific energy defaults to the one implied by the scenario (pack_specific_energy).
    wing_area_m2: airframe mass changes by wing_areal_mass * (S - S_0) (0 = wing mass ignored).
    cruise_speed_ms: power and energy per km in level flight only (no mission run).
    """
    if param not in SWEEPS:
        raise ValueError(f"unknown sweep parameter {param!r}")
    if specific_energy_wh_kg is None:
        specific_energy_wh_kg = pack_specific_energy(s)
    base = copy.deepcopy(s)
    for seg in base["mission"]:
        if seg["type"] == "transition":
            seg["n_steps"] = n_steps
    rows = []
    for x in values:
        row = {"x": float(x)}
        try:
            if param == "cruise_speed_ms":
                ac = build_aircraft(base)
                p = ac.forward_power(float(x))[0]
                row.update({"power [W]": p, "energy per km [Wh/km]": p / float(x) / 3.6})
                rows.append(row)
                continue
            sx = copy.deepcopy(base)
            if param == "battery_mass_kg":
                sx = _with_battery_mass(base, float(x), specific_energy_wh_kg)
            elif param == "wing_area_m2":
                dm = wing_areal_mass_kg_m2 * (float(x) - float(base["wing_area_m2"]))
                sx["wing_area_m2"] = float(x)
                key = "mass_kg" if sx["mass_mode"] == "total" else "airframe_mass_kg"
                sx[key] = float(sx[key]) + dm
            elif param == "rotor_diameter_in":
                sx["rotor_diameter_in"] = float(x)
            ac, segs, res, rng = _run_core(sx)
            hover = ac.vtol_power(0.0)[0]
            why = []
            for w in res.warnings:
                if w.startswith("OVERVOLTAGE"):
                    why.append("motor needs more voltage than the battery gives")
                elif w.startswith("OVERCURRENT motor"):
                    why.append("motor current limit")
                elif w.startswith("OVERCURRENT"):
                    why.append("battery C-rate (current) limit")
            if res.reserve_wh < 0:
                why.insert(0, "not enough energy")
            row.update({"max cruise range [km]": rng / 1000.0, "reserve [%]": 100 * res.reserve_fraction,
                        "mission energy [Wh]": res.total_energy_wh, "hover power [W]": hover,
                        "total mass [kg]": ac.total_mass_kg, "feasible": res.feasible,
                        "why not feasible": ", ".join(dict.fromkeys(why))})
        except ValueError as e:
            row["error"] = str(e)
        rows.append(row)
    return rows
