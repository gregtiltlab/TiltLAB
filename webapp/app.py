"""TiltLab web interface: PROTOTYPE (v1.0 direction).

Run:   pip install -e ".[web]"
       streamlit run webapp/app.py

Everything runs locally in your browser session; nothing is uploaded or stored. All physics is
in the `tiltlab` package; the calculations for this page are in webapp/scenario.py.
"""

from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

import streamlit as st

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # run without installing
from webapp.scenario import (DEFAULT_SCENARIO, SEGMENT_TYPES, UNCERTAINTY,  # noqa: E402
                             propulsor_spec, rpm_from_filename, run_scenario)

SERIES = "#257de0"     # single-series colour (validated reference palette, slot 1)
SEGMENT_COLUMNS = ["type", "name", "duration_s", "height_m", "rate_ms", "distance_m",
                   "speed_ms", "direction", "accel_ms2"]

st.set_page_config(page_title="TiltLab", layout="wide")


@st.cache_data(show_spinner="Computing mission...")
def compute(scenario_json: str):
    return run_scenario(json.loads(scenario_json))


def num(label, key, s, **kw):
    s[key] = st.number_input(label, value=float(s[key]), key=key, **kw)


def propulsor_inputs(title: str, slot: str, s: dict, default_d: float):
    """Upload UIUC files and enter motor constants; stores a propulsor_spec in s[slot]."""
    spec = s.get(slot) or propulsor_spec(name=title, diameter_in=default_d)
    st.markdown(f"**{title}**")
    st.caption("UIUC Propeller Database files (not bundled; download them from "
               "m-selig.ae.illinois.edu/props/propDB.html).")
    f_static = st.file_uploader("Static file (*_static_*.txt)", type="txt", key=f"{slot}_static")
    if f_static is not None:
        spec["static_text"] = f_static.getvalue().decode("utf-8", "replace")
        spec["name"] = f_static.name.split("_static")[0]
    f_perf = st.file_uploader("Wind-tunnel files (*_<rpm>.txt), for climb/cruise", type="txt",
                              accept_multiple_files=True, key=f"{slot}_perf")
    if f_perf:
        spec["performance"] = []
        for f in f_perf:
            rpm = rpm_from_filename(f.name)
            if rpm is None:
                st.warning(f"{f.name}: no RPM at the end of the file name; skipped.")
                continue
            spec["performance"].append({"rpm": rpm, "text": f.getvalue().decode("utf-8", "replace")})
    loaded = "static ✓" if spec["static_text"] else "static missing"
    st.caption(f"Loaded: {spec['name']} — {loaded}, {len(spec['performance'])} wind-tunnel table(s)")
    spec["diameter_in"] = st.number_input("Propeller diameter [in]", value=float(spec["diameter_in"]),
                                          min_value=1.0, step=0.5, key=f"{slot}_d")
    spec["kv"] = st.number_input("Motor Kv [rpm/V]", value=float(spec["kv"]), min_value=1.0,
                                 step=10.0, key=f"{slot}_kv")
    spec["rm"] = st.number_input("Winding resistance R_m [Ω]", value=float(spec["rm"]),
                                 min_value=0.0, step=0.01, format="%.3f", key=f"{slot}_rm")
    spec["i0"] = st.number_input("No-load current I_0 [A]", value=float(spec["i0"]), min_value=0.0,
                                 step=0.1, key=f"{slot}_i0")
    spec["max_current"] = st.number_input("Motor current limit [A] (0 = none)",
                                          value=float(spec["max_current"] or 0.0), min_value=0.0,
                                          step=1.0, key=f"{slot}_imax") or None
    spec["motor_mass_kg"] = st.number_input("Motor mass [kg] (used in mass budget, 0 = none)",
                                            value=float(spec["motor_mass_kg"] or 0.0),
                                            min_value=0.0, step=0.01, key=f"{slot}_mm") or None
    spec["eta_esc"] = st.number_input("ESC efficiency", value=float(spec["eta_esc"]),
                                      min_value=0.1, max_value=1.0, step=0.01, key=f"{slot}_esc")
    s[slot] = spec


# ---------------------------------------------------------------- inputs (sidebar)

if "scenario" not in st.session_state:
    st.session_state.scenario = copy.deepcopy(DEFAULT_SCENARIO)
s = st.session_state.scenario

with st.sidebar:
    st.header("Aircraft")
    upload = st.file_uploader("Load scenario (.json)", type="json")
    if upload is not None and st.button("Use uploaded scenario"):
        st.session_state.scenario = {**copy.deepcopy(DEFAULT_SCENARIO), **json.load(upload)}
        st.rerun()

    configs = ["quadplane", "tiltrotor", "tiltwing"]
    s["configuration"] = st.radio("Configuration", configs, index=configs.index(s["configuration"]),
                                  horizontal=True)

    with st.expander("Mass", expanded=True):
        s["mass_mode"] = st.radio("Mass input", ["total", "budget"],
                                  index=["total", "budget"].index(s["mass_mode"]), horizontal=True,
                                  help="total: one take-off mass. budget: airframe + payload + battery.")
        if s["mass_mode"] == "total":
            num("Take-off mass [kg]", "mass_kg", s, min_value=0.1, step=0.1)
        else:
            num("Airframe mass [kg]", "airframe_mass_kg", s, min_value=0.0, step=0.1,
                help="Structure, wiring, avionics, motors, propellers, tilt mechanism")
            num("Payload [kg]", "payload_kg", s, min_value=0.0, step=0.1)
            num("Battery mass [kg]", "battery_mass_kg", s, min_value=0.01, step=0.1)

    with st.expander("Rotors", expanded=True):
        s["n_rotors"] = int(st.number_input("Number of lift / tilting rotors", value=int(s["n_rotors"]),
                                            min_value=1, step=1))
        num("Rotor diameter [in]", "rotor_diameter_in", s, min_value=1.0, step=0.5)
        num("Figure of merit", "figure_of_merit", s, min_value=0.1, max_value=1.0, step=0.01,
            help="0.5-0.7 for small propellers (physics-model.md section 2)")
        num("Tip speed [m/s] (guess)", "tip_speed_ms", s, min_value=10.0, step=5.0)
        num("Hover download fraction k", "download_fraction", s, min_value=0.0, max_value=0.5,
            step=0.01, help="Share of rotor thrust lost on wing/booms below the rotors. 0 = ignore. "
                 "Typical quadplane 0.05-0.12 (validation.md section D).")
        if s["configuration"] == "quadplane":
            num("Cruise propeller diameter [in]", "cruise_prop_diameter_in", s, min_value=1.0, step=0.5)
            num("Cruise propeller FM (static)", "cruise_prop_fm", s, min_value=0.1, max_value=1.0, step=0.01)

    with st.expander("Propulsion model"):
        models = ["simple", "data"]
        s["propulsion_model"] = st.radio(
            "Model", models, index=models.index(s.get("propulsion_model", "simple")),
            format_func=lambda m: {"simple": "Simple: FM + constant efficiencies",
                                   "data": "Measured propeller data + motor model"}[m])
        if s["propulsion_model"] == "data":
            propulsor_inputs("Lift / tilting propeller", "lift_data", s, s["rotor_diameter_in"])
            if s["configuration"] == "quadplane":
                st.divider()
                propulsor_inputs("Cruise propeller", "cruise_data", s, s["cruise_prop_diameter_in"])
            st.caption("With data, the rotor diameter and FM under 'Rotors' are not used.")

    with st.expander("Wing"):
        num("Wing area S [m²]", "wing_area_m2", s, min_value=0.01, step=0.01)
        num("Aspect ratio", "aspect_ratio", s, min_value=1.0, step=0.5)
        num("C_D0 (whole aircraft)", "cd0", s, min_value=0.005, step=0.002, format="%.3f")
        num("Oswald factor e", "oswald", s, min_value=0.3, max_value=1.0, step=0.02)
        num("C_L,max", "cl_max", s, min_value=0.5, step=0.05)

    with st.expander("Battery and drive"):
        s["cells_series"] = int(st.number_input("Cells in series", value=int(s["cells_series"]),
                                                min_value=1, step=1))
        num("Capacity [Ah]", "capacity_ah", s, min_value=0.1, step=0.5)
        num("Cell nominal voltage [V]", "cell_nominal_v", s, min_value=1.0, step=0.1)
        num("Usable fraction", "usable_fraction", s, min_value=0.1, max_value=1.0, step=0.05)
        num("Max C-rate", "max_c_rate", s, min_value=0.1, step=0.5)
        num("Cruise propeller efficiency", "eta_cruise_prop", s, min_value=0.1, max_value=1.0, step=0.01)
        num("Motor efficiency", "eta_motor", s, min_value=0.1, max_value=1.0, step=0.01)
        num("ESC efficiency", "eta_esc", s, min_value=0.1, max_value=1.0, step=0.01)
        num("Avionics power [W]", "avionics_power_w", s, min_value=0.0, step=1.0)

    with st.expander("Atmosphere"):
        num("Altitude [m]", "altitude_m", s, min_value=0.0, max_value=11000.0, step=100.0)
        num("ISA temperature offset [K]", "delta_isa_k", s, step=1.0)

    st.download_button("Save scenario (.json)", json.dumps(s, indent=2),
                       file_name="tiltlab-scenario.json", mime="application/json")

# ---------------------------------------------------------------- mission editor

st.title("TiltLab: does this design fly my mission?")
st.caption("Prototype web interface. Low-fidelity models, not validated: "
           "not for flight-safety decisions. Every formula is in docs/physics-model.md.")

st.subheader("Mission")
st.caption("One row per segment, in flight order. Fill only the fields the segment type uses: "
           "hover/loiter → duration_s; climb → height_m, rate_ms; cruise → distance_m; "
           "cruise/loiter speed_ms empty = optimal speed; transition → direction (out/in), accel_ms2.")
rows = [{c: seg.get(c) for c in SEGMENT_COLUMNS} for seg in s["mission"]]
edited = st.data_editor(
    rows, num_rows="dynamic", width="stretch", key="mission_editor",
    column_config={
        "type": st.column_config.SelectboxColumn("type", options=list(SEGMENT_TYPES), required=True),
        "direction": st.column_config.SelectboxColumn("direction", options=["out", "in"]),
        **{c: st.column_config.NumberColumn(c, min_value=0.0)
           for c in ("duration_s", "height_m", "rate_ms", "distance_m", "speed_ms", "accel_ms2")},
    },
)
s["mission"] = [{k: v for k, v in row.items() if v not in (None, "")} for row in edited
                if row.get("type")]

# ---------------------------------------------------------------- results

r = compute(json.dumps(s, sort_keys=True))

if not r.ok:
    st.error(f"Cannot compute this scenario: {r.error}")
    st.stop()

t, band = r.totals, r.band
pess, opt = band.get("pess", {}), band.get("opt", {})


def rng(key, fmt):
    if "error" in pess or "error" in opt or key not in pess:
        return "band not available"
    lo, hi = sorted([pess[key], opt[key]])
    return f"band {fmt.format(lo)} to {fmt.format(hi)}"


c1, c2, c3, c4 = st.columns(4)
c1.metric("Mission", "feasible" if t["feasible"] else "NOT feasible")
c2.metric("Reserve", f"{t['reserve [Wh]']:.0f} Wh ({t['reserve [%]']:.0f} %)")
c2.caption(rng("reserve [%]", "{:.0f} %"))
c3.metric("Energy used", f"{t['energy [Wh]']:.1f} Wh")
c3.caption(rng("energy [Wh]", "{:.0f} Wh"))
c4.metric("Max cruise range", f"{t['max cruise range [km]']:.1f} km")
c4.caption(rng("max cruise range [km]", "{:.0f} km"))

if not t["feasible"] or (pess and not pess.get("feasible", True)):
    if t["feasible"]:
        st.warning("Feasible with nominal inputs, but NOT with the pessimistic inputs of the "
                   "uncertainty band. Treat the margin as too small.")

for w in r.warnings:
    (st.error if w.startswith("OVER") else st.warning)(w)

left, right = st.columns([3, 2])
with left:
    st.subheader("Energy per segment")
    st.bar_chart(r.segments, x="segment", y="energy [Wh]", color=SERIES, horizontal=True,
                 sort=False)
    st.dataframe(r.segments, width="stretch", hide_index=True,
                 column_config={k: st.column_config.NumberColumn(format="%.1f")
                                for k in ("time [s]", "power [W]", "current [A]", "energy [Wh]")})
with right:
    st.subheader("Aircraft")
    st.dataframe([{"quantity": k, "value": round(v, 2)} for k, v in r.aircraft.items()],
                 width="stretch", hide_index=True)
    st.caption(f"Flight time {t['flight time [min]']:.1f} min. Max cruise range: all energy left after "
               "the non-cruise segments, spent in cruise at the best-range speed.")

st.subheader("Model uncertainty")
st.markdown(
    "The mission is also computed with **pessimistic** and **optimistic** values of the three "
    "least-certain inputs. This is a sensitivity band from documented ranges, **not** a "
    "statistical confidence interval, and it does not cover model-form errors.")
st.dataframe(
    [{"input": k,
      "pessimistic": (f"{u['pess']:+.2f}" if u["kind"] == "add" else f"× {u['pess']:.2f}"),
      "optimistic": (f"{u['opt']:+.2f}" if u["kind"] == "add" else f"× {u['opt']:.2f}"),
      "why": u["why"]} for k, u in UNCERTAINTY.items()],
    width="stretch", hide_index=True)
BAND_KEYS = ("energy [Wh]", "reserve [Wh]", "reserve [%]", "max cruise range [km]")
st.dataframe(
    [{"case": name, **({k: round(d[k], 1) for k in BAND_KEYS} if "error" not in d
                       else {"error": d["error"]}), "feasible": d.get("feasible")}
     for name, d in (("pessimistic", pess), ("nominal", t), ("optimistic", opt))],
    width="stretch", hide_index=True)

if r.transitions:
    st.subheader("Transitions, step by step")
    st.caption("Quasi-steady force balance at every speed step (physics-model.md section 4). "
               "Power and tilt have different units, so they get separate charts.")
    for tr in r.transitions:
        st.markdown(f"**{tr['name']}** ({tr['direction']}), largest tilt rate "
                    f"{tr['max tilt rate [deg/s]']:.0f} deg/s")
        a, b = st.columns(2)
        a.caption("Battery power [W] vs speed [m/s]")
        a.line_chart(tr["points"], x="speed [m/s]", y="power [W]", color=SERIES)
        b.caption("Thrust tilt above horizontal [deg] vs speed [m/s] (90 = hover)")
        b.line_chart(tr["points"], x="speed [m/s]", y="tilt [deg]", color=SERIES)
        with st.expander("Table"):
            st.dataframe(tr["points"], width="stretch", hide_index=True)

with st.expander("What is temporary, guessed or not validated", expanded=True):
    for n in r.notes:
        st.markdown(f"- {n}")
