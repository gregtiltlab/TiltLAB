"""Design sweep: vary one design parameter and see how range, reserve and hover power respond.

Meant for learning trade-offs. Uses the scenario set on the main page.
"""

from __future__ import annotations

import copy
import sys
from pathlib import Path

import streamlit as st

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
from webapp.scenario import (DEFAULT_SCENARIO, SWEEPS, build_aircraft,  # noqa: E402
                             pack_specific_energy, sweep)

SERIES = "#257de0"

st.set_page_config(page_title="TiltLab design sweep", layout="wide")
st.title("Design sweep: what happens if I change one thing?")
s = st.session_state.get("scenario") or copy.deepcopy(DEFAULT_SCENARIO)
st.caption(f"Starts from the scenario on the main page ({s['configuration']}, "
           f"{len(s['mission'])} mission segments). Change it there; come back here to sweep. "
           "Same models and limits as the main page: not validated.")

param = st.selectbox("Parameter", list(SWEEPS), format_func=lambda k: SWEEPS[k]["label"])
info = SWEEPS[param]
st.info(info["lesson"])

ac0 = build_aircraft(s) if param == "cruise_speed_ms" else None
defaults = {
    "battery_mass_kg": (0.3 * float(s["battery_mass_kg"]), 3.0 * float(s["battery_mass_kg"])),
    "wing_area_m2": (0.4 * float(s["wing_area_m2"]), 2.0 * float(s["wing_area_m2"])),
    "rotor_diameter_in": (0.6 * float(s["rotor_diameter_in"]), 1.6 * float(s["rotor_diameter_in"])),
    "cruise_speed_ms": None,
}
if param == "cruise_speed_ms":
    from tiltlab.aero import stall_speed
    vs = stall_speed(ac0.weight_n, ac0.wing, ac0.rho)
    defaults[param] = (1.05 * vs, 3.0 * vs)
lo0, hi0 = defaults[param]
c1, c2, c3 = st.columns(3)
lo = c1.number_input("From", value=round(lo0, 2), step=0.1)
hi = c2.number_input("To", value=round(hi0, 2), step=0.1)
n = int(c3.number_input("Points", value=15, min_value=3, max_value=40, step=1))

extra = {}
if param == "battery_mass_kg":
    extra["specific_energy_wh_kg"] = st.number_input(
        "Pack specific energy [Wh/kg]", value=round(pack_specific_energy(s), 1), step=10.0,
        help="Default: what your main-page battery implies. Li-ion packs are typically "
             "150-250 Wh/kg, LiPo 120-180 Wh/kg (rough ranges, check your cells).")
if param == "wing_area_m2":
    extra["wing_areal_mass_kg_m2"] = st.number_input(
        "Wing mass per area [kg/m²] (0 = ignore wing mass)", value=0.0, step=0.1,
        help="GUESS your structure: foam/composite UAV wings are very roughly 0.5-2 kg/m².")
if param == "rotor_diameter_in" and s.get("propulsion_model") == "data":
    st.warning("This sweep changes the simple-model rotor diameter; with propeller data it has no "
               "effect. Switch the main page to the simple propulsion model.")

if hi <= lo:
    st.error("'To' must be larger than 'From'.")
    st.stop()


@st.cache_data(show_spinner="Running the sweep...")
def run(scen_key: str, param: str, lo: float, hi: float, n: int, extra_key: str):
    import json
    vals = [lo + (hi - lo) * i / (n - 1) for i in range(n)]
    return sweep(json.loads(scen_key), param, vals, **json.loads(extra_key))


import json  # noqa: E402
rows = run(json.dumps(s, sort_keys=True), param, lo, hi, n, json.dumps(extra, sort_keys=True))
good = [r for r in rows if "error" not in r]
for r in rows:
    if "error" in r:
        st.warning(f"{info['label']} = {r['x']:.2f}: {r['error']}")
if not good:
    st.stop()

label = info["label"]
table = [{label: r["x"], **{k: v for k, v in r.items() if k != "x"}} for r in good]

if param == "cruise_speed_ms":
    best = min(good, key=lambda r: r["energy per km [Wh/km]"])
    st.metric("Least energy per km in this sweep", f"{best['energy per km [Wh/km]']:.2f} Wh/km",
              f"at {best['x']:.1f} m/s")
    a, b = st.columns(2)
    a.caption("Energy per km [Wh/km] vs cruise speed")
    a.line_chart(table, x=label, y="energy per km [Wh/km]", color=SERIES)
    b.caption("Battery power [W] vs cruise speed")
    b.line_chart(table, x=label, y="power [W]", color=SERIES)
else:
    best = max(good, key=lambda r: r["max cruise range [km]"])
    st.metric("Largest max cruise range in this sweep", f"{best['max cruise range [km]']:.1f} km",
              f"at {label} = {best['x']:.2f}")
    for r in good:
        if not r["feasible"]:
            st.warning(f"Mission NOT feasible at {label} = {r['x']:.2f}: {r['why not feasible']}")
    a, b, c = st.columns(3)
    a.caption("Max cruise range [km]")
    a.line_chart(table, x=label, y="max cruise range [km]", color=SERIES)
    b.caption("Hover power [W]")
    b.line_chart(table, x=label, y="hover power [W]", color=SERIES)
    c.caption("Mission reserve [%]")
    c.line_chart(table, x=label, y="reserve [%]", color=SERIES)

with st.expander("Table"):
    st.dataframe(table, width="stretch", hide_index=True)
