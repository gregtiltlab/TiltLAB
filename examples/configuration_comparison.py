"""Example (v0.3): the same 5.2 kg aircraft as quadplane, tiltrotor and tiltwing.

Same mass, wing, battery and 15 in rotors (v0.1 rotor model), so only the configuration differs.
All input values are illustrative, not taken from a real aircraft.

Read the results with care:
- With `mass_kg` fixed, the comparison ignores mass differences: a quadplane carries an extra
  cruise motor and propeller, tilting designs carry tilt mechanisms. Use the mass budget
  (`airframe_mass_kg=...`) to include them.
- The tilting designs cruise on their large hover rotors. Their cruise efficiency is set equal
  to the quadplane's cruise propeller here (eta_cruise_prop = 0.65), which flatters them:
  a large low-pitch hover rotor is usually a worse cruise propeller. With propeller data
  (v0.2 path) this follows from the data instead.
"""

from tiltlab import Aircraft, Battery, Climb, Cruise, Hover, Rotor, Transition, Wing, run_mission
from tiltlab.mission import TransitionPlaceholder
from tiltlab.transition import transition_profile


def make(configuration: str) -> Aircraft:
    return Aircraft(
        configuration=configuration,
        mass_kg=5.2,
        n_lift_rotors=4,
        lift_rotor=Rotor.from_inches(15, figure_of_merit=0.55),
        cruise_rotor=Rotor.from_inches(13, figure_of_merit=0.5) if configuration == "quadplane" else None,
        wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.030, oswald=0.8, cl_max=1.3),
        battery=Battery(cells_series=6, capacity_ah=16.0, max_c_rate=3.0),
        eta_cruise_prop=0.65,
    )


mission = [
    Climb(height_m=30, rate_ms=2.0, name="Take-off climb"),
    Transition("out", accel_ms2=1.5, name="Transition out"),
    Cruise(distance_m=15_000, name="Cruise out"),
    Cruise(distance_m=15_000, name="Cruise back"),
    Transition("in", accel_ms2=1.5, name="Transition in"),
    Hover(duration_s=45, name="Landing hover"),
]

for cfg in ("quadplane", "tiltrotor", "tiltwing"):
    ac = make(cfg)
    print(f"\n==================== {cfg} ====================")
    print("Transition out, step by step:")
    print(transition_profile(ac, "out", 1.5, n_steps=10).table())
    result = run_mission(ac, mission)
    print()
    print(result.table())
    placeholder = TransitionPlaceholder(duration_s=15).evaluate(ac)
    print(f"(old placeholder transition: {placeholder[0] * placeholder[1] / 3600:.2f} Wh each)")
