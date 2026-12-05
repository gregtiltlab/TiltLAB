"""Example: a 5.2 kg quadplane (4 lift rotors + 1 cruise propeller) on a survey mission.

All input values are illustrative, not taken from a real aircraft.
"""

from tiltlab import Aircraft, Battery, Rotor, Wing, Climb, Cruise, Hover, Loiter, Transition, run_mission
from tiltlab.mission import max_cruise_range_m

aircraft = Aircraft(
    mass_kg=5.2,
    n_lift_rotors=4,
    lift_rotor=Rotor.from_inches(15, figure_of_merit=0.55),
    wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.030, oswald=0.8, cl_max=1.3),
    battery=Battery(cells_series=6, capacity_ah=16.0, max_c_rate=3.0),   # 6S4P Li-ion
    eta_cruise_prop=0.65,
    cruise_rotor=Rotor.from_inches(13, figure_of_merit=0.5),   # cruise prop at low speed (transition)
)

mission = [
    Climb(height_m=30, rate_ms=2.0, name="Take-off climb"),
    Transition("out", accel_ms2=1.5, name="Transition out"),
    Cruise(distance_m=15_000, name="Cruise out"),
    Loiter(duration_s=20 * 60, name="Survey loiter"),
    Cruise(distance_m=15_000, name="Cruise back"),
    Transition("in", accel_ms2=1.5, name="Transition in"),
    Hover(duration_s=45, name="Landing hover"),
]

result = run_mission(aircraft, mission)
print(result.table())

vtol_only = [mission[0], mission[1], mission[5], mission[6]]
print(f"\nMax cruise range with the same VTOL phases: {max_cruise_range_m(aircraft, vtol_only) / 1000:.1f} km")
