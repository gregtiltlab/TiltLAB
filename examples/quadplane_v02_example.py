"""Example (v0.2): quadplane with measured propeller data and a motor model.

UIUC data are not bundled. Download the files for the propellers you want from
https://m-selig.ae.illinois.edu/props/propDB.html, put them in data/uiuc/ and edit the
names, diameters and RPMs below. The four-digit number at the end of a performance-file
name is the RPM of that wind-tunnel run.

All aircraft and motor values are illustrative, not taken from a real aircraft or datasheet.
"""

from pathlib import Path

from tiltlab.mission import Aircraft
from tiltlab import (Battery, Motor, Propeller, Propulsor, Wing, Climb, Cruise, Hover, Loiter,
                     Transition, load_uiuc_performance, load_uiuc_static, run_mission)

DATA = Path(__file__).resolve().parent.parent / "data" / "uiuc"

# ---- edit these to match the files you downloaded --------------------------------------------
LIFT_PROP = dict(name="lift prop", diameter_in=15.0,
                 static="LIFT_static.txt", performance={})          # {rpm: "file.txt"} for climb
CRUISE_PROP = dict(name="cruise prop", diameter_in=13.0,
                   static="CRUISE_static.txt", performance={5000: "CRUISE_5000.txt"})
# -----------------------------------------------------------------------------------------------


def load(spec: dict) -> Propeller:
    static = load_uiuc_static(DATA / spec["static"])
    perf = [load_uiuc_performance(DATA / f, rpm) for rpm, f in spec["performance"].items()]
    return Propeller.from_inches(spec["name"], spec["diameter_in"], static, perf)


def main():
    try:
        lift, cruise = load(LIFT_PROP), load(CRUISE_PROP)
    except FileNotFoundError as e:
        print(f"Propeller data not found ({e.filename}).\n"
              f"Download UIUC files into {DATA} and edit the names at the top of this script.")
        return

    aircraft = Aircraft(
        airframe_mass_kg=2.9,          # structure, wiring, avionics, props
        payload_kg=0.5,
        n_lift_rotors=4,
        lift_propulsor=Propulsor(lift, Motor(kv_rpm_per_v=400, r_m_ohm=0.10, i0_a=0.8,
                                             max_current_a=30, mass_kg=0.15)),
        cruise_propulsor=Propulsor(cruise, Motor(kv_rpm_per_v=500, r_m_ohm=0.12, i0_a=0.6,
                                                 max_current_a=25, mass_kg=0.12)),
        wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.030, oswald=0.8, cl_max=1.3),
        battery=Battery(cells_series=6, capacity_ah=16.0, max_c_rate=3.0, mass_kg=1.1),
    )
    for part, m in aircraft.mass_breakdown().items():
        print(f"{part:<14}{m:6.2f} kg")
    print(f"{'total':<14}{aircraft.total_mass_kg:6.2f} kg\n")

    climb = [Climb(30, 2.0, "Take-off climb")] if lift.performance else [Hover(15, "Take-off hover")]
    mission = climb + [
        Transition("out", accel_ms2=1.5, name="Transition out"),
        Cruise(15_000, name="Cruise out"),
        Loiter(20 * 60, name="Survey loiter"),
        Cruise(15_000, name="Cruise back"),
        Transition("in", accel_ms2=1.5, name="Transition in"),
        Hover(45, name="Landing hover"),
    ]
    print(run_mission(aircraft, mission).table())


if __name__ == "__main__":
    main()
