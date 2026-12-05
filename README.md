# TiltLab

**Open, transparent mission analysis for electric VTOL drones: quadplanes, tiltrotors and tiltwings.**

TiltLab answers one question quickly:

> **Does this design fly my mission, and where is the bottleneck?**

You describe an aircraft (mass, rotors or propellers, motors, wing, battery) and a mission
(take-off, transition, cruise, loiter, landing). TiltLab adds up the power and energy of every
flight phase and tells you the current per phase, the energy used, the reserve left in the
battery, and the maximum range. Every equation behind those numbers is written down, with its
assumptions and sources, in [docs/physics-model.md](docs/physics-model.md).

> **Status: v0.3, early development.** Low-fidelity, first-order methods that are not yet
> validated against flight data. Use TiltLab for early design studies and learning, **not** for
> flight-safety or certification decisions. Models that are known to be temporary are marked
> as such in the code, in the output and in the documentation.

---

## Why TiltLab?

- **Mission-level, not component-level.** Most drone calculators size one part at a time.
  TiltLab looks at the whole mission, because a VTOL drone is usually limited by the few minutes
  of hover and transition, not by the cruise.
- **Open methodology.** Every formula is in [docs/physics-model.md](docs/physics-model.md) with
  its derivation, assumptions, limits and references. You should be able to check every number
  by hand. The tests in `tests/` do exactly that.
- **Honest about uncertainty.** Temporary models and guessed inputs are labelled as such, and
  the propulsion chain raises warnings such as
  `OVERVOLTAGE` or motor `OVERCURRENT` instead of silently returning a number.
- **Pure Python, no dependencies.** The core runs on the Python standard library only.

## What it computes (v0.3)

| Area | Model | Status |
|---|---|---|
| Atmosphere | ISA standard atmosphere, 0 to 11 km | Standard |
| Hover and vertical climb | Momentum theory with a figure of merit, or measured propeller data | First-order |
| Propellers | Static and wind-tunnel tables from the UIUC Propeller Database | Measured data, simple interpolation |
| Motors | First-order DC motor model (Kv, R_m, I_0), after Drela | First-order |
| ESC | Constant efficiency, voltage and current limits | First-order |
| Cruise and loiter | Parabolic drag polar; best-range and best-endurance speeds found numerically (avionics load, variable efficiency) | First-order |
| Transition | Quasi-steady force balance per speed step; rotor in inclined flow (Glauert); tiltwing wing in the slipstream | First-order, new in v0.3 |
| Hover download | Rotor wake pushing down on wing and booms (`download_fraction`) | **Temporary** geometric model |
| Battery | Constant voltage, usable fraction, C-rate check | First-order |
| Mass | Mass budget: airframe + payload + battery + motors | Simple sum |
| Configurations | Quadplane, tiltrotor, tiltwing (`Aircraft(configuration=...)`) | First-order, new in v0.3 |

## Quick start

TiltLab needs Python 3.10 or newer.

```bash
git clone https://github.com/gregtiltlab/TiltLAB.git
cd TiltLAB
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -e ".[dev]"

python examples/quadplane_example.py        # v0.1 models, no data needed
python examples/configuration_comparison.py # quadplane vs tiltrotor vs tiltwing
python case_studies/case_2_delivery.py      # worked case study (see case_studies/README.md)
pytest                                      # run the test suite
```

### Web interface (prototype)

```bash
pip install -e ".[web]"            # adds Streamlit; the core still has no dependencies
streamlit run webapp/app.py        # opens http://localhost:8501 in your browser
```

Choose the configuration, aircraft, battery and mission in the browser and see energy per
segment, reserve, maximum range, warnings, the transition step by step, and a **sensitivity
band** (pessimistic and optimistic values of figure of merit, C_D0 and propeller efficiency).
Scenarios can be saved and loaded as JSON. It runs locally; nothing is uploaded.
Under **Propulsion model** you can switch to measured UIUC propeller files (upload the static and
wind-tunnel files) plus the motor model (Kv, R_m, I_0). The **Design sweep** page varies one
parameter (battery mass, wing area, rotor diameter, cruise speed) and explains the trade-off.

### A minimal mission in code

```python
from tiltlab import Aircraft, Battery, Rotor, Wing, Climb, Cruise, Hover, Loiter, Transition, run_mission

aircraft = Aircraft(
    mass_kg=5.2,
    n_lift_rotors=4,
    lift_rotor=Rotor.from_inches(15, figure_of_merit=0.55),
    wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.030, oswald=0.8, cl_max=1.3),
    battery=Battery(cells_series=6, capacity_ah=16.0, max_c_rate=3.0),   # 6S4P Li-ion
    eta_cruise_prop=0.65,
    cruise_rotor=Rotor.from_inches(13, figure_of_merit=0.5),   # cruise prop at low speed (transition)
    # configuration="tiltrotor",   # or "tiltwing"; default "quadplane"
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

print(run_mission(aircraft, mission).table())
```

## Example output

This is the real output of `examples/quadplane_example.py` (v0.3). The aircraft is illustrative,
not a real product.

```text
Segment              Time     Power   Current    Energy  Note
                      [s]       [W]       [A]      [Wh]
Take-off climb         15       909      40.9       3.8
Transition out         10       627      28.2       1.7  0-14.3 m/s, peak 904 W, 68 m flown
Cruise out            978       119       5.3      32.2  15.3 m/s
Survey loiter        1200       112       5.0      37.2  14.3 m/s
Cruise back           978       119       5.3      32.2  15.3 m/s
Transition in          10       372      16.7       1.1  14.3-0 m/s, peak 799 W, 80 m flown
Landing hover          45       786      35.4       9.8
------------------------------------------------------------
Total                                             118.1
Usable battery energy: 301.9 Wh
Reserve: 183.9 Wh (61%)
Mission feasible
! |acceleration| below the requested 1.5 m/s^2 at 10 of 41 speeds (drag and 15 deg back tilt or force balance limit it) [Transition in]

Max cruise range with the same VTOL phases: 132.9 km
```

What to read from it: hover and climb draw about **seven times** the power of cruise. The
80 seconds of vertical flight and transition use about 16 Wh, the energy of 8 minutes of cruise.
That is why the size of the lift system, and not the wing, usually drives the battery and
motor choices of a quadplane. The transition itself is short (about 10 s each way) because the
wing takes over the weight quickly; `tiltlab.transition_profile(aircraft, "out")` prints the
force balance step by step. The back transition brakes more slowly than asked at high speed,
because only drag can slow the aircraft while the wing still carries it.

## Using measured propeller data (UIUC)

From v0.2 on, TiltLab can replace the figure-of-merit estimate with measured propeller data
from the [UIUC Propeller Database](https://m-selig.ae.illinois.edu/props/propDB.html)
(University of Illinois, Applied Aerodynamics Group). **The data are not bundled with TiltLab**,
because the database does not state redistribution terms. You download the files yourself:

1. Open the [UIUC Propeller Database](https://m-selig.ae.illinois.edu/props/propDB.html) and
   pick a volume (Volumes 1 to 4 cover tests from 2005 to 2022).
2. Choose the manufacturer and propeller, for example APC Sport 10×7 in Volume 1.
3. Under **Data**, download:
   - the **static** file (name contains `_static_`, columns `RPM CT CP`), used for hover and
     take-off, and
   - for climb and cruise, one or more **wind-tunnel** files (columns `J CT CP eta`). The
     four-digit number at the end of the file name is the RPM of that run, for example
     `apcsp_10x7_2656rd_4018.txt` was measured at 4018 RPM.
4. Put the files in `data/uiuc/` (this folder is not tracked by git).
5. Edit the file names, diameters and RPMs at the top of
   [examples/quadplane_v02_example.py](examples/quadplane_v02_example.py) and run it:

   ```bash
   python examples/quadplane_v02_example.py
   ```

In code:

```python
from tiltlab import Propeller, Motor, Propulsor, load_uiuc_static, load_uiuc_performance

static = load_uiuc_static("data/uiuc/apcsp_10x7_static_2654rd.txt")
runs = [load_uiuc_performance("data/uiuc/apcsp_10x7_2656rd_4018.txt", rpm=4018)]
prop = Propeller.from_inches("APC Sport 10x7", 10.0, static, runs)

motor = Motor(kv_rpm_per_v=500, r_m_ohm=0.12, i0_a=0.6, max_current_a=25, mass_kg=0.12)
cruise_propulsor = Propulsor(prop, motor)   # pass as Aircraft(cruise_propulsor=...)
```

If you publish results that use UIUC data, cite the database as the UIUC site asks, for example:
*J.B. Brandt, R.W. Deters, G.K. Ananda, O.D. Dantsker, and M.S. Selig (date downloaded),
UIUC Propeller Database, Vols 1-4, University of Illinois at Urbana-Champaign, Department of
Aerospace Engineering, retrieved from https://m-selig.ae.illinois.edu/props/propDB.html*

The interpolation between UIUC tables is deliberately simple and marked **TEMPORARY** in
[docs/physics-model.md, section 6.1](docs/physics-model.md#61-propeller-data-v02): nearest-RPM
table for forward flight, no interpolation between RPMs, axial inflow only.

## How the physics is documented

[docs/physics-model.md](docs/physics-model.md) is the reference for everything TiltLab computes.
For each model it gives:

- the **equation**, with a derivation where it is not textbook-standard;
- the **assumptions** and the regime where the model stops being valid;
- the **source** (textbook, paper or dataset), numbered in the reference list;
- a clear **TEMPORARY / placeholder** label where a model is a stand-in.

The sections follow the flight: atmosphere, hover, vertical climb, transition, cruise and
loiter, propulsion (propeller data, figure of merit, operating point, motor, ESC), battery,
mass, and the mission energy budget with the maximum-range formula. A short validation plan
for v0.4 closes the document.

The rule for contributors is simple: **no formula in the code without a matching entry in
physics-model.md.** See [CONTRIBUTING.md](CONTRIBUTING.md).

A first comparison with published drone data is in [docs/validation.md](docs/validation.md)
(`python validation/run_validation.py` reproduces it). Short version: with default inputs,
TiltLab underestimates quadplane hover power by roughly 10–20 %.

## Known limitations

These are known and documented, not bugs to discover later:

- **Transition** is quasi-steady: no altitude change, no pitch dynamics or control margins,
  no tilt-rate limit (the tiltwing reports its largest tilt rate), no download in transition.
  Several inputs are guesses (default acceleration, tip speed, wing position behind the rotor).
- **Tiltwing**: simple stall model (linear lift, then flat plate), no flaps; parts of the wing
  can stall mid-transition, which TiltLab reports as `WING STALL`.
- **Configurations**: all rotors equal and equally loaded; no mixed designs (tilting front
  rotors plus fixed rear lift rotors), no tail-sitters.
- **Propeller tables:** no interpolation between RPMs; edgewise flow on rotors is a
  momentum-theory correction on top of axial data.
- **Motor and ESC:** I_0, R_m and ESC efficiency are constant; no thermal model.
- **Battery:** constant voltage, no voltage sag or temperature effects.
- **Not validated** yet. A first comparison with published data is in
  [docs/validation.md](docs/validation.md); the full validation is the v0.4 goal.

## Project structure

```
tiltlab/
  atmosphere.py   ISA standard atmosphere (density vs altitude)
  rotor.py        momentum theory + figure of merit; rotor in inclined flow (v0.3)
  propeller.py    UIUC propeller tables: loading, interpolation, operating point
  motor.py        first-order DC motor model (Kv, R_m, I_0)
  propulsion.py   propeller + motor + ESC chain, with limit warnings
  aero.py         drag polar, special speeds, wing at any angle of attack (tiltwing)
  transition.py   transition force balance and energy (quadplane, tiltrotor, tiltwing)
  download.py     TEMPORARY hover download model (rotor wake on wing and booms)
  battery.py      battery pack: usable energy, current, C-rate check
  mission.py      aircraft, mass budget, mission segments and energy budget
docs/
  physics-model.md   every equation and assumption, with sources
  validation.md      first comparison with published data
examples/
  quadplane_example.py       v0.1 models, runs without data
  quadplane_v02_example.py   measured propeller data + motor model
  configuration_comparison.py  quadplane vs tiltrotor vs tiltwing (v0.3)
  download_example.py        hover download estimate
validation/
  run_validation.py  reproduces every number in docs/validation.md
case_studies/
  common.py          one 5 kg-class design as quadplane, tiltrotor and tiltwing (assumptions listed)
  case_1_survey.py   long survey mission: range, reserve, which assumption decides the ranking
  case_2_delivery.py hover-heavy delivery: deliveries per charge vs hover time and distance
  case_3_transition.py transition at 0.75 / 1.5 / 3 m/s^2: energy, peak power, tilt rate, stall
webapp/
  app.py             Streamlit web interface (prototype)
  scenario.py        scenario dict -> TiltLab objects -> results, sensitivity band, sweeps (testable)
  pages/1_Design_sweep.py   one-parameter design sweeps with a short lesson each
tests/
  hand-checked physics tests; data/ holds SYNTHETIC files in UIUC format (not real propellers)
```

## Roadmap

| Version | Content | Status |
|---|---|---|
| v0.1 | Physics core: atmosphere, momentum theory, drag polar, battery, mission energy budget | Done |
| v0.2 | UIUC propeller data, motor model (Kv, R_m, I_0), ESC limits, mass budget | Done |
| v0.3 | Physics-based transition model; tiltrotor and tiltwing configurations; numerical best-range speed; hover download | **Current** |
| v0.4 | Validation report against published designs and wind-tunnel data | Started ([docs/validation.md](docs/validation.md)) |
| v1.0 | Web interface | Prototype (`webapp/`) |

The roadmap may change as the project learns from users. Ideas and requests are welcome as
GitHub issues.

## Learn the physics

TiltLab is also a teaching project. An educational video series that walks through the physics
behind each model (why hover is so expensive, what a figure of merit is, how a drag polar sets
the best cruise speed) is in preparation. A link will appear here when the first episode is out.

## Contributing

Contributions are welcome, especially validation data, bug reports with a hand calculation,
and documentation improvements. Please read [CONTRIBUTING.md](CONTRIBUTING.md) first: it explains
the one firm rule (every formula documented with assumptions and a source) and how to run the
tests.

## Licence

**Not decided yet.** A licence will be chosen before the first public release. Until then, no
licence is granted: the code is visible, but you may not reuse or redistribute it without the
author's permission. If you want to use TiltLab in your own work, please open an issue.

## Disclaimer

TiltLab is an early-stage engineering estimation tool. Its results depend on simplified models
and on the inputs you give it. Always check critical numbers independently, and never use
TiltLab output as the only basis for decisions that affect flight safety.
