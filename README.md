# TiltLab

Mission-level sizing and performance for electric VTOL drones:
quadplanes, tiltrotors and tiltwings.

TiltLab answers one question quickly: **does this design fly my mission, and where is the bottleneck?**
It adds up the energy of every flight phase (hover, transition, climb, cruise, loiter, landing)
and reports range, endurance, current per phase and the remaining reserve.

> Status: v0.3 — physics-based transition, tiltrotor and tiltwing configurations. Low-fidelity methods, not yet validated.
> Do not use the results for flight-safety decisions.

## Quick start

```bash
pip install -e .
python examples/quadplane_example.py        # v0.1 models, no data needed
python examples/quadplane_v02_example.py    # needs UIUC files in data/uiuc/
python examples/configuration_comparison.py # quadplane vs tiltrotor vs tiltwing (v0.3)
pytest
```

## Configurations and transition

```python
from tiltlab import Aircraft, Transition
ac = Aircraft(configuration="tiltwing", ...)        # "quadplane" (default), "tiltrotor", "tiltwing"
Transition("out", accel_ms2=1.5)                     # hover -> 1.2 V_s, from a force balance
Transition("in", accel_ms2=1.5)                      # back to hover
```

`tiltlab.transition_profile(ac, "out")` returns the force balance at every speed step
(tilt angle, thrust, wing lift, power) so you can see how the transition works.

## Propeller data

TiltLab reads files from the [UIUC Propeller Database](https://m-selig.ae.illinois.edu/props/propDB.html)
but does not bundle them. Download the static file (`*_static_*.txt`) and, for climb and cruise,
the wind-tunnel files (`*_<rpm>.txt`) of your propellers into `data/uiuc/`.

## Structure

```
tiltlab/
  atmosphere.py   ISA standard atmosphere (density vs altitude)
  rotor.py        momentum theory + figure of merit; rotor in inclined flow (v0.3)
  propeller.py    UIUC propeller tables: loading, interpolation, operating point
  motor.py        first-order DC motor model (Kv, R_m, I_0)
  propulsion.py   propeller + motor + ESC chain
  aero.py         drag polar, special speeds, wing at any angle of attack (tiltwing)
  transition.py   transition force balance and energy (quadplane, tiltrotor, tiltwing)
  battery.py      battery pack: usable energy, current, C-rate check
  mission.py      aircraft, mass budget, mission segments and energy budget
docs/
  physics-model.md   every equation and assumption, with sources
examples/
  quadplane_example.py
  quadplane_v02_example.py
  configuration_comparison.py
tests/
```

## Method

All equations, assumptions and their limits are documented in
[docs/physics-model.md](docs/physics-model.md). The methodology is open on purpose:
engineers should be able to check every number.

## Roadmap

- v0.1  Physics core
- v0.2  Propeller data from the UIUC Propeller Database, motor model (Kv, Rm, I0), mass budget
- v0.3  Transition model, tiltrotor/tiltwing configurations, numerical best-range speed (this version)
- v0.4  Validation report against published designs and wind-tunnel data
- v1.0  Web interface

## Licence

To be decided before the first public release.
