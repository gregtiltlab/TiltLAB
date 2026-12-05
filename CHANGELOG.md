# Changelog

## Unreleased: CI and worked case studies

- New: GitHub Actions workflow `.github/workflows/tests.yml`: unit tests on Python 3.10 and 3.12,
  examples, case studies and the validation script, on every push to main and every pull request.
- New: `case_studies/`: one 5 kg-class design flown as quadplane, tiltrotor and tiltwing:
  (1) survey mission with a sensitivity table, (2) delivery mission with deliveries per charge
  vs hover time and distance, (3) transition at three accelerations. All configuration
  differences are marked ASSUMED in `case_studies/common.py`.
- Fixed: `max_tilt_rate_deg_s` no longer reports a fake jump while the rotors give almost no
  thrust (back-transition start); see physics-model.md, tiltwing tilt schedule.
- Tests: tests/test_case_studies.py and a tilt-rate test.

## Unreleased: download model v0.4.1 (total head)

- Changed: `download_fraction()` now uses the total head of the wake (`method="stagnation"`, default)
  with an EMPIRICAL factor lambda = 0.69 calibrated on XV-15 data. The v0.4.0 model stays available
  as `method="dynamic"` (lower bound). Results with `download_fraction=k` given directly are unchanged.
- Validation: 0.658-scale V-22 9.5 % predicted vs 9.1-10.3 % measured; rotor-wing spacing trend now
  has the right sign (Felker & Light 1986). physics-model.md section 2.1 and validation.md section D
  rewritten; refs [20], [21], [V10], [V11].

## Unreleased: web interface prototype (v1.0 direction)

- New: `webapp/app.py`, Streamlit prototype: configuration, mass, rotors, wing, battery, mission
  editor; results with energy per segment, reserve, max range, warnings, transition charts and a
  sensitivity band (FM ±0.05, C_D0 ×0.9/×1.3, eta_prop ±0.05). Save/load scenario as JSON.
- New: `webapp/scenario.py`, the UI-independent layer (plain dicts in and out). Core unchanged.
- Optional dependency group `web` (Streamlit); the core package still has no dependencies.
- Tests: tests/test_webapp.py (scenario layer; Streamlit not needed).
- Web UI: UIUC propeller files + motor model selectable ("Propulsion model"); RPM read from the
  wind-tunnel file name.
- Web UI: "Design sweep" page (battery mass, wing area, rotor diameter, cruise speed) with a
  one-paragraph lesson per parameter and the reason when a point is not feasible.
- Faster tiltwing transition (~6.5x): Illinois method instead of bisection for the thrust balance.

## 0.3.0

### Transition, tiltrotor, tiltwing, best-range speed

- New: physics-based `Transition("out" | "in", accel_ms2=...)`: quasi-steady force balance per
  speed step, energy by integration, peak-current check. Replaces the 1.2 x hover / 15 s placeholder.
- New: `Aircraft(configuration="tiltrotor" | "tiltwing")`. Tilting rotors lift in hover and
  propel in cruise. Tiltwing: wing in the rotor slipstream, wing aerodynamics up to 90 deg and beyond.
- New: rotor in inclined flow (Glauert momentum theory + profile power growing with mu), for the
  v0.1 rotor model (`inclined_rotor_power`) and for propeller data (`Propulsor.operate_inclined`).
- Tiltwing: candidates with |a| between the request and 2x it; the one closest to the previous
  tilt is taken, for a continuous tilt schedule; the largest tilt rate is reported.
- New: `transition_profile()` returns the step-by-step force balance (tilt, thrust, wing lift, power).
- Fixed (known v0.2 gap): `Cruise(speed_ms=None)` and `max_cruise_range_m` now fly the numerical
  best-range speed (min battery power per metre, incl. avionics and speed-dependent efficiency)
  instead of V_md. `Loiter(speed_ms=None)` uses the numerical best-endurance speed.
- New fields on `Aircraft`: `configuration`, `cruise_rotor`, `cl_transition`,
  `wing_rotor_distance_r`, `max_back_tilt_deg`. New field on `Rotor`: `tip_speed_ms` (guess, 100 m/s).
- BREAKING: `Transition(duration_s=...)` is gone; the old model is `TransitionPlaceholder(duration_s=...)`.
  `Transition(15)` raises an error that points there.
- Docs: physics-model.md sections 4 (transition), 5.2 (best-range speed), 6.6 (data in inclined flow)
  and 11 (configurations); references [16]-[19].
- Tests: tests/test_transition.py (32 tests, hand-checked); the v0.1 test that documented the
  V_md limitation now checks the fix.

### Hover download model

- New: `tiltlab/download.py`, TEMPORARY geometric model of the rotor wake pushing down on wing and
  booms (download fraction k from strips under the disk; wake contraction after Jordan et al. 1986).
- New: `Aircraft(download_fraction=k)`; lift rotors carry T = W / (1 - k). Default 0 = unchanged results.
- Docs: physics-model.md section 2.1; validation.md section D (XV-15 check: model is a lower bound,
  about -33 %).
- Example: examples/download_example.py. Tests: test_download.py.

### Validation report (first part of the v0.4 roadmap item)

- New: docs/validation.md compares TiltLab with published data (test-stand propeller data, three
  aircraft hover cases, one measured cruise case, two commercial spec sheets).
- New: validation/run_validation.py reproduces every number in the report. No model was changed.
- Docs: physics-model.md section 10 (formulas used only for validation) and a summary under
  "Validation plan".
- Tests: test_validation.py (hand checks of the validation formulas).

## 0.2.0

- New: `Propeller` reads UIUC static and wind-tunnel files and finds the RPM for a required thrust.
- New: `Motor`, first-order DC motor model (Kv, R_m, I_0) after Drela (2007).
- New: `Propulsor` = propeller + motor + ESC; flags OVERVOLTAGE and motor OVERCURRENT.
- New: mass budget. `Aircraft(airframe_mass_kg=..., payload_kg=...)` adds battery and motor masses.
- Changed: `Aircraft` takes keyword arguments only; `mass_kg` and `lift_rotor` became optional
  (give `mass_kg` or `airframe_mass_kg`, and `lift_rotor` or `lift_propulsor`).
- New: segment `evaluate_full()` also returns the propulsor warnings; `evaluate()` is unchanged.
- Changed: errors inside a segment name the segment.
- Docs: physics-model.md builds on the sourced v0.1 version and adds section 6 (propeller data,
  motor, ESC) and section 8 (mass); v0.2 model notes in sections 2, 3 and 5.
- Tests: test_climb_loiter_range.py (v0.1 hand checks) and test_propulsion.py (v0.2).
