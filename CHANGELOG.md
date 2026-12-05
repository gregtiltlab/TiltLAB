# Changelog

## Unreleased: hover download model

- New: `tiltlab/download.py`, TEMPORARY geometric model of the rotor wake pushing down on wing and
  booms (download fraction k from strips under the disk; wake contraction after Jordan et al. 1986).
- New: `Aircraft(download_fraction=k)`; lift rotors carry T = W / (1 - k). Default 0 = unchanged results.
- Docs: physics-model.md section 2.1; validation.md section D (XV-15 check: model is a lower bound,
  about -33 %).
- Example: examples/download_example.py. Tests: test_download.py.

## Unreleased: validation report (v0.4 roadmap item)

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
