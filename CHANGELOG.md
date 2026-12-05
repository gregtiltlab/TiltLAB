# Changelog

## 0.3.0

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
  and 10 (configurations); references [12]-[14].
- Tests: tests/test_transition.py (32 tests, hand-checked); the v0.1 test that documented the
  V_md limitation now checks the fix.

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
