# TiltLab validation report (v0.4, first issue)

Status: first comparison of the TiltLab v0.2 models with published data, 2026-12-05.
All numbers in this report are produced by `python validation/run_validation.py`; rerun it after
any model change. Source keys such as [V1] refer to the list at the end. Formulas used only for
validation are in [physics-model.md](physics-model.md), section 10.

## Summary

| What was checked | Data | Result with TiltLab defaults | Confidence in the data |
|---|---|---|---|
| Hover, one motor + propeller on a test stand | T-Motor manufacturer table [V1], 5 points | TiltLab **overpredicts** power by 16–29 % | medium (manufacturer data, not independent) |
| Hover, whole aircraft | 3 aircraft [V2, V3/V4, V5] | TiltLab **underpredicts** power by 4–20 % | low to medium |
| Wing-borne cruise, research quadplane | Mathur & Atkins [V3, V4] | TiltLab underpredicts by 73–79 % with a normal C_D0; -23 % even with the measured drag | low |
| Endurance from spec sheets | 2 commercial quadplanes [V6, V7] | -15 % to +2 % with C_D0 = 0.03; the C_D0 that matches the claims is 0.023–0.038 | low to medium |

Main conclusions:

1. **The fixed FM = 0.6 hides two opposite errors.** A good carbon propeller on a test stand reaches
   an effective FM of about 0.74 (so TiltLab is too pessimistic), but whole aircraft need 0.48–0.58
   (so TiltLab is too optimistic). The gap is installation losses that TiltLab does not model:
   download on wing and fuselage, rotor–rotor interference, control activity and wind. For
   mission planning the aircraft-level number is what matters, so **TiltLab v0.2 hover energy is
   probably 10–20 % too low for a typical quadplane**. This is not on the safe side.
2. **Cruise with C_D0 ≈ 0.03 and η_prop = 0.65 matches two commercial quadplanes within -15 %/+2 %.**
   Whether that is because both values are right, or because two errors cancel, cannot be decided
   from spec sheets alone.
3. **Small research airframes can be far worse.** For the 1.7 kg Mathur & Atkins QuadPlane, the
   measured drag coefficient is ten times the textbook value and the measured cruise power is about
   five times TiltLab's prediction with standard inputs. Users must not assume C_D0 = 0.03 for an
   unfaired conversion.
4. **No case is a true end-to-end validation yet.** None of the sources gives mass, geometry,
   propulsion data and a measured power log for the same flight. That is the most important gap.

## Method

- Atmosphere: ISA sea level (ρ = 1.225 kg/m³) for every case, because no source gives the test-day
  density. At a 25 °C day at 300 m altitude the density is about 6 % lower, and hover power
  (∝ 1/√ρ) about 3 % higher.
- TiltLab defaults are used unless the source gives a value: FM = 0.6, η_motor = 0.85,
  η_ESC = 0.95, η_prop = 0.65, avionics 10 W, Oswald e = 0.8, 3.7 V per cell nominal.
- Only the **v0.1 propulsion path** (FM and constant efficiencies) is validated here. The v0.2 path
  needs UIUC data for the exact propeller, and none of the propellers in these sources is in the
  UIUC database. Validating the v0.2 path is open (see "Next steps").
- Error = (TiltLab − measured) / measured. A negative error means TiltLab is optimistic for power
  (predicts less power than needed).

## A. Component level: one motor and propeller, static

Source [V1]: T-Motor's test table for the MN3110 KV700 with a 12×4 carbon propeller at 11.1 V.
"Power" in the table is supply voltage × current, so it is battery-side power including the ESC.
Motor constants from the same page: R_m = 92 mΩ, I₀ = 0.3 A (measured at 10 V).

| Throttle | Thrust [g] | rpm | Measured P [W] | TiltLab P [W] | Error | FM·η_drive | Implied FM | Implied η_motor |
|---|---|---|---|---|---|---|---|---|
| 50% | 320 | 3600 | 23.3 | 27.1 | +16 % | 0.56 | 0.69 | 0.86 |
| 65% | 500 | 4500 | 41.1 | 53.0 | +29 % | 0.63 | 0.75 | 0.88 |
| 75% | 630 | 5000 | 58.8 | 75.0 | +27 % | 0.62 | 0.74 | 0.88 |
| 85% | 780 | 5700 | 79.9 | 103.3 | +29 % | 0.63 | 0.75 | 0.88 |
| 100% | 890 | 6100 | 98.8 | 125.9 | +27 % | 0.62 | 0.74 | 0.88 |

"Implied FM" splits the measured power into motor and propeller losses with the Drela motor model
run in reverse (physics-model.md section 10.2) and an ASSUMED η_ESC = 0.95.

**Interpretation.** The product FM·η_drive is 0.62 against TiltLab's 0.6 × 0.81 = 0.48, so
TiltLab asks about 27 % too much power. The split suggests FM ≈ 0.74 and η_motor ≈ 0.88. FM 0.74
is above every small-propeller value in our FM sources (0.38–0.61 in Deters & Selig, physics-model
ref. [4]) and close to full-scale helicopter rotors. Possible reasons:

- 12 in is larger than the propellers in [4], and FM rises with Reynolds number.
- Manufacturer tables are not independently checked and may be optimistic.
- I₀ = 0.3 A was measured at 10 V and low speed. Real no-load loss grows with rpm, so the true
  η_motor is lower than 0.88, the true shaft power lower, and the true FM even *higher* than 0.74.
  That makes the table harder to believe, not easier, and points to optimistic manufacturer data or
  an ESC efficiency above 0.95.
- The 50 % point (FM 0.69) is lower than the rest: lower rpm means lower Reynolds number, the same
  trend as the UIUC APC 10×7 example in physics-model.md section 2.

**Verdict:** for an isolated, good propeller, FM = 0.6 is conservative. This does not carry over to
the aircraft (section B).

## B. Aircraft level: hover power

| Case | Mass [kg] | Rotors | Disk loading [N/m²] | P_ideal [W] | Measured [W] | TiltLab [W] | Error | FM needed |
|---|---|---|---|---|---|---|---|---|
| [V2] Bauersfeld & Scaramuzza quadrotor | 0.752 | 4 × 5.1 in | 140 | 56 | 130 | 125 | -4 % | 0.58 |
| [V3, V4] Mathur & Atkins QuadPlane, quad mode | 1.684 | 4 × 9.5 in | 90 | 100 | 270 | 217 | -20 % | 0.48 |
| [V5] Okulski & Ławryńczuk tandem-wing quadplane | 2.9 | 4 × 12 in | 97 | 179 | 432 | 380 | -12 % | 0.53 |

"FM needed" is the FM that makes TiltLab match the measurement with the default η_drive and 10 W
avionics.

What each measured value really is:

- **[V2]** The paper states the drone "needs 130 W to hover". It is a racing-type quadrotor, not a
  quadplane: no wing under the rotors. Good agreement is expected and found.
- **[V3, V4]** 270 W is the zero-speed intercept of a quartic fit to wind-tunnel power data in
  quad mode [V4, Table 2], not a free-flight hover. The fit itself is good (R² = 0.9998), but the
  battery voltage and how the power was measured are not stated.
- **[V5]** The paper reads "ca. 20 A" from a telemetry plot (Fig. 29) for hover. We multiply by the
  nominal 21.6 V of the 6S3P Li-ion pack. Between full (25.2 V) and empty (18 V) the same 20 A
  means 360–504 W, so the error lies between -21 % and +6 %.

**Physics of the discrepancy.** In all three aircraft TiltLab predicts too little power, and the
quadplanes are worse than the pure quadrotor. The likely reasons, in order of importance:

1. **Download.** The rotor wake hits the wing, the fuselage and the booms and pushes down on them.
   The rotors must then produce more than the weight: T = W + D_download. Because power scales with
   T^1.5, 8 % download costs about 12 % power. For tiltrotors, download is of the order of 10 % of
   thrust (Leishman, physics-model ref. [1], chapter on rotor–airframe interaction). For the tandem
   wing [V5] both wings sit under the rotors.
2. **Interference and control.** Rotors that sit close together and constantly change speed for
   attitude control work in each other's wake and away from their best operating point.
3. **Propeller choice.** A quadplane's lift propellers are often chosen small to reduce cruise drag;
   the 9.5×4.5 of [V3] is a general-purpose propeller with lower FM than the carbon 12×4 in [V1].
4. **Electrical side.** At hover throttle the ESC and motor run at part load, where their efficiency is
   lower than the constant values TiltLab assumes. Battery sag means more current for the same power,
   which TiltLab ignores in its current check.

**Verdict:** with the defaults, TiltLab v0.2 underestimates quadplane hover power by about 10–20 %.
Follow-up: an optional download model now exists, `Aircraft(download_fraction=k)` with
T = W / (1 − k); see section D. Keep FM for the isolated propeller and put installation losses in k.
Without it, use FM ≈ 0.5 rather than 0.6 for a quadplane.

## C. Wing-borne cruise

### C1. Mathur & Atkins QuadPlane (measured) [V3, V4]

The QuadPlane: 1.684 kg, rectangular wing 48 × 6 in (S = 0.186 m², AR 8), e = 0.95 as used by
the authors, one 9.5×4.5 pusher. Measured: about 180 W in plane mode at 12 m/s airspeed (peak power of
the plane-only traversal in [V4], Table 1; the 7.98 kJ energy for 500 m gives the same average).
The plane-mode power fit in [V4], Table 2 gives negative power at 12 m/s when evaluated, so its
coefficients look misprinted, and we did not use it.

| C_D0 | Meaning | TiltLab P [W] | Error |
|---|---|---|---|
| 0.030 | typical clean small UAV | 37 | -79 % |
| 0.060 | pessimistic quadplane | 48 | -73 % |
| 0.300 | zero-lift drag coefficient measured in the wind tunnel at 11 m/s [V3, Table 7] | 138 | -23 % |

**Physics.** This aircraft is far from the "clean wing" picture. At 12 m/s it flies at C_L ≈ 1.0,
just above its stall speed of 10.1 m/s, so induced drag is large. The wind-tunnel tests [V3] give a
zero-lift drag coefficient of about 0.3 (fuselage, quad arms, four motors and propellers, landing
gear, all at a Reynolds number around 10⁵). Even with that measured drag TiltLab is 23 % low; the rest
is probably the small pusher propeller (a 9.5 in propeller at low airspeed and part throttle has
η_prop well below 0.65) and the fact that the "measured" value comes from a crosswind case with
acceleration. **Low confidence in the reference value**, but the message is robust: for a hobby-grade
conversion, C_D0 can be several times the clean-airframe value, much more than the +30–60 % in
physics-model.md section 5.

### C2. Commercial quadplanes, endurance from spec sheets [V6, V7]

Spec sheets give mass, wing area, span, speed, battery and endurance, but no drag or efficiency.
We therefore ask two questions: (1) what endurance does TiltLab predict with default inputs, and
(2) which C_D0 would reproduce the claim ("implied C_D0")? The mission is ASSUMED to contain a
30 m vertical climb, two 15 s transitions and 30 s landing hover, with all remaining usable energy
spent in cruise at the stated speed. Lift propeller sizes are not published and were ASSUMED
(15 in for the Striver, 16 in for the Evo); the VTOL phases use only 6 % (Striver) and 4 % (Evo) of the
usable energy, so this choice matters little: 12 in or 20 in instead changes the endurance by less than 2 %.

These numbers were computed with the v0.2 **placeholder** transition (1.2 × hover power, 15 s),
which `validation/run_validation.py` keeps (`TransitionPlaceholder`) so the report stays
reproducible. With the physics-based v0.3 transition (accel 1.5 m/s², C_D0 = 0.04) the VTOL
energy drops from 24.7 to 17.5 Wh (Striver) and from 34.0 to 23.8 Wh (Evo), below 1 % of the
usable energy, so the conclusions of this section do not change.

**MakeFlyEasy Striver** [V6]: 6.8 kg, span 2.10 m, S = 0.59 m² (AR 7.5), 19 m/s, 6S 22 Ah
(488 Wh nominal, 85 % usable ASSUMED), claimed 107 min / 115 km. C_L = 0.51.

| C_D0 | Cruise P [W] | TiltLab endurance [min] | Error |
|---|---|---|---|
| 0.03 | 217 | 109 | +2 % |
| 0.04 | 265 | 90 | -16 % |
| 0.05 | 312 | 76 | -29 % |

Implied C_D0 = 0.031 (η_prop = 0.65) or 0.038 (η_prop = 0.75).

**DeltaQuad Evo** [V7]: 8.8 kg (empty 4.8 kg + two packs of about 2.0 kg, no payload), span 2.69 m,
S = 0.84 m² (AR 8.6), 16.54 m/s, two 6S 22 Ah semi-solid-state packs (2 × 488 Wh ASSUMED at
3.7 V per cell; 90 % usable as stated), claimed 272 min / 270 km. C_L = 0.61.

| C_D0 | Cruise P [W] | TiltLab endurance [min] | Error |
|---|---|---|---|
| 0.03 | 220 | 232 | -15 % |
| 0.04 | 264 | 193 | -29 % |
| 0.05 | 309 | 165 | -39 % |

Implied C_D0 = 0.023 (η_prop = 0.65) or 0.029 (η_prop = 0.75).

**Interpretation.**

- Both claims are reproduced with C_D0 between 0.023 and 0.038 for η_prop between 0.65 and 0.75.
  That is the range of a clean, well-faired airframe, i.e. *below* the +30–60 % VTOL penalty that
  physics-model.md recommends on top of a clean value. Commercial designs fold or align their lift
  propellers and fair the booms, which is the low end of the Westcott et al. result.
- The claim cannot separate C_D0 from η_prop: only the ratio C_D/η matters for power. The "implied
  C_D0" is therefore one number in a family, not a measurement.
- Spec-sheet endurance is a best case (calm air, new battery, no payload or light payload, maybe a
  higher usable fraction or a cell voltage above 3.7 V for semi-solid-state cells). If the real
  value is 10–20 % lower, the implied C_D0 rises by roughly the same fraction of the drag.
- Useful check without any drag model: (L/D)·η_total = W·V / P_avg. The claims give 5.4 (Striver)
  and 7.4 (Evo). With η_total ≈ 0.5 that means a cruise L/D of about 11 and 15, plausible for these
  wings.

### C3. WingtraOne (context only) [V8]

The WingtraOne is a tailsitter, which TiltLab does not model. With 4.5 kg, 16 m/s, 2 × 99 Wh and
59 min, the average power is 171–201 W and (L/D)·η_total = 3.5–4.1, about half the value of the two
quadplanes. A tailsitter uses its large, low-pitch hover propellers for cruise too, so η_prop in cruise
is low, and the 59 min includes vertical climbs to mapping altitude. This shows why a tailsitter
model must not reuse quadplane cruise efficiencies.

## D. Download model (added after the first issue of this report)

Section B suggests that download is the main missing effect, so an optional download model was
added (`tiltlab/download.py`, physics-model.md section 2.1). Default k = 0 keeps all earlier
results unchanged.

### D1. Full-scale rotor/wing tests [V9, V10, V11]

Two methods are compared (physics-model.md section 2.1): **dynamic** uses only the local dynamic
pressure of the wake (the first version, v0.4.0); **stagnation** uses the total head of the wake,
which is the same at every depth, times an empirical factor λ = 0.69 (v0.4.1, the default).

**XV-15** [V9]: rotor radius 12.5 ft (from the tip speed 768.38 ft/s and 0.1022 s per revolution),
wing chord 5.25 ft, wing 4.67 ft below the rotor plane (z/R = 0.37), rotor at the wing tip. The
wing is a strip from below the rotor axis inboard, beyond the wake edge. **λ is calibrated on
these two points**, so they are not a test of the stagnation method, except that one λ fits both
flap angles.

| Flap [deg] | Section C_d | Measured D/T | Dynamic | Stagnation |
|---|---|---|---|---|
| 0 | 1.69 | 13.2 % | 8.9 % (-33 %) | 13.2 % (+0 %) |
| 60 | 1.09 | 8.5 % | 5.7 % (-33 %) | 8.5 % (+0 %) |

**0.658-scale V-22** [V10] (independent check): R = 3.81 m, chord 1.76 m, wing about 0.42 R below
the rotor, rotor at the tip, flap 67° (C_d = 1.12 as used by McVeigh [V11]). Measured 9.1–10.3 %
(falling with thrust coefficient). Dynamic: 6.7 %. **Stagnation: 9.5 %**, inside the measured band.

**Rotor–wing spacing** [V10] (independent check, small-scale rotor R = 1.067 m over the centre of a
0.447 m chord wing). Download relative to z/R = 0.4:

| z/R | Measured | Dynamic | Stagnation |
|---|---|---|---|
| 0.217 | about 1.09 | 0.84 | 1.06 |
| 0.655 | about 0.91 | 1.18 | 0.94 |

The dynamic method has the trend backwards; the stagnation method has it right, at about two thirds
of the measured size. This is the strongest argument for the stagnation picture: the wing further
down sees the *same* total head but a *narrower* wake.

**Known shortfall:** in [V10] a rotor at the wing tip gets about two thirds of the download of a
rotor over the wing centre; both methods give one half (pure geometry). The difference is flow that
runs spanwise along the wing after impact, which the model does not have.

### D2. Which k would close the hover gap?

With the rotor FM kept at 0.6, the download fraction that explains each measurement of section B
follows from (1 − k)^1.5 = FM_needed / 0.6:

| Case | FM needed | k needed |
|---|---|---|
| [V2] quadrotor, no wing | 0.58 | 2.8 % |
| [V3, V4] Mathur & Atkins QuadPlane | 0.48 | 14.2 % |
| [V5] Okulski & Ławryńczuk tandem wing (both wings under rotors) | 0.53 | 8.4 % |

The order is physically sensible: almost nothing for the quadrotor without a wing, more for the
quadplanes. The geometry of [V3] and [V5] is not published in enough detail to compute k
directly, so this does not validate the model, it only shows that download of this size would
explain the gap. Other losses (part-load ESC, control activity) are lumped in too.

### D3. Generic quadplane layout (ASSUMED geometry)

12 in lift rotor, 0.20 m wing chord, 20 mm round boom along the fuselage through the rotor axis.
"Wing reaches into disk" = how far the wing edge lies inside the rotor circle, as a fraction of R.
Stagnation method:

| Wing reaches into disk | z/R = 0.1 | z/R = 0.3 | z/R = 0.6 | Hover power factor (z/R = 0.3) |
|---|---|---|---|---|
| 0 % of R | 6.6 % | 6.1 % | 5.6 % | 1.098 |
| 25 % of R | 12.4 % | 8.9 % | 6.6 % | 1.151 |
| 50 % of R | 25.5 % | 20.2 % | 16.0 % | 1.402 |
| 100 % of R | 58.9 % | 50.8 % | 44.2 % | 2.902 |

A 20 mm boom alone gives about 6 %, and a wing that reaches a quarter radius into the disk about
9 %. The quadplane hover gaps of D2 (8–14 %) fall in this range, which is encouraging but not a
validation: the layouts of [V3] and [V5] are not published, and λ comes from full-scale wings at
Reynolds numbers around 10⁶, while drone booms and wings run at 10⁴–10⁵. For a round boom λ is
**not verified at all**. Until a drone-scale test exists, use **k ≈ 0.05–0.12** for a typical
quadplane when the layout is not known, and compute k from the layout when it is.

## Uncertainty overview

| Source of uncertainty | Effect |
|---|---|
| Measured values read from plots or text ("ca. 20 A") | ±10–25 % on [V5] |
| Fits and intercepts instead of direct hover measurements | unknown, [V3/V4] |
| Battery voltage during the test not given | ±15 % on [V5] |
| Test-day air density not given | ±3 % on hover power |
| Manufacturer data (T-Motor, spec sheets) not independently checked | likely optimistic, unknown size |
| Unpublished lift propeller sizes, VTOL profile | ±2 % on endurance cases |
| Cell nominal voltage and usable fraction | ±5–10 % on endurance cases |

Because of these, **none of the agreements or disagreements above smaller than about 15 % is
significant**. The robust findings are the directions: isolated propeller better than FM 0.6,
installed rotors worse; commercial airframes cleaner than the VTOL-penalty rule, research conversions
much dirtier.

## Next steps

1. **End-to-end case with full data.** Best route: one documented build (own aircraft or a
   cooperative builder) with mass, geometry, propeller and motor types, and an ArduPilot/PX4 log with
   battery voltage and current. Public PX4 Flight Review logs contain power but usually not the
   airframe data.
2. **v0.2 propulsion path.** Find a published aircraft that flies an APC propeller with UIUC data,
   or measure one propeller on a thrust stand.
3. **Download on small quadplanes:** the model of section D is calibrated and checked only at
   full scale (XV-15, V-22). A thrust-stand test of one drone rotor above a wing section and above a
   round boom, at several distances, would check λ at drone scale.
4. **Best-range speed** with variable η_prop (known gap in physics-model.md section 5).

## References

- [V1] T-Motor, "MN3110 Navigator Type" product page with test data table, https://store.tmotor.com/goods.php?id=334, accessed 2026-12-05.
- [V2] L. Bauersfeld, D. Scaramuzza, "Range, Endurance, and Optimal Speed Estimates for Multicopters", IEEE Robotics and Automation Letters, 2022, https://arxiv.org/abs/2109.04741 (Sec. VI platform, Sec. VII-A hover power). Same as physics-model ref. [5].
- [V3] A. Mathur, E. Atkins, "Wind Tunnel Testing and Aerodynamic Characterization of a QuadPlane Uncrewed Aircraft System", arXiv:2301.12316, 2023, https://arxiv.org/abs/2301.12316 (Table 1 geometry, Table 7 drag).
- [V4] A. Mathur, E. Atkins, "Energy Optimal Traversal Between Hover Waypoints for Lift+Cruise Electric Powered Aircraft", arXiv:2411.08661, 2024, https://arxiv.org/abs/2411.08661 (Tables 1 and 2).
- [V5] M. Okulski, M. Ławryńczuk, "A Small UAV Optimized for Efficient Long-Range and VTOL Missions: An Experimental Tandem-Wing Quadplane Drone", Applied Sciences 12(14), 7059, 2022, https://doi.org/10.3390/app12147059 (Table 1, Sec. 3.2, Fig. 29).
- [V6] ArduPilot documentation, "MakeFlyEasy Striver Mini VTOL" (manufacturer specifications), https://ardupilot.org/plane/docs/common-makeflyeasy-striver-mini-vtol.html, accessed 2026-12-05.
- [V7] DeltaQuad, "Vehicle specifications" (DeltaQuad Evo), https://docs.deltaquad.com/evo/vehicle-specifications and https://www.deltaquad.com/resources/technical-specifications, accessed 2026-12-05.
- [V8] Wingtra, "WingtraOne Gen II Tech Specs" (distributor copy), https://www.duncan-parnell.com/media/sparsh/product_attachment/WingtraOne_Gen_II_Tech_Specs___Wingtra.pdf, accessed 2026-12-05.
- [V9] D. E. Jordan, W. Patterson, D. R. Sandlin, "An Experimental and Analytical Method for Approximate Determination of the Tilt Rotor Research Aircraft Rotor/Wing Download", NASA CR-176870, 1986, https://ntrs.nasa.gov/citations/19860020297.
- [V10] F. F. Felker, J. S. Light, "Rotor/Wing Aerodynamic Interactions in Hover", NASA TM-88255, 1986, https://ntrs.nasa.gov/citations/19860018588 (Tables 1-4, Fig. 8, spacing tests).
- [V11] M. A. McVeigh, "The V-22 Tilt-Rotor Large-Scale Rotor Performance/Wing Download Test and Comparison with Theory", 11th European Rotorcraft Forum, 1985, paper 97, https://dspace-erf.nlr.nl/server/api/core/bitstreams/365aba6d-8c8e-4669-b515-e8301911d4ae/content (download 9.3 % at 67° flap, C_d = 1.12).
