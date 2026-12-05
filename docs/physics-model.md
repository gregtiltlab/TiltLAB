# TiltLab physics model (v0.2)

This document lists every equation TiltLab uses, its assumptions and its limits.
Version 0.2 is a low-fidelity conceptual-design model. It is not yet validated.

Markers: **TEMPORARY** = a simplification that a later version replaces;
**[source needed]** = a claim that still lacks a reference.

Two propulsion models exist side by side. The **v0.1 model** (fixed FM, constant efficiencies)
is used when an aircraft has `lift_rotor` and no propulsor. The **v0.2 model** (measured
propeller data + motor model, section 6) is used when `lift_propulsor` / `cruise_propulsor` are given.

Numbers in square brackets, such as [4], refer to the reference list at the end.

## 1. Atmosphere

ISA troposphere (0–11 km), constants as in `atmosphere.py`:
T₀ = 288.15 K, ρ₀ = 1.225 kg/m³, lapse rate L = 0.0065 K/m, g = 9.80665 m/s², R = 287.05 J/(kg·K).

- T = T₀ − L·h  [K]
- ρ = ρ₀ · (T / T₀)^n,  with n = g/(R·L) − 1 ≈ 4.256  [kg/m³]
- Temperature offset ΔT changes density at constant pressure: ρ' = ρ · T / (T + ΔT)

### Derivation of the exponent n

Three ingredients:

1. Hydrostatic balance of a thin air layer: dp = −ρ·g·dh
2. Ideal gas law: p = ρ·R·T, so ρ = p/(R·T)
3. Linear temperature profile: T = T₀ − L·h, so dh = −dT/L

Substitute (2) and (3) in (1):

    dp/p = −g/(R·T) · dh = (g/(R·L)) · dT/T

Integrate from sea level (p₀, T₀):

    p/p₀ = (T/T₀)^(g/(R·L))          g/(R·L) = 9.80665 / (287.05 · 0.0065) = 5.2559

Density follows from the ideal gas law, ρ/ρ₀ = (p/p₀)·(T₀/T):

    ρ/ρ₀ = (T/T₀)^(g/(R·L) − 1) = (T/T₀)^4.2559

The code computes n from the constants (`_EXPONENT = G / (R_AIR * LAPSE) - 1.0`), so 4.256 in
this document is a rounded result, not a separate input.

**Assumptions:** dry air, g constant with altitude, linear lapse rate (valid up to 11 km only).
**Sources:** ISO 2533 [9]; Anderson [2], chapter on the standard atmosphere.

## 2. Hover (lift rotors, v0.1 model)

Momentum theory for one rotor with disk area A producing thrust T:

- Ideal power: P_ideal = T^(3/2) / √(2ρA)
- Shaft power: P_shaft = P_ideal / FM

FM (figure of merit) covers profile drag, tip losses and non-uniform inflow.
Typical values for small UAV propellers: 0.5–0.7 (default in code: 0.6).

**Sources for the FM range:**
- Deters & Selig [4] measured static FOM for 20 micro propellers (2.5–5 in): 0.38 to 0.61, the
  best being a 5 in propeller. Larger diameters and lower pitch scored better. The same paper
  gives 0.7–0.8 for an efficient full-scale helicopter rotor, which no small propeller reached.
- Bauersfeld & Scaramuzza [5] state that "typical propellers achieve a figure of merit between
  0.5 and 0.7" and use 0.6 in their multicopter model.
- Bohorquez et al. [6] measured a best FM of only 0.42 on a purpose-built micro rotor, because
  profile drag dominates at very low Reynolds numbers.

**Uncertainty:** the 0.5–0.7 band is plausible for the 10–20 in propellers of a typical quadplane,
but the sources above do not measure that size directly. The upper end (0.7) is optimistic for
off-the-shelf propellers. FM also depends on disk loading, so compare FM values only at similar
disk loading [4]. v0.2 replaces the fixed FM with UIUC static data [3].

**Example from UIUC data:** the static file of an APC Sport 10×7 (volume 1,
`apcsp_10x7_static_2654rd.txt`, downloaded 2026-12-04) gives, with the formula of section 6.2,
FM = 0.39 at 2 077 rpm rising to 0.57 at 6 012 rpm. One propeller spans most of the quoted
range depending on RPM (Reynolds number), which is why the v0.2 model uses the measured
coefficients instead of one fixed FM.

**Assumption:** thrust is shared equally between the lift rotors and equals the aircraft weight
(no download on the wing, no interference).

**Known gaps:** rotor-rotor interference, ground effect, control margin. Download on the
wing and booms is covered by the optional model of section 2.1 (default off).

### 2.1 Download (rotor wake on the airframe) — TEMPORARY

Module `download.py`; used through `Aircraft(download_fraction=k)`. Default k = 0, which
reproduces the v0.2 results exactly.

The wake of a lift rotor blows down on the wing, booms and fuselage below it and pushes them
down with a force D_dl. The rotors must then carry the weight plus the download:

    T = W + D_dl,   k = D_dl / T   ⇒   T = W / (1 − k)

Hover power scales with T^(3/2) (section 2), so P / P(k=0) = (1 − k)^(−3/2). Example: k = 0.08
costs 13 % hover power.

**Download fraction from the geometry.** For each obstruction i (a flat strip: wing section, boom)
the wake exerts a drag

    D_i = C_d,i · ½ρ v(z_i)² · A_i

with A_i the part of the strip inside the wake at depth z_i below the rotor plane, and C_d,i the
drag coefficient of the section normal to the flow. With momentum theory T = 2ρA v_h²
(section 2, v_h = hover induced velocity) the density and the thrust cancel:

    k = Σ_i C_d,i · κ(z_i)² · A_i / (4 A),     κ(z) = v(z) / v_h

So k depends only on the geometry, not on weight or altitude. That makes it a property of the design.

**Wake velocity and radius.** Jordan et al. [12] fitted the contraction of a hovering rotor wake as

    r(z)/R = 0.707 / √(0.5 · (2 − e^(−n·z/R))),     n = 1.19706

which gives r = R at the disk and r = R/√2 far below, the momentum-theory limit. Mass flow
in the wake tube is constant (v·πr² = v_h·πR²), so

    κ(z) = (R / r(z))² = 2 − e^(−n·z/R)

This runs from 1 at the disk to 2 in the far wake (momentum theory: the far-wake velocity is twice
the disk velocity [1]). Cross-check: the classic vortex-cylinder model gives on the axis
κ = 1 + (z/R)/√(1 + (z/R)²) [13]; at z = R both give 1.70.

**Section drag coefficients** (2-D, flow normal to the section):
airfoil with flap at 0°: 1.69, measured; with 60° flap: 1.09; flat plate 1.98 [12];
round tube at subcritical Reynolds number: about 1.2 [14].

**Assumptions:** uniform velocity across the wake at each depth (in reality the wake is strongest
near 0.7–0.9 R and weak near the hub); no swirl; 2-D C_d for a short 3-D strip (overestimates);
no "fountain" (upwash where the wakes of neighbouring rotors meet, it pushes up on the fuselage);
no ground effect; the download does not change the rotor's own inflow. In a vertical climb the
same k is used, although the wake velocity at the wing is then higher (more download); and the
Transition placeholder (section 4) inherits it through the hover power.

**Validation** (validation.md section D): against the XV-15 tiltrotor wing download [12]
(13.2 % measured, flap 0°) the model gives 8.9 %, and 5.7 % against 8.5 % with 60° flap: it
**underpredicts by about one third** in both cases. The model is therefore a **lower bound**.
For comparison, Harris [15] uses a hover download factor T/W = 1.15 (k ≈ 0.13) in a tiltrotor design example.

**Where k comes from in practice:** compute it with `download_fraction()` from a sketch of the
layout, or use a value between 0.05 (rotors well clear of the wing, thin booms) and 0.15 (wing
largely under the rotors). The hover gaps of the quadplanes in validation.md correspond to
k ≈ 0.08–0.14.

## 3. Vertical climb

Momentum theory in axial climb at climb rate V_c, with hover induced velocity v_h = √(T / 2ρA):

- P_ideal = T · (V_c/2 + √((V_c/2)² + v_h²))
- P_shaft = P_ideal / FM
- Duration: t = h / V_c  (constant climb rate; acceleration at start and end ignored)

P_ideal contains the useful work T·V_c (raising the weight) plus the induced power, which drops
slightly as V_c increases.

**Assumption (conservative): the full climb power, including the useful work T·V_c, is divided
by FM.** Physically, FM describes the extra losses of a real rotor relative to the ideal disk.
Those losses are mainly profile power, which stays roughly constant when the climb rate changes.
A less pessimistic model would add the hover losses as a fixed amount:

    P_shaft ≈ P_ideal,climb + P_ideal,hover · (1/FM − 1)

TiltLab v0.1 does not do this. Effect of the choice, per unit thrust T, for v_h = 10 m/s and FM = 0.6:

| V_c   | v0.1 (÷ FM) | alternative | v0.1 overestimates by |
|-------|-------------|-------------|-----------------------|
| 2 m/s | 18.4·T      | 17.7·T      | ≈ 4 %                 |
| 5 m/s | 21.3·T      | 19.5·T      | ≈ 10 %                |

The overestimate grows with V_c/v_h. A climb segment is short, so the effect on total mission
energy is small, and it errs on the safe side. **TEMPORARY** for the v0.1 model.

**v0.2 model:** an axial climb is the same flow condition as a wind-tunnel test, so the propeller
data are evaluated directly at J = V_c/(nD) (section 6) and the FM assumption above is not used.
**Source:** Leishman [1], chapter 2 (axial climb) and the definition of figure of merit.

## 4. Transition (placeholder)

**TEMPORARY:** P = k · (P_hover − P_avionics) + P_avionics for a fixed duration (default k = 1.2, 15 s).
Avionics power is not multiplied by k.
This is NOT a physical model. Planned for v0.3: a speed schedule from hover to cruise with
wing lift build-up and rotor power in edgewise/inclined flow.

## 5. Cruise and loiter (wing + cruise propeller)

Parabolic drag polar, level flight (L = W):

- C_L = 2W / (ρV²S)
- C_D = C_D0 + k·C_L²,  k = 1 / (π·AR·e)
- D = ½ρV²S·C_D
- P_shaft = D·V / η_prop  (v0.1 model, constant η_prop)
- v0.2 model: propeller data at thrust T = D and airspeed V (section 6), so η_prop follows from the data
- Cruise duration: t = d / V  (constant speed, no climb or descent within the segment)
- Loiter duration: given by the user

C_D0 is the zero-lift drag of the **whole** aircraft, including stopped VTOL rotors and booms.
For quadplanes this is often 30–60 % higher than for the clean airframe.

**Sources for the C_D0 penalty, and how strong they are:**
- Pollet et al. [7] give total C_D0 = 0.031 for a fixed-wing VTOL (quadplane-type) concept and
  0.023 for a pure fixed wing in the same design framework: about 35 % higher. Part of that
  difference comes from the different sizing of the two concepts, not only from VTOL hardware.
- Westcott et al. [8] tested a wing with booms, motors and stopped lift propellers in a wind
  tunnel: maximum L/D about 33 % lower than the clean wing, and drag up to 30 % higher when the
  stopped propellers stand perpendicular to the flow instead of aligned with it.

**Uncertainty:** the lower part of the range (≈ 30–35 %) is supported by [7] and [8].
**The upper end (60 %) has no source yet.** Treat it as a pessimistic guess for poorly faired
designs (blades not aligned with the flow, unfaired motors, large booms). The penalty depends
strongly on how the lift propellers are parked. Until the v0.4 validation, run cases at both
ends of the range.

Special speeds:

- Stall: V_s = √(2W / (ρ·S·C_Lmax))
- Minimum drag = best range for electric aircraft: V_md = √(2W/(ρS)) · (k/C_D0)^(1/4)
- Minimum power = best endurance: V_mp = V_md / 3^(1/4), limited to ≥ 1.2·V_s

**Known gap (v0.2 model):** propeller and motor efficiency now change with speed, so the true
best-range speed is where P_battery(V)/V is minimal, which can differ from V_md. TiltLab still
uses V_md as the default cruise speed.

## 6. Propulsion

### 6.1 Propeller data (v0.2)

Source: UIUC Propeller Database [3]. The data are not bundled with TiltLab, because the
redistribution terms are not stated; users download them. UIUC uses the standard coefficient
definitions [11] (n in rev/s, D in m):

- J = V / (nD)
- C_T = T / (ρ n² D⁴)
- C_P = P / (ρ n³ D⁵)
- η = J·C_T / C_P

File formats: static files have columns `RPM CT CP`; wind-tunnel files have columns
`J CT CP eta`, one file per RPM (the RPM is the last number in the file name).

Interpolation, all **TEMPORARY**:

- J = 0: static table, linear in RPM. Outside the measured RPM range the end value is held
  and the result is flagged as extrapolated.
- J > 0: the wind-tunnel table with the RPM closest to the operating RPM, linear in J.
  No interpolation between RPMs, so Reynolds effects are captured only stepwise.
- Between J = 0 and the first measured J: linear blend between the static value and the first
  wind-tunnel point.
- Beyond the largest measured J: not allowed (error). There C_T approaches zero and the
  propeller approaches windmilling.
- Axial inflow only. Lift rotors in edgewise forward flight are not covered (v0.3).

### 6.2 Figure of merit from static data

Substitute T = C_T ρn²D⁴ and A = πD²/4 into P_ideal = T^(3/2)/√(2ρA):

P_ideal = C_T^(3/2) ρ n³ D⁵ / √(π/2)

Dividing by P = C_P ρ n³ D⁵ gives

FM = C_T^(3/2) / (C_P · √(π/2))

### 6.3 Operating point

Given a required thrust T and axial speed V, solve C_T(J, n)·ρn²D⁴ = T for n by bisection.
At fixed V, thrust increases monotonically with n in normal propeller operation, so the root
is unique. Then P = C_P ρ n³ D⁵ and torque Q = P / (2πn).

### 6.4 Motor (v0.2)

Source: Drela [10].
Three constants from the motor datasheet: K_V [rpm/V], winding resistance R_m [Ω] and
no-load current I₀ [A]. With K_V converted to rad/(s·V) (×2π/60) and ω the shaft speed in rad/s:

- Torque: Q = (I − I₀) / K_V, so I = Q·K_V + I₀ (torque constant K_t = 1/K_V)
- Voltage: V_m = I·R_m + ω / K_V (resistive drop + back-EMF)
- Electrical power: P_m = V_m · I = Q·ω + I²R_m + I₀·ω/K_V
  (shaft power + copper loss + no-load loss)
- Efficiency: η_m = Q·ω / (V_m·I)

Drela's model has separate K_Q and K_V; energy conservation for a lossless motor requires
K_Q = K_V, which TiltLab assumes.

**TEMPORARY / known gaps:** I₀ is constant (in reality no-load losses grow with speed),
R_m is constant (copper resistance rises with temperature), no magnetic saturation.

### 6.5 ESC and limits

- Battery power per propulsor: P_batt = P_m / η_ESC, default η_ESC = 0.95 **TEMPORARY**
  (constant; real ESC losses depend on current and throttle) **[source needed]** for the value.
- Voltage check: the ESC can only reduce voltage, so V_m ≤ V_battery is required. TiltLab
  compares with the **nominal** pack voltage; under load the voltage sags, so this check is
  optimistic. Violation → `OVERVOLTAGE`, mission not feasible.
- Motor current check against the datasheet limit, if given → `OVERCURRENT motor`.

### 6.6 v0.1 electrical chain (fallback)

Used when no propulsor is given:

- P_electrical = P_shaft / (η_motor · η_ESC) + P_avionics
- Defaults: η_motor = 0.85, η_ESC = 0.95, P_avionics = 10 W **[source needed]**

## 7. Battery

- E = n_series · V_cell,nominal · C  [Wh]
- Usable energy = E · usable fraction (default 0.85)
- Current: I = P_electrical / V_nominal
- Current check: I ≤ C · C-rate_max

**Known gaps:** voltage sag under load, Peukert effect, temperature, ageing.

## 8. Mass

Two options:

- v0.1: total mass m given directly (`mass_kg`); component masses are ignored.
- v0.2 mass budget: m = m_airframe + m_payload + m_battery + n_lift·m_lift motor + m_cruise motor.
  m_airframe covers everything not listed separately (structure, wiring, avionics, ESCs,
  propellers). Battery.mass_kg is required in this mode.

Weight W = m·g. Hover power scales with W^(3/2) (section 2), so extra battery mass costs more
than proportionally in hover: the core trade-off of battery sizing.

## 9. Mission

Each segment i has an electrical power P_el,i [W] and a duration t_i [s]:

| Segment    | Duration t_i                       |
|------------|------------------------------------|
| Hover      | given                              |
| Climb      | h / V_c                            |
| Transition | given (placeholder, default 15 s)  |
| Cruise     | d / V                              |
| Loiter     | given                              |

- Segment energy: E_i = P_el,i · t_i / 3600  [Wh]
- Remaining energy: E_rest = E_usable − Σ E_i  [Wh]

The mission is feasible when E_rest ≥ 0 and no segment exceeds the battery current limit or
triggers an OVERVOLTAGE or motor OVERCURRENT warning (section 6.5).

### Maximum cruise range

`max_cruise_range_m` spends all energy left after a given list of VTOL segments on cruise:

    R_max = E_rest · 3600 / P_el,cruise · V     [m]   (E_rest in Wh, P in W, V in m/s)

E_rest·3600/P_el is the time the battery can sustain cruise power; multiplied by V it gives the
distance. Battery mass does not change in flight, so P_el is constant and the formula is exact
within the model (no Breguet-type integral as for fuel aircraft).

With P_el ≈ D·V/η_total (avionics ignored) this becomes R_max ≈ E_rest·3600·η_total / D: range
is set by drag, not by speed. That is why the minimum-drag speed V_md is the best-range speed.

**Assumptions and caveats:**
- Only the segments passed in are subtracted. Landing segments and any energy reserve must be in
  that list, or R_max ends with an empty battery.
- If E_rest < 0 the function returns 0.
- Avionics power is constant, so the true best-range speed is slightly above V_md (a fixed power
  drain favours flying a bit faster). v0.1 ignores this; the effect is small when
  P_avionics ≪ P_cruise.
- v0.1 model: η_prop is constant with speed. v0.2 model: see the known gap in section 5.

## Validation plan (v0.4)

1. Hover power vs UIUC static propeller data (target: within ±15 %).
2. Cruise power vs published quadplane flight logs.
3. Full mission vs at least two documented builds.

First results: [validation.md](validation.md). In short: with the defaults, TiltLab overpredicts
the power of an isolated propeller on a test stand (+16 to +29 %) but underpredicts the hover power
of whole quadplanes (-4 to -20 %), probably because download and interference are not modelled.
Cruise with C_D0 = 0.03 and η_prop = 0.65 reproduces two commercial spec sheets within -15 to +2 %.

## 10. Formulas used only for validation

These formulas are in `validation/run_validation.py`. They do not change any TiltLab prediction;
they turn published measurements into numbers that can be compared with TiltLab inputs.

### 10.1 Implied figure of merit

From a measured electrical hover power P_meas (avionics power P_av subtracted) and the drive efficiency η_drive:

    FM_needed = P_ideal / ((P_meas − P_av) · η_drive),     P_ideal = n · (W/n)^(3/2) / √(2ρA)

This is the FM value for which the v0.1 model (sections 2 and 6.6) reproduces the measurement.
It lumps every installation loss (download, interference, control) into FM.

### 10.2 Drela motor model in reverse

A test table gives battery power P_batt and rpm, but not shaft power. With an assumed ESC efficiency,
the motor input is P_m = η_ESC · P_batt. Section 6.4 gives V_m = I·R_m + ω/K_V, so

    P_m = V_m · I = R_m · I² + (ω/K_V) · I   ⇒   I = (−e + √(e² + 4·R_m·P_m)) / (2·R_m),   e = ω/K_V

and the shaft power is P_shaft = (I − I₀) · e (torque (I − I₀)/K_V times ω). Then FM = P_ideal / P_shaft.
**Assumptions:** η_ESC = 0.95 (assumed), I₀ and R_m constant (section 6.4 gaps). Because I₀ is in reality
larger at high rpm, this method overestimates η_motor and P_shaft, and therefore underestimates FM.
**Source:** Drela [10].

### 10.3 Lift-to-drag times efficiency from endurance

In level flight L = W and P_el ≈ D·V / η_total (avionics neglected), with D = W / (L/D). So

    (L/D) · η_total = W · V / P_el,      P_el ≈ E_usable / t_endurance

This needs no drag model and no efficiency assumption, so it is a model-free check of spec-sheet claims.
It averages over the whole flight, including the VTOL phases, so it slightly underestimates the cruise value.
**Source:** follows from section 5; Anderson [2].

### 10.4 Implied zero-lift drag coefficient

The C_D0 for which the mission model of section 9 reproduces a claimed endurance. Endurance falls
monotonically with C_D0, so it is found by bisection between 0.001 and 0.2. Only the ratio C_D/η_prop
determines cruise power, so the implied C_D0 is valid only together with the η_prop that was used.

## References

1. J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press, 2006. Momentum theory, axial climb, figure of merit.
2. J. D. Anderson, *Aircraft Performance and Design*, McGraw-Hill, 1999. Standard atmosphere, drag polar, minimum-drag and minimum-power speeds.
3. J. B. Brandt, R. W. Deters, G. K. Ananda, O. D. Dantsker, M. S. Selig (downloaded 2026-12-04), *UIUC Propeller Database*, Vols 1–4, University of Illinois at Urbana-Champaign. https://m-selig.ae.illinois.edu/props/propDB.html
4. R. W. Deters, M. S. Selig, "Static Testing of Micro Propellers", AIAA Paper 2008-6246, 26th AIAA Applied Aerodynamics Conference, 2008. https://m-selig.ae.illinois.edu/pubs/DetersSelig-2008-AIAA-2008-6246-MicroProps.pdf
5. L. Bauersfeld, D. Scaramuzza, "Range, Endurance, and Optimal Speed Estimates for Multicopters", IEEE Robotics and Automation Letters, 2022. https://arxiv.org/abs/2109.04741
6. F. Bohorquez, P. Samuel, J. Sirohi, D. Pines, L. Rudd, R. Perel, "Design, Analysis and Hover Performance of a Rotary Wing Micro Air Vehicle", Journal of the American Helicopter Society, April 2003, pp. 80–90.
7. F. Pollet, S. Delbecq, M. Budinger, J.-M. Moschetta, J. Liscouët, "A Common Framework for the Design Optimization of Fixed-Wing, Multicopter and VTOL UAV Configurations", ICAS 2022, paper 0383. https://www.icas.org/icas_archive/ICAS2022/data/papers/ICAS2022_0383_paper.pdf
8. O. Westcott, S. Krishna, R. Entwistle, M. Ferraro, "Aerodynamic performance of aircraft wings with stationary vertical lift propellers", Aerospace Science and Technology 141, 108552, 2023. https://doi.org/10.1016/j.ast.2023.108552
9. ISO 2533:1975, *Standard Atmosphere*.
10. M. Drela, *First-Order DC Electric Motor Model*, MIT Aero & Astro, February 2007. https://web.mit.edu/drela/Public/web/qprop/motor1_theory.pdf
11. B. W. McCormick, *Aerodynamics, Aeronautics, and Flight Mechanics*, 2nd ed., Wiley, 1995. Propeller coefficient definitions (recommended by the UIUC database).
12. D. E. Jordan, W. Patterson, D. R. Sandlin, "An Experimental and Analytical Method for Approximate Determination of the Tilt Rotor Research Aircraft Rotor/Wing Download", NASA CR-176870, California Polytechnic State University, May 1986. https://ntrs.nasa.gov/citations/19860020297 (wake contraction eq. 26; 2-D section C_d at α = −90°; XV-15 download measurements).
13. E. Branlard, A. R. Meyer Forsting, "Using a cylindrical vortex model to assess the induction zone in front of aligned and yawed rotors", Proceedings of EWEA Offshore 2015, eq. 13. https://core.ac.uk/download/43256204.pdf
14. S. F. Hoerner, *Fluid-Dynamic Drag*, published by the author, 1965. Drag of circular cylinders at subcritical Reynolds number.
15. F. D. Harris, *Tiltrotor Conceptual Design*, NASA/CR-2017-219474, 2017. Hover download factor 1.15. https://rotorcraft.arc.nasa.gov/Publications/files/Harris%20CR-2017-219474_Final.pdf
