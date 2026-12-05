# TiltLab physics model (v0.3)

This document lists every equation TiltLab uses, its assumptions and its limits.
Version 0.3 is a low-fidelity conceptual-design model. It is not yet validated.

Markers: **TEMPORARY** = a simplification that a later version replaces;
**[source needed]** = a claim that still lacks a reference.

Two propulsion models exist side by side. The **v0.1 model** (fixed FM, constant efficiencies)
is used when an aircraft has `lift_rotor` and no propulsor. The **v0.2 model** (measured
propeller data + motor model, section 6) is used when `lift_propulsor` / `cruise_propulsor` are given.
**v0.3** adds a physics-based transition (section 4), the tiltrotor and tiltwing configurations
(section 11) and a numerical best-range speed (section 5.2).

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

### 2.1 Download (rotor wake on the airframe) — TEMPORARY, semi-empirical

Module `download.py`; used through `Aircraft(download_fraction=k)`. Default k = 0, which
reproduces the earlier results exactly.

The wake of a lift rotor blows down on the wing, booms and fuselage below it and pushes them
down with a force D_dl. The rotors must then carry the weight plus the download:

    T = W + D_dl,   k = D_dl / T   ⇒   T = W / (1 − k)

Hover power scales with T^(3/2) (section 2), so P / P(k=0) = (1 − k)^(−3/2). Example: k = 0.08
costs 13 % hover power.

**Wake radius and velocity.** Jordan et al. [12] fitted the contraction of a hovering rotor wake as

    r(z)/R = 0.707 / √(0.5 · (2 − e^(−n·z/R))),     n = 1.19706

which gives r = R at the disk and r = R/√2 far below, the momentum-theory limit. Mass flow
in the wake tube is constant (v·πr² = v_h·πR²), so

    κ(z) = v(z)/v_h = (R / r(z))² = 2 − e^(−n·z/R)

from 1 at the disk to 2 in the far wake [1]. Cross-check: the vortex-cylinder model gives on the
axis κ = 1 + (z/R)/√(1 + (z/R)²) [13]; at z = R both give 1.70.

**Default method: total head ("stagnation", v0.4.1).** Below the disk, Bernoulli holds along every
streamline (no energy is added there), and far downstream the static pressure is ambient and the
velocity 2v_h. So every point in the wake carries the same total pressure

    p + ½ρv(z)² = p_∞ + ½ρ(2v_h)²  =  p_∞ + 2ρv_h²

Close to the rotor the wake is slower, but its static pressure is above ambient by exactly the
difference. A body that stops the jet feels the total head, whatever its depth z; the depth
only sets how much of the body lies inside the contracting wake. For each strip i with area
A_i(z) inside the wake and section drag coefficient C_d,i, with T = 2ρA v_h² (section 2):

    D_i = λ · C_d,i · 2ρv_h² · A_i   ⇒   k = λ · Σ_i C_d,i · A_i(z_i) / A

λ is **EMPIRICAL**: the 2-D C_d is measured in a wide free stream, with a large low-pressure wake
behind the body. In a jet of finite width the flow escapes sideways and the pressure behind the
body is closer to ambient, and the upper-surface pressure falls off from the stagnation line.
λ = 0.69 is calibrated on the XV-15 rotor/wing data [12]: flap 0° and 60° both give 0.69, so λ does
not depend on C_d there. Independent checks (validation.md section D1): 0.658-scale V-22, flap 67°
[20]: 9.5 % predicted, 9.1–10.3 % measured; spacing test [20]: download falls when the wing moves
down (wake contracts), +6 % / −6 % predicted against +9 % / −9 % measured at z/R = 0.22 / 0.66.

**Lower-bound method: local dynamic pressure ("dynamic", v0.4.0).** Uses only ½ρv(z)²:

    k = Σ_i C_d,i · κ(z_i)² · A_i / (4A)

It ignores the static overpressure in the near wake. It underpredicts XV-15 by a third and predicts
the wrong trend with depth (download rising with z). Kept for comparison: `method="dynamic"`.

**Other methods in the literature.** McVeigh [21] uses the measured slipstream velocity at the
wing and a radial power-series downwash; Felker & Light [20] use measured downwash with C_D ≈ 1.4 on
chordwise-flow panels and ≈ 1.0 on spanwise (fountain) panels. Both need measured downwash, which a
conceptual-design tool does not have. Felker & Light's method underpredicted XV-15 *flight* download
by about 20 % at small flap angles.

**Section drag coefficients** (2-D, flow normal to the section): airfoil with flap 0°: 1.69,
measured; 60° flap: 1.09; flat plate 1.98 [12]; 67° flap: 1.12 [21]; round tube at subcritical
Reynolds number: about 1.2 [14]. Deflecting a flap reduces download because the projected area and
the drag coefficient both drop.

**Assumptions and gaps:** uniform total head across the wake (true in momentum theory; real wakes
have a weak core near the hub and swirl); λ from one full-scale geometry with Reynolds numbers near
10⁶, applied to drone booms and wings at 10⁴–10⁵ (**not verified**; λ may differ for round tubes);
no fountain where neighbouring wakes meet (it pushes *up* on the fuselage of a quadplane between
the rotors), no spanwise flow, no ground effect; download does not change the rotor's own inflow;
about 2 % thrust loss from recirculating flow (McVeigh [21], V-22) is not included. A rotor at the
wing tip gets two thirds of the download of a centre-mounted rotor in [20]; the model gives one
half (pure geometry), so spanwise flow matters. In a vertical climb the same k is used. For
comparison, Harris [15] uses a hover download factor T/W = 1.15 (k ≈ 0.13) for a tiltrotor.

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

## 4. Transition (v0.3)

The transition is the change from rotor-borne hover to wing-borne flight ("out") and back
("in"). v0.1/v0.2 used a placeholder (section 4.7). v0.3 computes it from a force balance.

Sign conventions: x forward, z up. The **tilt angle δ** is the angle of the rotor thrust axis
above the horizontal: δ = 90° in hover (lift rotor), δ = 0° in cruise (propeller), δ > 90° when
the thrust is tilted back to brake.

### 4.1 Rotor in inclined flow (momentum theory)

The flight speed V splits into a component along the rotor axis and one in the disk plane:

- V_ax = V·cos δ  (axial, positive when the air flows through the disk in the direction of the
  induced flow, as in a climb)
- V_ip = V·|sin δ|  (in-plane, "edgewise")

Glauert's momentum theory for a disk at any angle [1, ch. 2 and 5; 17]: the mass flow through the
disk is set by the **total** velocity at the disk, U = √(V_ip² + (V_ax + v_i)²), so
T = 2ρA·U·v_i. With v_h² = T/(2ρA) this gives

    v_i · √(V_ip² + (V_ax + v_i)²) = v_h²

solved numerically (safeguarded Newton). Limits that the tests check:

- V = 0 → v_i = v_h (hover)
- V_ip = 0 → v_i = −V_ax/2 + √((V_ax/2)² + v_h²) (axial climb, section 3)
- V_ip ≫ v_h → v_i ≈ v_h²/V_ip: at speed the rotor pushes a large mass of air a little, so the
  induced power **drops** in forward flight. This is why a lift rotor needs less power at
  10 m/s than in hover.

Uniqueness: the left side grows with v_i for V_ax ≥ 0. For V_ax < 0 (thrust tilted back) its
derivative is (V_ip² + (V_ax+v_i)(V_ax+2v_i))/U; the second term has minimum −V_ax²/8, so the
root stays unique when |V_ax| ≤ √8·V_ip. With the default back-tilt limit of 15° (section 4.5)
|V_ax|/V_ip ≤ tan 15° = 0.27, far inside that limit.

Ideal power (induced + useful work): P_ideal = T·(V_ax + v_i).
If V_ax + v_i < 0 the air flows up through the disk ("windmill state"); momentum theory is not
reliable there. TiltLab then sets the induced power to zero (no energy recovery) and, on the v0.2
path, issues a warning.

### 4.2 Profile power in forward flight

v0.1 rotor model, extended (`inclined_rotor_power`):

    P_shaft = T·(V_ax + v_i)  +  T·v_h·(1/FM − 1) · (1 + 3μ² + ⅜μ⁴),     μ = V_ip / (ΩR)

- In hover the second term is the difference between the real power T·v_h/FM and the ideal
  power: P_shaft = T·v_h/FM, the v0.1 hover formula.
- **TEMPORARY:** that whole difference is treated as profile (blade drag) power. In reality
  part of it is extra induced power (non-uniform inflow, tip loss, factor κ ≈ 1.1–1.2 [1]).
  This is the "less pessimistic" climb model of section 3, now used in the transition.
- The factor (1 + 3μ² + ⅜μ⁴) follows from integrating blade-section drag power over the disk when
  the blade sees ΩR ± V_ip (reverse flow neglected) [17; 1, ch. 5]. Empirical fits that include
  radial flow along the blade use a larger μ² coefficient (values up to ~4.7 are quoted in
  helicopter texts **[source needed, not verified]**); TiltLab uses the derived 3.
- Tip speed ΩR: v0.1 path `Rotor.tip_speed_ms`, default 100 m/s (**GUESS**; small UAV
  propellers hover at roughly 60–150 m/s); v0.2 path from the computed rpm.
- Effect is small in a transition: at V_ip = 15 m/s and ΩR = 100 m/s, μ = 0.15 and the profile
  term grows by 7 %.
- **Not modelled:** the in-plane H-force (drag) of an edgewise rotor, blade flapping, the
  rotor's pitching moment, and the 15–25 % induced-power peak that real rotors show at low
  forward speed (transition to "translational lift") [1].

### 4.3 Force balance: quadplane and tiltrotor

Quasi-steady point mass, level flight, wing at a fixed attitude. At a speed V with acceleration a:

- Wing lift: L = min(W, ½ρV²S·C_L,tr), with C_L,tr = C_Lmax/1.2² by default (`cl_transition`).
  This choice makes the wing carry the full weight exactly at **V_end = 1.2·V_s**, the default end
  of the transition: the usual 20 % margin over stall [2]. **Design choice, not a law.**
- Wing drag: D = ½ρV²S·(C_D0 + k·C_L²) with C_L = L/(½ρV²S)
- Required rotor force: F_z = W − L (up), F_x = D + m·a (forward)

Quadplane: lift rotors vertical (δ = 90°) give F_z, the cruise propeller gives F_x (pure axial
flow, section 4.1 with δ = 0, or propeller data). Cruise propeller at low speed, v0.1 path: give
`cruise_rotor` (a `Rotor` with diameter and FM); without it TiltLab falls back to F_x·V/η_prop,
which is zero at V = 0 and therefore too low (warning).

Tiltrotor: one thrust vector (all rotors equal) must give both components:

    T = √(F_x² + F_z²),     δ = atan2(F_z, F_x)

So the tilt schedule is not an input: it follows from the physics. At V = 0, tan δ = g/a
(81.3° for a = 1.5 m/s²); at V_end, F_z = 0 and δ = 0.

### 4.4 Force balance: tiltwing

The wing tilts with the rotors (chord parallel to the thrust axis, **TEMPORARY**: no incidence
between wing and rotor). Angles of attack are measured from the zero-lift line (a cambered
airfoil is treated as a symmetric one shifted by α₀).

**Slipstream.** The axial induced velocity on the axis of a uniformly loaded actuator disk at a
distance z behind it is w(z) = v_i·(1 + z/√(z² + R²)): v_i at the disk, 2v_i far downstream.
This is the potential-flow result for a uniformly loaded actuator disk (section 2.1 uses the same
expression, after Branlard [13]); Rwigema [19], eq. (4.30),
uses the same expression, s = a·[1 + x/√(x² + D²/4)], for the slipstream velocity of a propeller
(checked 2026-12-05). It is exact on the axis only; off the axis the slipstream is less uniform. TiltLab uses k_z = w/v_i at z = 0.5·R (`wing_rotor_distance_r`,
**GUESS**), k_z = 1.447. Continuity (hover-based, **TEMPORARY**) shrinks the slipstream diameter to
D_s = D/√k_z. Immersed span fraction: f = min(1, n·D_s / b), b = √(AR·S).

**Local flow.** Air velocity relative to the aircraft: u_∞ = (−V, 0) outside the slipstream,
u_s = (−V − w·cos δ, −w·sin δ) inside. For the part in the slipstream

    sin α_s = V·sin δ / |u_s|

so the slipstream turns the flow toward the chord and keeps α_s well below δ. This is why a
tiltwing can fly slowly with its wing tilted far up: without slipstream the wing would be fully
stalled. Strong slipstream (high thrust, wing well covered by rotors) keeps α_s low. The wing part outside the slipstream sees α = δ.

**Wing at any angle of attack** (`wing_coefficients`):

- attached flow, |α| ≤ α_s: C_L = a·α with the lifting-line slope a = 2π / (1 + 2/(e·AR)) [18];
  α_s = C_Lmax/a. Extra drag k·C_L² (C_D0 is added once for the whole aircraft).
- flat plate, |α| ≥ α_s + 10°: C_L = ½·C_D,max·sin 2α, C_D = C_D,max·sin²α with
  C_D,max = 1.11 + 0.018·AR (Viterna & Janetzke [16], the usual high-angle model for wind turbine
  blades).
- in between: linear blend (**TEMPORARY, GUESS** for the 10° width). No hysteresis, no dynamic
  stall, no flaps.

Forces of each part: drag along the local flow, lift perpendicular to it, with dynamic pressure
½ρ|u|²·S_part. The rest of the aircraft: ½ρV²S·C_D0 backwards (conservative: C_D0 also contains
the wing's own profile drag).

**Solving.** Unknowns δ and T. For a given δ, T follows from the vertical balance (Illinois method, a safeguarded regula falsi).
For every δ = 0…105° (1° steps, plus the exact boundary tilts found by bisection) the resulting
acceleration a(δ) = F_x/m is computed. Candidates are the tilts where |a| lies between the
requested value and 2× it (**GUESS**: `TILTWING_ACCEL_RANGE`). The wing force is not monotonic
past stall, so the candidates can form several separate tilt ranges ("branches").

TiltLab walks through the transition in flight order (out: from hover at 90°, in: from cruise at
0°) and takes at each speed the candidate **closest to the previous tilt**. This gives the most
continuous tilt schedule the force balance allows. Where a branch ends, the tilt still has to
change quickly; the result reports the largest tilt rate (`max_tilt_rate_deg_s`) so it can be
compared with the tilt actuator (**not** enforced as a limit, **TEMPORARY**). The rate is measured
in flight order between points where the rotor thrust is at least 10 % of the weight (**GUESS**
threshold); in between, the thrust is too small for its direction to matter, so the actuator may
use that whole time: rate = |δ_j − δ_i| / (t_j − t_i) for consecutive "pinned" points i, j. This
removes a fake ~100° jump at the start of a back-transition, where the rotors idle. Without a previous
tilt (a single `transition_point` call) the candidate with the least energy per unit speed
change, P/|a|, is taken.

**Wing stall warning.** If a wing part is stalled while its dynamic pressure force ½ρ|u|²S_part
exceeds 5 % of the weight, TiltLab warns `WING STALL`. This is a known tiltwing problem
(buffeting, loss of roll control) and a design input, not a model error.

### 4.5 Integration over the transition

Speed steps V_i from 0 to V_end (`n_steps`, default 40). At each step the effective acceleration
a_i and the battery power P_i (all rotors + cruise propeller + avionics) are computed. Then

    Δt_i = (V_{i+1} − V_i) · ½(1/|a_i| + 1/|a_{i+1}|)
    E    = Σ ½(P_i + P_{i+1}) · Δt_i
    x    = Σ ½(V_i + V_{i+1}) · Δt_i

(trapezoidal rule; with constant a: t = V_end/a, x = V_end²/(2a)). The segment reports the
average power E/t, and its note shows the peak power. The battery current at **peak** power is
checked against the C-rate limit (`OVERCURRENT (peak)`).

**Back transition ("in").** Drag alone cannot brake hard at low speed, so the thrust may tilt back
up to `max_back_tilt_deg` (default 15°, **GUESS**) past vertical: by tilting the nacelles
(tiltrotor, tiltwing) or by pitching the aircraft up (quadplane; the change of wing angle of
attack is **ignored**). If that is not enough, the deceleration is reduced:
a = (F_x,min − D)/m with F_x,min = −F_z·tan(15°). At V_end the wing carries all the weight, so
a = −D/m: the first part of the back transition is slower than requested (warning).

The distance flown during the transition is reported but **not** subtracted from the cruise
distance (**TEMPORARY**).

### 4.6 What the transition model leaves out (summary)

Altitude change (real transitions often climb or descend), pitch dynamics and control margins,
tilt-rate limits (only reported for the tiltwing), rotor download on the wing (quadplane, tiltrotor;
`download_fraction` of section 2.1 is applied in hover and climb only), wing-rotor interference for
the quadplane and tiltrotor, rotor H-force, the low-speed induced-power bump, unequal thrust
between front and rear rotors, motor/ESC transients. The model is meant for energy and peak-power
estimates, not for control design.

### 4.7 Placeholder (kept for comparison)

`TransitionPlaceholder`: P = k·(P_hover − P_avionics) + P_avionics for a fixed duration (default
k = 1.2, 15 s). Not a physical model. For the example quadplane of `examples/` it gives 3.9 Wh per
transition, the physical model 1.1–1.7 Wh: the placeholder was pessimistic, mainly because the
wing takes over the weight within ~10 s.

## 5. Cruise and loiter (wing + cruise propeller)

### 5.1 Drag polar and special speeds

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

### 5.2 Best-range and best-endurance speed (v0.3, numerical)

The battery energy per metre is P_battery(V)/V, so the best-range speed minimises P_battery(V)/V;
the best-endurance speed minimises P_battery(V). v0.3 finds both numerically
(`Aircraft.best_range_speed()`, `best_endurance_speed()`): a scan over [1.2·V_s, 4·V_md] in 80
steps, then a golden-section search around the best point. `Cruise(speed_ms=None)`,
`Loiter(speed_ms=None)` and `max_cruise_range_m` use them.

Why V_md is not always the answer: with constant efficiency η and a constant avionics load P_a,

    P_battery/V = D(V)/η + P_a/V

Setting the derivative to zero gives **dD/dV = η·P_a/V²**. The right side is positive, so the
optimum lies where drag already rises with speed: **above V_md**. Physically, flying faster
shortens the flight time over which the avionics draw power. Without avionics (P_a = 0) the
condition is dD/dV = 0, i.e. V_md, as before. With the v0.2 propulsion model η itself depends
on V (propeller advance ratio, motor load), which shifts the optimum further; only the numerical
search handles that.

Best endurance: P_battery = D·V/η + P_a; P_a does not depend on V, so with constant η the
optimum stays V_mp = V_md/3^(1/4) (limited to ≥ 1.2·V_s).

**Assumptions:** no wind (with a headwind the best-range speed rises), level flight, the optimum
may sit on the 1.2·V_s limit (then that limit is reported). Golden-section search assumes one
minimum near the best scan point; with the nearest-RPM propeller tables (section 6.1) the cost
curve has small jumps, so the result is accurate to about one scan step in the worst case.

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

### 6.6 Propeller data in inclined flow (v0.3)

UIUC data cover axial flow only. For a tilted rotor (transition) TiltLab combines data and
momentum theory (`Propulsor.operate_inclined`), **TEMPORARY**:

1. Evaluate the data at the axial component V_ax⁺ = max(V_ax, 0) and the required thrust → rpm,
   measured shaft power P_data.
2. Split P_data into the ideal axial power T·(V_ax⁺ + v_i,ax) and the rest, P_prof (all losses).
3. Shaft power: P = T·(V_ax + v_i) + P_prof·(1 + 3μ² + ⅜μ⁴), with v_i from section 4.1 for the
   real inclined inflow and μ = V_ip/(ΩR) from the rpm of step 1.
4. Motor at that power and the rpm of step 1.

Checks: at δ = 0 (pure axial) and at V = 0 this returns exactly the measured power (tests).
Limitation: at fixed thrust a rotor in edgewise flow needs fewer rpm than in axial flow; step 4
keeps the axial rpm, so the motor operating point (and the OVERVOLTAGE check) is slightly
pessimistic.

### 6.7 v0.1 electrical chain (fallback)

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
| Transition | V_end / a for constant a; in general Σ Δt_i (section 4.5) |
| Cruise     | d / V                              |
| Loiter     | given                              |

- Segment energy: E_i = P_el,i · t_i / 3600  [Wh]
- Remaining energy: E_rest = E_usable − Σ E_i  [Wh]

The mission is feasible when E_rest ≥ 0 and no segment exceeds the battery current limit or
triggers an OVERVOLTAGE or motor OVERCURRENT warning (section 6.5). For the transition the
current check uses the peak power (section 4.5); for the other segments power is constant.

### Maximum cruise range

`max_cruise_range_m` spends all energy left after a given list of VTOL segments on cruise:

    R_max = E_rest · 3600 / P_el,cruise · V     [m]   (E_rest in Wh, P in W, V in m/s)

E_rest·3600/P_el is the time the battery can sustain cruise power; multiplied by V it gives the
distance. Battery mass does not change in flight, so P_el is constant and the formula is exact
within the model (no Breguet-type integral as for fuel aircraft).

With P_el ≈ D·V/η_total (avionics ignored) this becomes R_max ≈ E_rest·3600·η_total / D: range
is set by drag, not by speed. That is why the minimum-drag speed V_md is the best-range speed
when η is constant and avionics are ignored (section 5.2 for the general case).

**Assumptions and caveats:**
- Only the segments passed in are subtracted. Landing segments and any energy reserve must be in
  that list, or R_max ends with an empty battery.
- If E_rest < 0 the function returns 0.
- With `speed_ms=None` the speed is the numerical best-range speed of section 5.2, which accounts
  for avionics power and (v0.2 path) speed-dependent efficiency. v0.1 and v0.2 used V_md here.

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

## 11. Configurations (v0.3)

`Aircraft(configuration=...)`:

| | quadplane | tiltrotor | tiltwing |
|---|---|---|---|
| hover, climb | lift rotors, vertical | same rotors, vertical | same rotors, wing vertical |
| transition | lift rotors + cruise prop (4.3) | one tilting thrust vector (4.3) | wing + rotors tilt, slipstream (4.4) |
| cruise | cruise propulsor, T = D | the n rotors share T = D/n | as tiltrotor |
| motors in mass budget | n lift + 1 cruise | n tilting | n tilting |

Common assumptions: all rotors equal and equally loaded; the tilt mechanism mass belongs in
`airframe_mass_kg`; in cruise the stopped (quadplane) or forward-facing rotors are part of C_D0.
For tilting designs the hover rotors also serve as cruise propellers. A rotor sized for hover
(large, low pitch) is usually a poor cruise propeller: on the v0.1 path that must be reflected in
`eta_cruise_prop` (**the default 0.65 is a quadplane cruise-propeller value**), on the v0.2 path
it follows from the propeller data.

Not covered: mixed designs (e.g. two tilting front rotors + fixed rear lift rotors), tail-sitters,
wing in the slipstream during tiltwing cruise. Hover download on the wing is covered by
`download_fraction` (section 2.1) in hover and climb, but not yet in the transition (section 4.6).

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
16. L. A. Viterna, D. C. Janetzke, *Theoretical and Experimental Power from Large Horizontal-Axis Wind Turbines*, NASA TM-82944, 1982. C_D,max = 1.11 + 0.018·AR and the flat-plate post-stall model (as used in NREL AirfoilPrep: https://forums.nrel.gov/t/using-viterna-method-in-airfoilprep/1283).
17. S. Kumar, *Helicopter Aerodynamics lecture notes*, chapter "Forward Flight" (accessed 2026-12-05). Glauert inflow with shaft tilt and profile power factor (1 + 3μ² + ⅜μ⁴). https://kumar-sumeet.github.io/HeliAeroNotes/Lectures/4_ForwardFlight/ForwardFlight.html — the same results are in Leishman [1], chapters 2 and 5.
18. J. D. Anderson, *Fundamentals of Aerodynamics*, McGraw-Hill (any recent edition), chapter on finite wings: lift slope a = a₀/(1 + a₀/(π·e·AR)).
19. M. K. Rwigema, "Propeller Blade Element Momentum Theory with Vortex Wake Deflection", 27th ICAS Congress, 2010, section 2.4.4. https://www.icas.org/icas_archive/ICAS2010/PAPERS/434.PDF
20. F. F. Felker, J. S. Light, "Rotor/Wing Aerodynamic Interactions in Hover", NASA TM-88255, 1986 (AHS Annual Forum). https://ntrs.nasa.gov/citations/19860018588 (0.658-scale V-22 download, small-scale spacing tests, semi-empirical download method).
21. M. A. McVeigh, "The V-22 Tilt-Rotor Large-Scale Rotor Performance/Wing Download Test and Comparison with Theory", 11th European Rotorcraft Forum, London, 1985, paper 97. https://dspace-erf.nlr.nl/server/api/core/bitstreams/365aba6d-8c8e-4669-b515-e8301911d4ae/content
