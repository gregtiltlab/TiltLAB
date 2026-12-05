"""TiltLab v0.4 validation: compare model predictions with published data.

Run from the repository root:

    python validation/run_validation.py

Every reference value below comes from a public source; the source key (e.g. [V1]) points to
the reference list in docs/validation.md. Values marked ASSUMED are not in the source and were
chosen by us; the report lists them and shows how sensitive the result is to them.

This script only USES the tiltlab package. It does not change any model.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import pi, sqrt

from tiltlab import Aircraft, Battery, Motor, Rotor, Wing
from tiltlab.atmosphere import G, density
from tiltlab.download import (CD_AIRFOIL_NORMAL, CD_ROUND_TUBE, Obstruction, download_fraction,
                              hover_power_factor)
from tiltlab.mission import Climb, Hover, Transition, TransitionPlaceholder, run_mission
from tiltlab.rotor import INCH

RHO = density(0.0)          # ISA sea level; none of the sources give test-day density
ETA_DRIVE_DEFAULT = 0.85 * 0.95   # TiltLab v0.1 defaults: eta_motor * eta_esc
FM_DEFAULT = 0.6
DUMMY_WING = Wing(area_m2=1.0, aspect_ratio=8.0, cd0=0.03)   # hover-only cases do not use the wing


def pct(pred: float, meas: float) -> float:
    return 100.0 * (pred - meas) / meas


def ideal_hover_power(mass_kg: float, n_rotors: int, diameter_m: float, rho: float = RHO) -> float:
    """Total momentum-theory power [W] for n equal rotors carrying the weight."""
    t = mass_kg * G / n_rotors
    a = pi * diameter_m**2 / 4.0
    return n_rotors * t**1.5 / sqrt(2.0 * rho * a)


# =====================================================================================
# A. Component level: one motor + propeller on a static thrust stand
# =====================================================================================

# [V1] T-Motor MN3110 KV700 with a 12x4 propeller at 11.1 V (manufacturer test table).
# Columns: throttle, battery current [A], battery power [W], thrust [g], rpm
TMOTOR_12x4_11V = [
    (0.50, 2.1, 23.31, 320, 3600),
    (0.65, 3.7, 41.07, 500, 4500),
    (0.75, 5.3, 58.83, 630, 5000),
    (0.85, 7.2, 79.92, 780, 5700),
    (1.00, 8.9, 98.79, 890, 6100),
]
MN3110_KV700 = Motor(kv_rpm_per_v=700, r_m_ohm=0.092, i0_a=0.3)   # [V1] datasheet constants
ETA_ESC_ASSUMED = 0.95


def implied_shaft_power(p_batt: float, rpm: float, motor: Motor, eta_esc: float) -> float:
    """Shaft power from measured battery power, using the Drela motor model in reverse.

    P_motor = eta_esc * P_batt = V_m * I with V_m = I R_m + omega/K_V. Solve the quadratic
    R_m I^2 + (omega/K_V) I - P_motor = 0 for I, then P_shaft = (I - I_0) * omega/K_V.
    """
    emf = rpm / motor.kv_rpm_per_v              # back-EMF [V] = omega / K_V
    p_motor = eta_esc * p_batt
    r = motor.r_m_ohm
    i = (-emf + sqrt(emf**2 + 4.0 * r * p_motor)) / (2.0 * r)
    return (i - motor.i0_a) * emf


def case_component():
    d = 12 * INCH
    rows = []
    for thr, _amps, p_batt, thrust_g, rpm in TMOTOR_12x4_11V:
        p_ideal = ideal_hover_power(thrust_g / 1000.0, 1, d)
        p_pred = p_ideal / FM_DEFAULT / ETA_DRIVE_DEFAULT
        p_shaft = implied_shaft_power(p_batt, rpm, MN3110_KV700, ETA_ESC_ASSUMED)
        rows.append({
            "throttle": thr, "thrust_g": thrust_g, "rpm": rpm, "p_meas": p_batt,
            "p_pred": p_pred, "err": pct(p_pred, p_batt),
            "fm_x_eta": p_ideal / p_batt,
            "fm_implied": p_ideal / p_shaft,
            "eta_motor_implied": p_shaft / (ETA_ESC_ASSUMED * p_batt),
        })
    return rows


# =====================================================================================
# B. Aircraft level: hover power
# =====================================================================================


@dataclass
class HoverCase:
    key: str
    name: str
    mass_kg: float
    n_rotors: int
    diameter_in: float
    p_meas_w: float
    p_meas_note: str
    cells: int
    avionics_w: float = 10.0


HOVER_CASES = [
    HoverCase("V2", "Bauersfeld & Scaramuzza quadrotor (5.1 in)", 0.752, 4, 5.1, 130.0,
              "'needs 130 W to hover' (text, Sec. VII-A)", cells=4),
    HoverCase("V3", "Mathur & Atkins QuadPlane, quad mode (9.5 in)", 1.684, 4, 9.5, 270.2,
              "zero-speed intercept of the quad-mode power fit (Table 2 of [V4])", cells=4),
    HoverCase("V5", "Okulski & Lawrynczuk tandem-wing quadplane (12 in)", 2.9, 4, 12.0, 20.0 * 21.6,
              "'ca. 20 A' x 21.6 V nominal (6S3P Li-ion); 20 A x 18-25.2 V = 360-504 W", cells=6),
]


def case_hover():
    rows = []
    for c in HOVER_CASES:
        ac = Aircraft(mass_kg=c.mass_kg, n_lift_rotors=c.n_rotors, wing=DUMMY_WING,
                      lift_rotor=Rotor.from_inches(c.diameter_in, FM_DEFAULT),
                      battery=Battery(cells_series=c.cells, capacity_ah=5.0),
                      avionics_power_w=c.avionics_w)
        p_pred, _, _ = ac.vtol_power(0.0)
        p_ideal = ideal_hover_power(c.mass_kg, c.n_rotors, c.diameter_in * INCH)
        disk_loading = c.mass_kg * G / (c.n_rotors * pi * (c.diameter_in * INCH) ** 2 / 4)
        fm_needed = p_ideal / ((c.p_meas_w - c.avionics_w) * ETA_DRIVE_DEFAULT)
        rows.append({"case": c, "p_ideal": p_ideal, "p_pred": p_pred,
                     "err": pct(p_pred, c.p_meas_w), "disk_loading": disk_loading,
                     "fm_needed": fm_needed, "fm_x_eta": p_ideal / (c.p_meas_w - c.avionics_w)})
    return rows


# =====================================================================================
# C. Aircraft level: wing-borne cruise
# =====================================================================================

# [V3]/[V4] Mathur & Atkins QuadPlane in plane mode: about 180 W at 12 m/s airspeed
# (peak power of the plane-only traversal in Table 1 of [V4]; 7.98 kJ over 500 m gives the same
# average). Geometry from Table 1 of [V3]: span 48 in, chord 6 in, e = 0.95 (their Eq. 6).
MATHUR_PLANE = dict(mass_kg=1.684, span_m=48 * INCH, chord_m=6 * INCH, oswald=0.95,
                    speed=12.0, p_meas=180.0)


def mathur_cruise_power(cd0: float, eta_prop: float = 0.65) -> float:
    m = MATHUR_PLANE
    s = m["span_m"] * m["chord_m"]
    wing = Wing(area_m2=s, aspect_ratio=m["span_m"] ** 2 / s, cd0=cd0, oswald=m["oswald"], cl_max=1.5)
    ac = Aircraft(mass_kg=m["mass_kg"], n_lift_rotors=4, wing=wing, lift_rotor=Rotor.from_inches(9.5),
                  battery=Battery(cells_series=4, capacity_ah=2.65), eta_cruise_prop=eta_prop)
    return ac.forward_power(m["speed"])[0]


def case_mathur_cruise():
    rows = []
    for cd0, label in [(0.030, "typical clean small UAV (TiltLab example value)"),
                       (0.060, "quadplane with VTOL hardware, pessimistic"),
                       (0.300, "wind-tunnel zero-lift drag coefficient at 11 m/s [V3, Table 7]")]:
        p = mathur_cruise_power(cd0)
        rows.append({"cd0": cd0, "label": label, "p_pred": p, "err": pct(p, MATHUR_PLANE["p_meas"])})
    return rows


@dataclass
class EnduranceCase:
    key: str
    name: str
    mass_kg: float
    span_m: float
    area_m2: float
    speed: float
    endurance_min: float
    cells: int
    capacity_ah: float
    usable_fraction: float
    usable_note: str
    lift_prop_in: float          # ASSUMED, not in the source
    range_km: float | None = None


ENDURANCE_CASES = [
    EnduranceCase("V6", "MakeFlyEasy Striver (2100 mm)", 6.8, 2.10, 0.59, 19.0, 107.0,
                  6, 22.0, 0.85, "ASSUMED (TiltLab default)", lift_prop_in=15, range_km=115),
    EnduranceCase("V7", "DeltaQuad Evo, dual battery, no payload", 8.8, 2.69, 0.84, 16.54, 272.0,
                  12, 22.0, 0.90, "90 % stated by the manufacturer", lift_prop_in=16, range_km=270),
]
# The two DeltaQuad 6S packs are modelled as one 12S x 22 Ah pack: the same energy (2 x 488 Wh).


def _vtol_segments():
    """ASSUMED minimal VTOL phases for a spec-sheet flight: 30 m up and down, two transitions.

    The report was made with the v0.2 placeholder transition (1.2 x hover, 15 s); it is kept here
    so the published numbers stay reproducible. `_vtol_segments_v03` uses the v0.3 transition.
    """
    return [Climb(height_m=30, rate_ms=2.0), TransitionPlaceholder(duration_s=15),
            TransitionPlaceholder(duration_s=15), Hover(duration_s=30)]


def _vtol_segments_v03():
    """Same phases with the physics-based v0.3 transition (accel 1.5 m/s^2, default)."""
    return [Climb(height_m=30, rate_ms=2.0), Transition("out"), Transition("in"),
            Hover(duration_s=30)]


def _endurance_aircraft(c: EnduranceCase, cd0: float, eta_prop: float = 0.65) -> Aircraft:
    wing = Wing(area_m2=c.area_m2, aspect_ratio=c.span_m**2 / c.area_m2, cd0=cd0, oswald=0.8, cl_max=1.3)
    return Aircraft(mass_kg=c.mass_kg, n_lift_rotors=4, wing=wing,
                    lift_rotor=Rotor.from_inches(c.lift_prop_in, FM_DEFAULT),
                    battery=Battery(cells_series=c.cells, capacity_ah=c.capacity_ah,
                                    usable_fraction=c.usable_fraction, max_c_rate=10),
                    eta_cruise_prop=eta_prop)


def predicted_endurance_min(c: EnduranceCase, cd0: float, eta_prop: float = 0.65) -> tuple[float, float, float]:
    """(endurance [min], cruise power [W], VTOL energy [Wh]) with all remaining energy spent in cruise."""
    ac = _endurance_aircraft(c, cd0, eta_prop)
    base = run_mission(ac, _vtol_segments())
    p_cruise = ac.forward_power(c.speed)[0]
    t_vtol = sum(s.duration_s for s in base.segments)
    t_cruise = max(base.reserve_wh, 0.0) * 3600.0 / p_cruise
    return (t_vtol + t_cruise) / 60.0, p_cruise, base.total_energy_wh


def implied_cd0(c: EnduranceCase, eta_prop: float = 0.65) -> float:
    """CD0 for which TiltLab reproduces the claimed endurance (bisection; endurance falls with CD0)."""
    lo, hi = 0.001, 0.2
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if predicted_endurance_min(c, mid, eta_prop)[0] > c.endurance_min:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def case_endurance():
    rows = []
    for c in ENDURANCE_CASES:
        e_usable = c.cells * 3.7 * c.capacity_ah * c.usable_fraction
        p_avg_claim = e_usable / (c.endurance_min / 60.0)
        res = {"case": c, "e_usable": e_usable, "p_avg_claim": p_avg_claim, "by_cd0": [],
               "cd0_implied": implied_cd0(c), "cd0_implied_eta075": implied_cd0(c, 0.75)}
        for cd0 in (0.03, 0.04, 0.05):
            t, p, e_vtol = predicted_endurance_min(c, cd0)
            res["by_cd0"].append({"cd0": cd0, "t_pred": t, "p_cruise": p, "e_vtol": e_vtol,
                                  "err": pct(t, c.endurance_min)})
        wing = _endurance_aircraft(c, 0.03).wing
        res["cl"] = 2 * c.mass_kg * G / (RHO * c.speed**2 * c.area_m2)
        res["ar"] = wing.aspect_ratio
        res["wv"] = c.mass_kg * G * c.speed
        res["ld_eta"] = res["wv"] / p_avg_claim
        rows.append(res)
    return rows


# [V8] WingtraOne Gen II (tailsitter, outside TiltLab's configurations): context only.
WINGTRA = dict(mass_kg=4.5, speed=16.0, endurance_min=59.0, energy_wh=2 * 99.0)


def case_wingtra():
    out = []
    for usable in (0.85, 1.0):
        p = WINGTRA["energy_wh"] * usable / (WINGTRA["endurance_min"] / 60.0)
        out.append({"usable": usable, "p_avg": p,
                    "ld_eta": WINGTRA["mass_kg"] * G * WINGTRA["speed"] / p})
    return out


# =====================================================================================
# D. Download model (tiltlab/download.py)
# =====================================================================================

FT = 0.3048
# [V9] XV-15 tiltrotor, Jordan, Patterson & Sandlin (1986): rotor radius 12.5 ft (from tip speed
# 768.38 ft/s and 0.1022 s per revolution), wing chord 5.25 ft, wing 4.67 ft below the rotor plane.
# Measured hover download (isolated rotor + wing, H/D = inf) for flap angles 0 and 60 deg.
XV15 = dict(radius_m=12.5 * FT, chord_m=5.25 * FT, z_m=4.67 * FT,
            cases=[(0, 1.69, 0.132), (60, 1.09, 0.085)])


# [V10] Felker & Light (1986), 0.658-scale V-22 rotor and wing: R = 3.81 m, chord 1.76 m, wing about
# 0.42 R below the rotor, rotor at the wing tip, flap 67 deg; measured DL/T 0.091-0.103.
# C_d at 67 deg flap: 1.12, the value McVeigh (1985) [V11] uses for this flap angle.
V22 = dict(radius_m=3.81, chord_m=1.76, z_over_r=0.42, cd=1.12, k_meas=(0.091, 0.103))
# [V10] small-scale test: rotor over the wing centre, R = 1.067 m, chord 0.447 m; download relative
# to z/R = 0.4 measured about +9 % at z/R = 0.217 and about -9 % at z/R = 0.655.
SMALL = dict(radius_m=1.067, chord_m=0.447, z_ref=0.4, points=[(0.217, 1.09), (0.655, 0.91)])


def case_xv15():
    rows = []
    r, c, z = XV15["radius_m"], XV15["chord_m"], XV15["z_m"]
    for flap, cd, k_meas in XV15["cases"]:
        # The wing runs from below the rotor axis (nacelle) inboard, past the wake edge.
        wing = Obstruction(x_min=0.0, x_max=3 * r, y_min=-c / 2, y_max=c / 2, z_m=z, cd=cd)
        row = {"flap": flap, "cd": cd, "k_meas": k_meas}
        for m in ("dynamic", "stagnation"):
            k = download_fraction(2 * r, [wing], method=m)
            row[m] = k
            row[m + "_err"] = pct(k, k_meas)
        rows.append(row)
    return rows


def case_v22():
    r, c = V22["radius_m"], V22["chord_m"]
    wing = Obstruction(x_min=0.0, x_max=3 * r, y_min=-c / 2, y_max=c / 2, z_m=V22["z_over_r"] * r, cd=V22["cd"])
    return {m: download_fraction(2 * r, [wing], method=m) for m in ("dynamic", "stagnation")}


def case_spacing():
    r, c = SMALL["radius_m"], SMALL["chord_m"]

    def k(z_over_r, m):
        wing = Obstruction(x_min=-3 * r, x_max=3 * r, y_min=-c / 2, y_max=c / 2, z_m=z_over_r * r, cd=1.69)
        return download_fraction(2 * r, [wing], method=m)

    rows = []
    for zr, meas in SMALL["points"]:
        rows.append({"z": zr, "meas": meas,
                     **{m: k(zr, m) / k(SMALL["z_ref"], m) for m in ("dynamic", "stagnation")}})
    return rows


def k_needed(fm_needed: float, fm_model: float = FM_DEFAULT) -> float:
    """Download fraction that explains FM_needed with the rotor FM kept at fm_model.

    P ~ (W / (1 - k))^1.5 / FM, so (1 - k)^1.5 = FM_needed / FM_model.
    """
    return 1.0 - (fm_needed / fm_model) ** (2.0 / 3.0)


def generic_quadplane_k(diameter_in: float, chord_m: float, overlap_frac: float, z_over_r: float,
                        boom_d_m: float = 0.02, method: str = "stagnation") -> float:
    """ASSUMED generic layout: boom along x through the rotor axis, wing chord along x.

    overlap_frac = how far the wing reaches into the disk, as a fraction of the radius
    (0 = wing edge just touches the disk edge, 1 = wing edge under the rotor axis).
    """
    r = diameter_in * INCH / 2.0
    z = z_over_r * r
    x_edge = r * (1.0 - overlap_frac)            # wing edge position, wing extends to +x
    wing = Obstruction(x_min=x_edge, x_max=x_edge + chord_m, y_min=-10.0, y_max=10.0, z_m=z,
                       cd=CD_AIRFOIL_NORMAL, name="wing")
    boom = Obstruction(x_min=-2 * r, x_max=2 * r, y_min=-boom_d_m / 2, y_max=boom_d_m / 2, z_m=z,
                       cd=CD_ROUND_TUBE, name="boom")
    return download_fraction(2 * r, [wing, boom], method=method)


# =====================================================================================
# Report
# =====================================================================================


def main() -> None:
    print(f"ISA sea level, rho = {RHO:.3f} kg/m^3; TiltLab defaults FM = {FM_DEFAULT}, "
          f"eta_motor*eta_esc = {ETA_DRIVE_DEFAULT:.3f}, eta_prop = 0.65\n")

    print("A. T-Motor MN3110 KV700 + 12x4, 11.1 V, static [V1]")
    print("| Throttle | Thrust [g] | rpm | Measured P [W] | TiltLab P [W] | Error | FM*eta_drive | Implied FM | Implied eta_motor |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in case_component():
        print(f"| {r['throttle']:.0%} | {r['thrust_g']} | {r['rpm']} | {r['p_meas']:.1f} | {r['p_pred']:.1f} "
              f"| {r['err']:+.0f} % | {r['fm_x_eta']:.2f} | {r['fm_implied']:.2f} | {r['eta_motor_implied']:.2f} |")

    print("\nB. Hover power, whole aircraft")
    print("| Case | Mass [kg] | Rotors | Disk loading [N/m^2] | P_ideal [W] | Measured [W] | TiltLab [W] | Error | FM needed |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in case_hover():
        c = r["case"]
        print(f"| [{c.key}] {c.name} | {c.mass_kg} | {c.n_rotors} x {c.diameter_in} in | {r['disk_loading']:.0f} "
              f"| {r['p_ideal']:.0f} | {c.p_meas_w:.0f} | {r['p_pred']:.0f} | {r['err']:+.0f} % | {r['fm_needed']:.2f} |")

    print("\nC1. Mathur & Atkins QuadPlane, plane mode, 12 m/s; measured about 180 W [V3, V4]")
    print("| CD0 | Meaning | TiltLab P [W] | Error |")
    print("|---|---|---|---|")
    for r in case_mathur_cruise():
        print(f"| {r['cd0']:.3f} | {r['label']} | {r['p_pred']:.0f} | {r['err']:+.0f} % |")

    print("\nC2. Spec-sheet endurance")
    for r in case_endurance():
        c = r["case"]
        print(f"\n[{c.key}] {c.name}: {c.mass_kg} kg, S = {c.area_m2} m^2, AR = {r['ar']:.2f}, V = {c.speed} m/s, "
              f"CL = {r['cl']:.2f}, claimed {c.endurance_min:.0f} min")
        print(f"  usable energy {r['e_usable']:.0f} Wh ({c.usable_note}); average power implied by claim "
              f"{r['p_avg_claim']:.0f} W; W*V/P = (L/D)*eta_total = {r['ld_eta']:.1f}")
        print("| CD0 | Cruise P [W] | VTOL energy [Wh] | TiltLab endurance [min] | Error |")
        print("|---|---|---|---|---|")
        for b in r["by_cd0"]:
            print(f"| {b['cd0']:.2f} | {b['p_cruise']:.0f} | {b['e_vtol']:.1f} | {b['t_pred']:.0f} | {b['err']:+.0f} % |")
        print(f"  CD0 that reproduces the claim: {r['cd0_implied']:.4f} (eta_prop 0.65), "
              f"{r['cd0_implied_eta075']:.4f} (eta_prop 0.75)")

    print("\nC3. WingtraOne (tailsitter, context only) [V8]")
    for r in case_wingtra():
        print(f"  usable {r['usable']:.0%}: average power {r['p_avg']:.0f} W, (L/D)*eta_total = {r['ld_eta']:.1f}")

    print("\nD1. Download models vs XV-15 measurement [V9] (stagnation factor calibrated here)")
    print("| Flap [deg] | C_d | Measured D/T | Dynamic (v0.4.0) | Stagnation (v0.4.1) |")
    print("|---|---|---|---|---|")
    for r in case_xv15():
        print(f"| {r['flap']} | {r['cd']} | {r['k_meas']:.1%} | {r['dynamic']:.1%} ({r['dynamic_err']:+.0f} %) "
              f"| {r['stagnation']:.1%} ({r['stagnation_err']:+.0f} %) |")
    v = case_v22()
    print(f"\nD1b. 0.658-scale V-22, flap 67 deg [V10]: measured 9.1-10.3 %; dynamic {v['dynamic']:.1%}, "
          f"stagnation {v['stagnation']:.1%}")
    print("\nD1c. Rotor-wing spacing, small-scale test [V10] (download relative to z/R = 0.4)")
    print("| z/R | Measured | Dynamic | Stagnation |")
    print("|---|---|---|---|")
    for r in case_spacing():
        print(f"| {r['z']} | {r['meas']:.2f} | {r['dynamic']:.2f} | {r['stagnation']:.2f} |")

    print("\nD2. Download fraction that would explain the hover gap of section B (FM kept at 0.6)")
    print("| Case | FM needed | k needed |")
    print("|---|---|---|")
    for r in case_hover():
        print(f"| [{r['case'].key}] {r['case'].name} | {r['fm_needed']:.2f} | {k_needed(r['fm_needed']):.1%} |")

    print("\nD3. Generic quadplane (ASSUMED layout): 12 in rotor, 0.20 m chord, 20 mm boom")
    print("| Wing reaches into disk | z/R = 0.1 | z/R = 0.3 | z/R = 0.6 | hover power factor (z/R 0.3) |")
    print("|---|---|---|---|---|")
    for ov in (0.0, 0.25, 0.5, 1.0):
        ks = [generic_quadplane_k(12, 0.20, ov, zr) for zr in (0.1, 0.3, 0.6)]
        print(f"| {ov:.0%} of R | " + " | ".join(f"{k:.1%}" for k in ks)
              + f" | {hover_power_factor(ks[1]):.3f} |")


if __name__ == "__main__":
    main()
