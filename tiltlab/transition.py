"""Physics-based transition between hover and wing-borne flight (v0.3).

Quasi-steady point-mass model (physics-model.md, section 4). The transition is cut into speed
steps from V = 0 to V_end. At every step the forces on the aircraft must balance:

    horizontal:  sum of thrust and aerodynamic forces in x = m a
    vertical:    sum of thrust and aerodynamic forces in z = W

From that balance follow the rotor thrust, the tilt angle and the power. Time follows from
dt = dV / |a|, energy from E = integral of P dt (trapezoidal rule).

Per configuration:
- quadplane: wing fixed. Lift rotors vertical carry W - L_wing, the cruise propeller gives
  D + m a. To decelerate harder than drag allows, the aircraft pitches up: the lift-rotor thrust
  tilts back (max `Aircraft.max_back_tilt_deg`).
- tiltrotor: wing fixed. One thrust vector (all rotors) balances both directions, which fixes
  the tilt angle: tan(tilt) = (W - L_wing) / (D + m a).
- tiltwing: wing and rotors tilt together. Part of the wing sits in the slipstream, which
  lowers its angle of attack. Tilt and thrust are solved together.

TEMPORARY simplifications (all listed in the docs): no pitch dynamics or control margins,
no tilt-rate limit, rotors share thrust equally, no rotor-wing interference for quadplane and
tiltrotor, H-force (in-plane drag) of edgewise rotors ignored, altitude constant.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, degrees, hypot, radians, sin, sqrt, tan

from .aero import section_force, stall_speed
from .rotor import inclined_induced_velocity

HALF_PI = radians(90.0)


@dataclass
class TransitionPoint:
    speed_ms: float
    accel_ms2: float               # effective (signed) acceleration at this speed
    tilt_deg: float                # thrust axis of the (lift/tilting) rotors above horizontal
    rotor_thrust_n: float          # total thrust of the lift / tilting rotors
    cruise_thrust_n: float         # quadplane cruise propeller (0 for tilt configurations)
    wing_lift_n: float             # vertical force from the wing
    power_w: float                 # battery power incl. avionics
    alpha_deg: float | None = None  # tiltwing: angle of attack of the wing part in the slipstream
    rpm: float | None = None
    warnings: list[str] = field(default_factory=list)


@dataclass
class TransitionResult:
    points: list[TransitionPoint]
    duration_s: float
    energy_wh: float
    distance_m: float
    v_end_ms: float
    warnings: list[str] = field(default_factory=list)
    max_tilt_rate_deg_s: float = 0.0     # largest tilt change per second between speed steps

    @property
    def average_power_w(self) -> float:
        return self.energy_wh * 3600.0 / self.duration_s if self.duration_s > 0 else 0.0

    @property
    def peak_power_w(self) -> float:
        return max(p.power_w for p in self.points)

    def table(self) -> str:
        lines = [f"{'V':>6}{'a':>7}{'tilt':>7}{'T_rot':>8}{'T_cr':>7}{'L_wing':>8}{'P':>8}  alpha",
                 f"{'[m/s]':>6}{'[m/s2]':>7}{'[deg]':>7}{'[N]':>8}{'[N]':>7}{'[N]':>8}{'[W]':>8}  [deg]"]
        for p in self.points:
            al = "" if p.alpha_deg is None else f"{p.alpha_deg:6.1f}"
            lines.append(f"{p.speed_ms:6.1f}{p.accel_ms2:7.2f}{p.tilt_deg:7.1f}{p.rotor_thrust_n:8.1f}"
                         f"{p.cruise_thrust_n:7.1f}{p.wing_lift_n:8.1f}{p.power_w:8.0f}  {al}")
        lines.append(f"duration {self.duration_s:.1f} s, energy {self.energy_wh:.2f} Wh, "
                     f"distance {self.distance_m:.0f} m, peak {self.peak_power_w:.0f} W, "
                     f"max tilt rate {self.max_tilt_rate_deg_s:.0f} deg/s")
        return "\n".join(lines)


# ---------------------------------------------------------------- fixed wing (quadplane, tiltrotor)

def _transition_cl(ac) -> float:
    return ac.cl_transition if ac.cl_transition is not None else ac.wing.cl_max / 1.2**2


def _fixed_wing_point(ac, v: float, a: float) -> TransitionPoint:
    w, m, rho, wing = ac.weight_n, ac.total_mass_kg, ac.rho, ac.wing
    q_s = 0.5 * rho * v**2 * wing.area_m2
    lift = min(w, q_s * _transition_cl(ac))
    cl = lift / q_s if q_s > 0 else 0.0
    d = q_s * (wing.cd0 + wing.k * cl**2)
    fz = w - lift
    fx = d + m * a
    fx_min = -fz * tan(radians(ac.max_back_tilt_deg))
    if fx < fx_min:                       # cannot decelerate this hard: less deceleration
        fx = fx_min
        a = (fx - d) / m
    warnings: list[str] = []
    if ac.configuration == "quadplane" and fx >= 0:
        p_rot, rpm, w1 = ac.rotor_group_power(fz, v, HALF_PI)
        p_cr, w2 = ac.cruise_prop_power(fx, v)
        tilt, t_rot, t_cr = HALF_PI, fz, fx
        warnings += w1 + w2
    else:                                 # tiltrotor, or quadplane pitched up to brake
        t_rot, t_cr = hypot(fx, fz), 0.0
        tilt = atan2(fz, fx) if t_rot > 1e-9 * w else 0.0
        p_rot, rpm, w1 = ac.rotor_group_power(t_rot, v, tilt)
        p_cr = 0.0
        warnings += w1
    return TransitionPoint(v, a, degrees(tilt), t_rot, t_cr, lift,
                           p_rot + p_cr + ac.avionics_power_w, None, rpm, warnings)


# ---------------------------------------------------------------- tiltwing

def slipstream_geometry(ac) -> tuple[float, float]:
    """(velocity factor k_z, immersed wing fraction) for the tiltwing.

    Axial induced velocity on the axis of a uniformly loaded actuator disk, at a distance z
    behind it: w(z) = v_i (1 + z / sqrt(z^2 + R^2)), so k_z = w / v_i (1 at the disk, 2 far
    downstream). Continuity (hover-based) shrinks the slipstream diameter to D / sqrt(k_z).
    The immersed span fraction is n D_s / b, at most 1 (rotors side by side, no overlap).
    """
    z = ac.wing_rotor_distance_r
    kz = 1.0 + z / sqrt(z * z + 1.0)
    span = sqrt(ac.wing.aspect_ratio * ac.wing.area_m2)
    frac = min(1.0, ac.n_lift_rotors * ac.rotor_diameter_m / sqrt(kz) / span)
    return kz, frac


def _tiltwing_forces(ac, v: float, tilt: float, thrust: float):
    rho, wing = ac.rho, ac.wing
    kz, frac = slipstream_geometry(ac)
    area_rotor = 3.141592653589793 * ac.rotor_diameter_m**2 / 4.0
    vi = inclined_induced_velocity(thrust / ac.n_lift_rotors, area_rotor, rho, v, tilt)
    w_s = kz * vi
    nx, nz = cos(tilt), sin(tilt)
    fx_s, fz_s, al_s, st_s = section_force(-v - w_s * nx, -w_s * nz, tilt,
                                           frac * wing.area_m2, rho, wing)
    fx_f, fz_f, al_f, st_f = section_force(-v, 0.0, tilt, (1.0 - frac) * wing.area_m2, rho, wing)
    q_body = 0.5 * rho * v**2 * wing.area_m2 * wing.cd0     # CD0 of the whole aircraft
    fx = thrust * nx + fx_s + fx_f - q_body
    fz = thrust * nz + fz_s + fz_f
    q_s = 0.5 * rho * ((v + w_s * nx) ** 2 + (w_s * nz) ** 2) * frac * wing.area_m2
    q_f = 0.5 * rho * v**2 * (1.0 - frac) * wing.area_m2
    stall = (st_s and q_s > 0.05 * ac.weight_n) or (st_f and q_f > 0.05 * ac.weight_n)
    return fx, fz, fz_s + fz_f, al_s, stall


def _tiltwing_thrust(ac, v: float, tilt: float) -> float | None:
    """Thrust that balances the vertical forces at this tilt, or None."""
    w = ac.weight_n

    def g(t):
        return _tiltwing_forces(ac, v, tilt, t)[1] - w

    a, b = 0.0, 4.0 * w
    fa, fb = g(a), g(b)
    if fa > 1e-9 * w or fb < 0:
        return None
    if fa >= 0:
        return a
    # Illinois method (regula falsi that halves the stale end): converges in ~6-10 force
    # evaluations instead of 45 for bisection. The bracket [a, b] always holds the root.
    side = 0
    c = a
    for _ in range(100):
        c = (fa * b - fb * a) / (fa - fb)
        fc = g(c)
        if abs(fc) < 1e-10 * w or b - a < 1e-12 * w:
            return c
        if (fc > 0) == (fb > 0):
            b, fb = c, fc
            if side == -1:
                fa *= 0.5
            side = -1
        else:
            a, fa = c, fc
            if side == +1:
                fb *= 0.5
            side = +1
    return c


# GUESS: the tiltwing may accelerate (or brake) up to this factor times the requested value.
# This freedom lets it follow a continuous tilt schedule instead of jumping between solution
# branches of the force balance (physics-model.md 4.4).
TILTWING_ACCEL_RANGE = 2.0


def _tiltwing_candidates(ac, v: float, a_min: float, a_max: float, sign: float):
    """(cost, tilt, thrust, a) for every tilt where vertical balance holds and the resulting
    acceleration magnitude lies in [a_min, a_max]. Cost = P / |a| = energy per m/s gained."""
    m = ac.total_mass_kg
    max_tilt = HALF_PI + radians(ac.max_back_tilt_deg)
    n = 105
    grid = [max_tilt * i / n for i in range(n + 1)]

    def state(tilt):
        t = _tiltwing_thrust(ac, v, tilt)
        if t is None:
            return None
        return t, sign * _tiltwing_forces(ac, v, tilt, t)[0] / m    # |a| along the wanted direction

    states = [state(x) for x in grid]
    pts = [(x, st) for x, st in zip(grid, states) if st is not None]
    # add the exact tilts where |a| crosses a_min or a_max
    for i in range(n):
        s0, s1 = states[i], states[i + 1]
        if s0 is None or s1 is None:
            continue
        for bound in (a_min, a_max):
            if (s0[1] > bound) == (s1[1] > bound):
                continue
            lo, hi, above_lo = grid[i], grid[i + 1], s0[1] > bound
            ok = True
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                sm = state(mid)
                if sm is None:
                    ok = False
                    break
                if (sm[1] > bound) == above_lo:
                    lo = mid
                else:
                    hi = mid
            if ok:
                x = 0.5 * (lo + hi)
                sx = state(x)
                if sx is not None:
                    pts.append((x, (sx[0], min(max(sx[1], a_min), a_max)
                                    if abs(sx[1] - bound) < 1e-6 * max(bound, 1) else sx[1])))
    out = []
    for tilt, (t, a_abs) in pts:
        if a_min * (1 - 1e-6) <= a_abs <= a_max * (1 + 1e-6):
            p, rpm, warns = ac.rotor_group_power(t, v, tilt)
            out.append(((p + ac.avionics_power_w) / a_abs, tilt, t, sign * a_abs, p, rpm, warns))
    return out


def _tiltwing_point(ac, v: float, a: float, prev_tilt: float | None = None) -> TransitionPoint:
    """Tilt and thrust at speed v. Every tilt where the vertical forces balance and |a| lies
    between the requested value and TILTWING_ACCEL_RANGE times it is a candidate.

    Choice: the candidate closest to the tilt of the previous speed step (`prev_tilt`), so the
    tilt schedule is as continuous as the physics allows. Without `prev_tilt`, the candidate
    with the least energy per unit speed change, P/|a|. If no tilt reaches the requested |a|,
    the request is lowered step by step (warning)."""
    sign = 1.0 if a >= 0 else -1.0
    a_req = abs(a)
    for k in range(10):
        a_min = a_req * (1.0 - k / 10.0)
        cands = _tiltwing_candidates(ac, v, a_min, TILTWING_ACCEL_RANGE * a_req, sign)
        if cands:
            break
    else:
        raise ValueError(f"tiltwing: no force balance found at {v:.1f} m/s")
    if prev_tilt is None:
        choice = min(cands, key=lambda c: c[0])
    else:
        choice = min(cands, key=lambda c: (abs(c[1] - prev_tilt), c[0]))
    _, tilt, t, a_eff, p, rpm, warns = choice
    _, _, lift, alpha, stall = _tiltwing_forces(ac, v, tilt, t)
    warns = list(warns)
    if k:
        warns.append(f"acceleration below request: max {abs(a_eff):.2f} m/s^2 at {v:.1f} m/s")
    if stall:
        warns.append(f"WING STALL: part of the tiltwing is stalled at {v:.1f} m/s "
                     f"(slipstream alpha {degrees(alpha):.0f} deg)")
    return TransitionPoint(v, a_eff, degrees(tilt), t, 0.0, lift, p + ac.avionics_power_w,
                           degrees(alpha), rpm, warns)


# ---------------------------------------------------------------- whole transition

def transition_point(ac, speed_ms: float, accel_ms2: float,
                     prev_tilt_deg: float | None = None) -> TransitionPoint:
    """Force balance and power at one speed, for a signed acceleration.
    prev_tilt_deg (tiltwing only): tilt at the previous step, to keep the schedule continuous."""
    if ac.configuration == "tiltwing":
        prev = None if prev_tilt_deg is None else radians(prev_tilt_deg)
        return _tiltwing_point(ac, speed_ms, accel_ms2, prev)
    return _fixed_wing_point(ac, speed_ms, accel_ms2)


def _max_tilt_rate(flight_order: list[TransitionPoint], min_thrust_n: float) -> float:
    """Largest tilt rate the actuator must deliver [deg/s], walking in flight order.

    While the rotors give almost no thrust (below `min_thrust_n`, 10 % of the weight) their tilt
    angle hardly matters for the force balance, so the actuator can move them during that time.
    The rate is therefore measured between points where the thrust pins the tilt, using all the
    time that passed in between. Without this rule, a back-transition that starts with idle rotors
    shows a fake jump of ~100 deg in one speed step.
    """
    ref_tilt, ref_t, t, rate = flight_order[0].tilt_deg, 0.0, 0.0, 0.0
    for p0, p1 in zip(flight_order, flight_order[1:]):
        t += abs(p1.speed_ms - p0.speed_ms) * 0.5 * (1 / abs(p0.accel_ms2) + 1 / abs(p1.accel_ms2))
        if p1.rotor_thrust_n >= min_thrust_n and t > ref_t:
            rate = max(rate, abs(p1.tilt_deg - ref_tilt) / (t - ref_t))
            ref_tilt, ref_t = p1.tilt_deg, t
    return rate


def transition_profile(ac, direction: str = "out", accel_ms2: float = 1.5,
                       v_end_ms: float | None = None, n_steps: int = 40) -> TransitionResult:
    """Integrate the transition between V = 0 and v_end (default 1.2 V_s)."""
    if v_end_ms is None:
        v_end_ms = 1.2 * stall_speed(ac.weight_n, ac.wing, ac.rho)
    a = accel_ms2 if direction == "out" else -accel_ms2
    speeds = [v_end_ms * i / n_steps for i in range(n_steps + 1)]
    # Walk in flight order (out: 0 -> v_end, in: v_end -> 0) so each step knows the previous
    # tilt; start from hover (90 deg) or from cruise attitude (0 deg).
    order = speeds if direction == "out" else speeds[::-1]
    prev = 90.0 if direction == "out" else 0.0
    walked = []
    for v in order:
        pt = transition_point(ac, v, a, prev)
        prev = pt.tilt_deg
        walked.append(pt)
    pts = walked if direction == "out" else walked[::-1]
    t = e = x = 0.0
    for p0, p1 in zip(pts, pts[1:]):
        dv = p1.speed_ms - p0.speed_ms
        dt = dv * 0.5 * (1.0 / abs(p0.accel_ms2) + 1.0 / abs(p1.accel_ms2))
        t += dt
        e += 0.5 * (p0.power_w + p1.power_w) * dt
        x += 0.5 * (p0.speed_ms + p1.speed_ms) * dt
    if direction == "in":
        pts = pts[::-1]
    max_rate = _max_tilt_rate(pts, 0.1 * ac.weight_n)
    seen, warnings = set(), []
    for p in pts:
        for w in p.warnings:
            key = w.split(":")[0][:25]
            if key not in seen:
                seen.add(key)
                warnings.append(f"{w} (first at {p.speed_ms:.1f} m/s)")
    reduced = [p for p in pts if abs(p.accel_ms2) < accel_ms2 * (1 - 1e-6)]
    if reduced:
        warnings.append(f"|acceleration| below the requested {accel_ms2:g} m/s^2 at "
                        f"{len(reduced)} of {len(pts)} speeds (drag and {ac.max_back_tilt_deg:.0f} "
                        f"deg back tilt or force balance limit it)")
    return TransitionResult(pts, t, e / 3600.0, x, v_end_ms, warnings, max_rate)
