"""Fixed-wing cruise: parabolic drag polar and power required.

    CL = 2 W / (rho V^2 S)
    CD = CD0 + k CL^2,   k = 1 / (pi AR e)
    D  = 0.5 rho V^2 S CD
    P_shaft = D V / eta_prop

For an electric aircraft (constant mass), range is maximised at minimum drag,
which is the speed where CD0 = k CL^2.
"""

from dataclasses import dataclass
from math import atan2, cos, pi, radians, sin, sqrt


@dataclass
class Wing:
    area_m2: float
    aspect_ratio: float
    cd0: float              # zero-lift drag coefficient of the WHOLE aircraft, incl. VTOL booms/rotors
    oswald: float = 0.8
    cl_max: float = 1.2

    @property
    def k(self) -> float:
        return 1.0 / (pi * self.aspect_ratio * self.oswald)


def lift_coefficient(weight_n: float, wing: Wing, rho: float, speed: float) -> float:
    return 2.0 * weight_n / (rho * speed**2 * wing.area_m2)


def drag(weight_n: float, wing: Wing, rho: float, speed: float) -> float:
    cl = lift_coefficient(weight_n, wing, rho, speed)
    cd = wing.cd0 + wing.k * cl**2
    return 0.5 * rho * speed**2 * wing.area_m2 * cd


def stall_speed(weight_n: float, wing: Wing, rho: float) -> float:
    return sqrt(2.0 * weight_n / (rho * wing.area_m2 * wing.cl_max))


def min_drag_speed(weight_n: float, wing: Wing, rho: float) -> float:
    """Minimum-drag speed V_md [m/s]."""
    return sqrt(2.0 * weight_n / (rho * wing.area_m2)) * (wing.k / wing.cd0) ** 0.25


def best_range_speed(weight_n: float, wing: Wing, rho: float) -> float:
    """Minimum-drag speed V_md [m/s] (name kept from v0.1).

    V_md is the best-range speed only with constant propulsive efficiency and no constant power
    load. Since v0.3 the mission segments use `Aircraft.best_range_speed()`, which minimises
    battery energy per metre numerically (physics-model.md, section 5.2).
    """
    return sqrt(2.0 * weight_n / (rho * wing.area_m2)) * (wing.k / wing.cd0) ** 0.25


def cruise_power(weight_n: float, wing: Wing, rho: float, speed: float, eta_prop: float = 0.7) -> float:
    """Shaft power [W] to fly level at `speed`."""
    if speed <= stall_speed(weight_n, wing, rho):
        raise ValueError("cruise speed is at or below stall speed")
    return drag(weight_n, wing, rho, speed) * speed / eta_prop


# ---------------------------------------------------------------- v0.3: full-range wing aero
#
# Needed for the tiltwing, whose wing sees every angle of attack from 0 to 90 deg and beyond
# during transition. Section 4.4 of physics-model.md. The angle alpha is measured from the
# zero-lift line (TEMPORARY: a cambered airfoil is treated as a symmetric one shifted by alpha_0).

STALL_BLEND_DEG = 10.0     # GUESS: width of the band in which lift falls from CL_max to flat plate


def lift_slope(wing: Wing) -> float:
    """Finite-wing lift slope [1/rad], lifting-line: a = a0 / (1 + a0 / (pi e AR)), a0 = 2 pi."""
    a0 = 2.0 * pi
    return a0 / (1.0 + a0 / (pi * wing.oswald * wing.aspect_ratio))


def flat_plate_cd_max(wing: Wing) -> float:
    """Drag coefficient of the wing at 90 deg: Viterna & Janetzke, CD_max = 1.11 + 0.018 AR."""
    return 1.11 + 0.018 * min(wing.aspect_ratio, 50.0)


def stall_angle(wing: Wing) -> float:
    """Angle of attack [rad] (from zero lift) where the linear lift reaches CL_max."""
    return wing.cl_max / lift_slope(wing)


def wing_coefficients(alpha_rad: float, wing: Wing) -> tuple[float, float, bool]:
    """(CL, CD_extra, stalled) of the wing at any angle of attack in (-180, 180] deg.

    CD_extra excludes the zero-lift drag CD0, which the caller adds once for the whole aircraft.
    - |alpha| <= alpha_s: CL = a alpha, CD_extra = k CL^2 (attached flow, parabolic polar)
    - |alpha| >= alpha_s + 10 deg: flat plate, CL = CD_max/2 sin(2 alpha), CD = CD_max sin^2(alpha)
    - in between: linear blend (TEMPORARY, no real stall model: no hysteresis, no dynamic stall)
    """
    a = alpha_rad
    sign = 1.0
    if a < 0:                      # symmetric wing: CL odd, CD even in alpha
        a, sign = -a, -1.0
    cdm = flat_plate_cd_max(wing)
    a_s = stall_angle(wing)
    a_b = a_s + radians(STALL_BLEND_DEG)
    cl_fp, cd_fp = 0.5 * cdm * sin(2 * a), cdm * sin(a) ** 2
    if a <= a_s:
        cl = lift_slope(wing) * a
        return sign * cl, wing.k * cl**2, False
    if a >= a_b:
        return sign * cl_fp, cd_fp, True
    f = (a - a_s) / (a_b - a_s)
    cl_b, cd_b = 0.5 * cdm * sin(2 * a_b), cdm * sin(a_b) ** 2
    cl = wing.cl_max + f * (cl_b - wing.cl_max)
    cd = wing.k * wing.cl_max**2 + f * (cd_b - wing.k * wing.cl_max**2)
    return sign * cl, cd, True


def section_force(ux: float, uz: float, chord_angle_rad: float, area_m2: float, rho: float,
                  wing: Wing) -> tuple[float, float, float, bool]:
    """Lift + drag force (Fx, Fz) [N] on a wing part in a local flow u = (ux, uz).

    u is the velocity of the AIR relative to the aircraft (x forward, z up), e.g. (-V, 0) in
    still air. The chord points along (cos c, sin c). Returns (Fx, Fz, alpha_rad, stalled).
    Drag acts along u, lift perpendicular to u (rotated +90 deg from the "from" direction).
    """
    speed = sqrt(ux * ux + uz * uz)
    if speed < 1e-12:
        return 0.0, 0.0, 0.0, False
    dx, dz = -ux / speed, -uz / speed                     # direction the air comes from
    cx, cz = cos(chord_angle_rad), sin(chord_angle_rad)
    alpha = atan2(dx * cz - dz * cx, dx * cx + dz * cz)
    cl, cd, stalled = wing_coefficients(alpha, wing)
    q_s = 0.5 * rho * speed**2 * area_m2
    lx, lz = -dz, dx                                      # lift direction
    return q_s * (cl * lx - cd * dx), q_s * (cl * lz - cd * dz), alpha, stalled
