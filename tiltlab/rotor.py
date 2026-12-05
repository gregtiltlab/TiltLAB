"""Hover power from momentum theory, corrected with a figure of merit.

Ideal induced power for one rotor producing thrust T:

    P_ideal = T^(3/2) / sqrt(2 * rho * A)

The figure of merit FM = P_ideal / P_shaft accounts for profile drag, tip losses and
non-uniform inflow. Small UAV propellers typically reach FM 0.5-0.7.

v0.3 adds a rotor in inclined flow (forward flight with the disk at any tilt), see
`inclined_induced_velocity` and `inclined_rotor_power`, and docs/physics-model.md, section 4.
"""

from dataclasses import dataclass
from math import cos, pi, sin, sqrt

INCH = 0.0254


@dataclass
class Rotor:
    diameter_m: float
    figure_of_merit: float = 0.6
    # GUESS (v0.3): blade tip speed Omega*R in hover, only used for the advance ratio mu in the
    # forward-flight profile-power term. Small UAV propellers hover at roughly 60-150 m/s.
    tip_speed_ms: float = 100.0

    def __post_init__(self):
        if self.diameter_m <= 0:
            raise ValueError("diameter must be positive")
        if not 0.0 < self.figure_of_merit <= 1.0:
            raise ValueError("figure of merit must be in (0, 1]")
        if self.tip_speed_ms <= 0:
            raise ValueError("tip speed must be positive")

    @classmethod
    def from_inches(cls, diameter_in: float, figure_of_merit: float = 0.6) -> "Rotor":
        return cls(diameter_in * INCH, figure_of_merit)

    @property
    def disk_area(self) -> float:
        return pi * self.diameter_m**2 / 4.0


def hover_power(thrust_n: float, rotor: Rotor, rho: float) -> float:
    """Shaft power [W] for ONE rotor producing thrust_n in hover."""
    if thrust_n < 0:
        raise ValueError("thrust must be non-negative")
    p_ideal = thrust_n**1.5 / sqrt(2.0 * rho * rotor.disk_area)
    return p_ideal / rotor.figure_of_merit


def induced_velocity(thrust_n: float, rotor: Rotor, rho: float) -> float:
    """Hover induced velocity [m/s] at the rotor disk."""
    return sqrt(thrust_n / (2.0 * rho * rotor.disk_area))


# ---------------------------------------------------------------- v0.3: inclined flow

PROFILE_K = 3.0   # profile power grows as (1 + 3 mu^2 + 3/8 mu^4), see physics-model.md 4.2


def inflow_components(speed_ms: float, tilt_rad: float) -> tuple[float, float]:
    """Split the flight speed into (axial, in-plane) components at the rotor disk.

    tilt = angle of the thrust axis above the horizontal: 90 deg = lift rotor / hover,
    0 deg = propeller in cruise. Level flight, flight path horizontal. The axial component is
    positive when the air flows through the disk in the same direction as the induced flow
    (like a climb); it becomes negative when the rotor is tilted back past vertical.
    """
    return speed_ms * cos(tilt_rad), abs(speed_ms * sin(tilt_rad))


def inclined_induced_velocity(thrust_n: float, area_m2: float, rho: float,
                              speed_ms: float, tilt_rad: float) -> float:
    """Glauert / momentum theory: v_i = v_h^2 / sqrt(V_ip^2 + (V_ax + v_i)^2).

    Solved by bisection. For |V_ax| <= 2.8 V_ip, or V_ax >= 0, the left side grows with v_i, so
    the root is unique (physics-model.md 4.1). Hover: v_i = v_h. Pure axial: climb formula.
    """
    if thrust_n <= 0:
        return 0.0
    vh2 = thrust_n / (2.0 * rho * area_m2)
    v_ax, v_ip = inflow_components(speed_ms, tilt_rad)

    def f(v):
        return v * sqrt(v_ip**2 + (v_ax + v) ** 2) - vh2

    lo, hi = 0.0, sqrt(vh2) + abs(v_ax) + 1.0
    while f(hi) < 0:
        hi *= 2.0
    v = min(sqrt(vh2), hi)
    for _ in range(100):               # Newton, safeguarded by the bracket [lo, hi]
        fv = f(v)
        if fv < 0:
            lo = v
        else:
            hi = v
        s_ = sqrt(v_ip**2 + (v_ax + v) ** 2)
        d = s_ + v * (v_ax + v) / s_ if s_ > 0 else 1.0
        v_new = v - fv / d if d > 0 else 0.5 * (lo + hi)
        if not lo < v_new < hi:
            v_new = 0.5 * (lo + hi)
        if abs(v_new - v) < 1e-12 * max(v, 1.0):
            return v_new
        v = v_new
    return v


def profile_factor(mu: float) -> float:
    """Growth of blade profile power with advance ratio mu = V_ip / (Omega R)."""
    return 1.0 + PROFILE_K * mu**2 + 0.375 * mu**4


def inclined_rotor_power(thrust_n: float, rotor: Rotor, rho: float,
                         speed_ms: float, tilt_rad: float) -> float:
    """Shaft power [W] of ONE rotor (v0.1-type model) at any speed and disk tilt.

        P = T (V_ax + v_i)  +  T v_h (1/FM - 1) (1 + 3 mu^2 + 3/8 mu^4)
            induced+useful     profile losses, fixed at their hover value, grown with mu

    In hover (V = 0) this equals T v_h / FM, the v0.1 hover formula.
    TEMPORARY: all non-ideal hover losses are treated as profile losses (see docs, 4.2).
    """
    if thrust_n <= 0:
        return 0.0
    v_ax, v_ip = inflow_components(speed_ms, tilt_rad)
    vh = induced_velocity(thrust_n, rotor, rho)
    vi = inclined_induced_velocity(thrust_n, rotor.disk_area, rho, speed_ms, tilt_rad)
    p_ind = max(thrust_n * (v_ax + vi), 0.0)
    p_prof = thrust_n * vh * (1.0 / rotor.figure_of_merit - 1.0)
    return p_ind + p_prof * profile_factor(v_ip / rotor.tip_speed_ms)
