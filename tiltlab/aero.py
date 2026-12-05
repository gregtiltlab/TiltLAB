"""Fixed-wing cruise: parabolic drag polar and power required.

    CL = 2 W / (rho V^2 S)
    CD = CD0 + k CL^2,   k = 1 / (pi AR e)
    D  = 0.5 rho V^2 S CD
    P_shaft = D V / eta_prop

For an electric aircraft (constant mass), range is maximised at minimum drag,
which is the speed where CD0 = k CL^2.
"""

from dataclasses import dataclass
from math import pi, sqrt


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


def best_range_speed(weight_n: float, wing: Wing, rho: float) -> float:
    """Minimum-drag speed [m/s]: best range for an electric aircraft (no wind)."""
    return sqrt(2.0 * weight_n / (rho * wing.area_m2)) * (wing.k / wing.cd0) ** 0.25


def cruise_power(weight_n: float, wing: Wing, rho: float, speed: float, eta_prop: float = 0.7) -> float:
    """Shaft power [W] to fly level at `speed`."""
    if speed <= stall_speed(weight_n, wing, rho):
        raise ValueError("cruise speed is at or below stall speed")
    return drag(weight_n, wing, rho, speed) * speed / eta_prop
