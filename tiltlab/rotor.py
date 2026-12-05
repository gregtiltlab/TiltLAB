"""Hover power from momentum theory, corrected with a figure of merit.

Ideal induced power for one rotor producing thrust T:

    P_ideal = T^(3/2) / sqrt(2 * rho * A)

The figure of merit FM = P_ideal / P_shaft accounts for profile drag, tip losses and
non-uniform inflow. Small UAV propellers typically reach FM 0.5-0.7.
"""

from dataclasses import dataclass
from math import pi, sqrt

INCH = 0.0254


@dataclass
class Rotor:
    diameter_m: float
    figure_of_merit: float = 0.6

    def __post_init__(self):
        if self.diameter_m <= 0:
            raise ValueError("diameter must be positive")
        if not 0.0 < self.figure_of_merit <= 1.0:
            raise ValueError("figure of merit must be in (0, 1]")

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
