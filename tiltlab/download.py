"""Hover download: the rotor wake pushes down on the wing, booms and fuselage below it.

TEMPORARY, semi-empirical model (see docs/physics-model.md, section 2.1).

The lift rotors must carry the weight AND the download force D_dl:

    T = W + D_dl = W / (1 - k),        k = D_dl / T  (download fraction)

Wake geometry (Jordan, Patterson & Sandlin, NASA CR-176870, 1986, eq. 26), with mass conservation:

    r(z) / R = 1 / sqrt(kappa(z)),     kappa(z) = v(z) / v_h = 2 - exp(-n z / R),  n = 1.19706

Two methods for the force on a strip i of area A_i inside the wake at depth z_i:

"stagnation" (default, v0.4.1). Below the disk every streamline of the wake carries the
total pressure p_inf + 1/2 rho (2 v_h)^2 (Bernoulli downstream of the disk; momentum theory).
A body that stops the jet feels that total head, whatever its depth; its depth only changes
how much of it lies inside the (contracting) wake. With T = 2 rho A v_h^2:

    k = lambda * sum_i C_d,i * A_i(z_i) / A_disk,      lambda = 0.69 (EMPIRICAL)

lambda corrects the 2-D free-stream C_d for a body in a finite jet. It is calibrated on the
XV-15 rotor/wing download (Jordan et al. 1986, flap 0 and 60 deg give the same 0.69) and checked
against the 0.658-scale V-22 test of Felker & Light (NASA TM-88255, 1986): 9.4 % predicted,
9.1-10.3 % measured. See docs/validation.md, section D.

"dynamic" (v0.4.0, lower bound). Uses only the local dynamic pressure 1/2 rho v(z)^2:

    k = sum_i C_d,i * kappa(z_i)^2 * A_i(z_i) / (4 A_disk)

It underpredicts XV-15 download by a third and gets the trend with depth wrong.

Not modelled: radial non-uniformity of the wake, swirl, the fountain where neighbouring
wakes meet, spanwise flow along the wing, ground effect, recirculation of the deflected flow
into the rotor (about 2 % thrust loss for the V-22, McVeigh 1985).
"""

from __future__ import annotations

from dataclasses import dataclass
from math import exp, pi, sqrt

CONTRACTION_N = 1.19706          # Jordan et al. (1986), eq. 26
LAMBDA_STAGNATION = 0.69         # EMPIRICAL, calibrated on XV-15 data (Jordan et al. 1986)
METHODS = ("stagnation", "dynamic")

# Section drag coefficients normal to the flow (alpha = -90 deg), 2-D values
CD_AIRFOIL_NORMAL = 1.69         # airfoil, flap 0 deg; Jordan et al. (1986), measured
CD_FLAT_PLATE_NORMAL = 1.98      # flat plate; Jordan et al. (1986) model study
CD_ROUND_TUBE = 1.2              # circular cylinder, subcritical Re (1e4-2e5); Hoerner (1965)


def wake_velocity_ratio(z_over_r: float) -> float:
    """kappa = v(z) / v_h: wake velocity at depth z below the disk, relative to hover inflow."""
    if z_over_r < 0:
        raise ValueError("z must be below the rotor (z >= 0)")
    return 2.0 - exp(-CONTRACTION_N * z_over_r)


def wake_radius_ratio(z_over_r: float) -> float:
    """r(z) / R: contracted wake radius at depth z (mass conservation with wake_velocity_ratio)."""
    return 1.0 / sqrt(wake_velocity_ratio(z_over_r))


@dataclass
class Obstruction:
    """A rectangle in the plane below ONE rotor, in rotor-centred coordinates [m].

    x and y are horizontal axes through the rotor axis (any orientation you like);
    z_m is the depth of the obstruction below the rotor plane.
    Example: a wing whose leading edge lies 5 cm behind the rotor axis, chord 0.2 m, extending far
    to both sides: x_min=0.05, x_max=0.25, y_min=-10, y_max=10.
    """

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_m: float
    cd: float = CD_AIRFOIL_NORMAL
    name: str = ""

    def __post_init__(self):
        if self.x_max <= self.x_min or self.y_max <= self.y_min:
            raise ValueError("obstruction needs x_max > x_min and y_max > y_min")
        if self.z_m < 0 or self.cd < 0:
            raise ValueError("z must be >= 0 and cd >= 0")


def circle_rectangle_overlap(radius: float, x_min: float, x_max: float,
                             y_min: float, y_max: float, n: int = 4000) -> float:
    """Area [m^2] of a rectangle that lies inside a circle centred at the origin.

    Midpoint rule over x of the chord length; error < 0.1 % for n = 4000.
    """
    a, b = max(x_min, -radius), min(x_max, radius)
    if b <= a:
        return 0.0
    dx = (b - a) / n
    area = 0.0
    for i in range(n):
        x = a + (i + 0.5) * dx
        h = sqrt(max(radius**2 - x**2, 0.0))
        lo, hi = max(y_min, -h), min(y_max, h)
        if hi > lo:
            area += (hi - lo) * dx
    return area


def download_fraction(rotor_diameter_m: float, obstructions: list[Obstruction],
                      method: str = "stagnation") -> float:
    """k = D_download / T for one rotor (TEMPORARY model; see module docstring).

    method="stagnation" (default): total-head model with the empirical factor LAMBDA_STAGNATION.
    method="dynamic": local dynamic pressure only; a lower bound (v0.4.0 behaviour).
    """
    if rotor_diameter_m <= 0:
        raise ValueError("diameter must be positive")
    if method not in METHODS:
        raise ValueError(f"method must be one of {METHODS}")
    r = rotor_diameter_m / 2.0
    a_disk = pi * r**2
    k = 0.0
    for ob in obstructions:
        kappa = wake_velocity_ratio(ob.z_m / r)
        r_wake = r * wake_radius_ratio(ob.z_m / r)
        a = circle_rectangle_overlap(r_wake, ob.x_min, ob.x_max, ob.y_min, ob.y_max)
        if method == "stagnation":
            k += LAMBDA_STAGNATION * ob.cd * a / a_disk
        else:
            k += ob.cd * kappa**2 * a / (4.0 * a_disk)
    if k >= 1.0:
        raise ValueError(f"download fraction {k:.2f} >= 1: the rotor cannot lift itself")
    return k


def thrust_factor(k: float) -> float:
    """T / W = 1 / (1 - k)."""
    if not 0.0 <= k < 1.0:
        raise ValueError("download fraction must be in [0, 1)")
    return 1.0 / (1.0 - k)


def hover_power_factor(k: float) -> float:
    """P / P(k=0) = (1 / (1 - k))^1.5, from P ~ T^1.5 (momentum theory, fixed FM)."""
    return thrust_factor(k) ** 1.5
