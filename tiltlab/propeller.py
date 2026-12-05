"""Propeller performance from measured coefficient tables (UIUC Propeller Database format).

Definitions used by the UIUC database (n in revolutions per second, D in metres):

    J   = V / (n D)                  advance ratio
    C_T = T / (rho n^2 D^4)          thrust coefficient
    C_P = P / (rho n^3 D^5)          power coefficient
    eta = J C_T / C_P                propeller efficiency

The database is NOT bundled with TiltLab (its redistribution terms are not stated).
Download the files you need from https://m-selig.ae.illinois.edu/props/propDB.html and load them
with `load_uiuc_static` and `load_uiuc_performance`.

TEMPORARY SIMPLIFICATIONS (see docs/physics-model.md, section 6):
- Forward-flight (J > 0) data: the table measured at the RPM closest to the operating RPM is
  used, no interpolation between RPMs (Reynolds-number effects are only captured stepwise).
- Between J = 0 (static table) and the first measured J, coefficients are interpolated linearly.
- Only axial inflow. Edgewise flow (lift rotors in forward flight) is not covered.
- Outside the measured RPM range the static table is held constant at its end value and the
  result is flagged as extrapolated.
"""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass, field
from math import pi, sqrt
from pathlib import Path

INCH = 0.0254


def _interp(x: float, xs: list[float], ys: list[float]) -> tuple[float, bool]:
    """Linear interpolation; clamps outside the range and reports whether it clamped."""
    if x <= xs[0]:
        return ys[0], x < xs[0]
    if x >= xs[-1]:
        return ys[-1], x > xs[-1]
    i = bisect_left(xs, x)
    f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    return ys[i - 1] + f * (ys[i] - ys[i - 1]), False


def _read_table(path: str | Path, n_cols: int) -> list[list[float]]:
    rows = []
    for line in Path(path).read_text().splitlines():
        parts = line.split()
        if not parts or line.lstrip().startswith("#"):
            continue
        try:
            rows.append([float(p) for p in parts[:n_cols]])
        except ValueError:
            continue          # header line such as "RPM CT CP" or "J CT CP eta"
    if len(rows) < 2:
        raise ValueError(f"{path}: fewer than two data rows")
    return rows


@dataclass
class StaticTable:
    rpm: list[float]
    ct: list[float]
    cp: list[float]


@dataclass
class PerformanceTable:
    rpm: float
    j: list[float]
    ct: list[float]
    cp: list[float]


def load_uiuc_static(path: str | Path) -> StaticTable:
    """Read a UIUC static file (columns: RPM CT CP)."""
    rows = sorted(_read_table(path, 3))
    return StaticTable([r[0] for r in rows], [r[1] for r in rows], [r[2] for r in rows])


def load_uiuc_performance(path: str | Path, rpm: float) -> PerformanceTable:
    """Read a UIUC wind-tunnel file (columns: J CT CP eta). The RPM is in the file name."""
    rows = sorted(_read_table(path, 3))
    return PerformanceTable(rpm, [r[0] for r in rows], [r[1] for r in rows], [r[2] for r in rows])


@dataclass
class Propeller:
    name: str
    diameter_m: float
    static: StaticTable
    performance: list[PerformanceTable] = field(default_factory=list)
    mass_kg: float | None = None

    @classmethod
    def from_inches(cls, name: str, diameter_in: float, static: StaticTable,
                    performance: list[PerformanceTable] | None = None) -> "Propeller":
        return cls(name, diameter_in * INCH, static, performance or [])

    @property
    def disk_area(self) -> float:
        return pi * self.diameter_m**2 / 4.0

    @property
    def max_j(self) -> float:
        return max((t.j[-1] for t in self.performance), default=0.0)

    def coefficients(self, j: float, rpm: float) -> tuple[float, float, bool]:
        """(C_T, C_P, extrapolated) at advance ratio j and rotational speed rpm."""
        ct0, ext1 = _interp(rpm, self.static.rpm, self.static.ct)
        cp0, _ = _interp(rpm, self.static.rpm, self.static.cp)
        if j <= 0.0:
            return ct0, cp0, ext1
        if not self.performance:
            raise ValueError(f"{self.name}: no forward-flight data loaded, cannot evaluate J > 0")
        table = min(self.performance, key=lambda t: abs(t.rpm - rpm))
        if j > table.j[-1]:
            raise ValueError(f"{self.name}: J = {j:.3f} is beyond the measured range "
                             f"(max {table.j[-1]:.3f} at {table.rpm:.0f} rpm)")
        if j < table.j[0]:
            f = j / table.j[0]
            return (ct0 + f * (table.ct[0] - ct0), cp0 + f * (table.cp[0] - cp0), ext1)
        ct, _ = _interp(j, table.j, table.ct)
        cp, _ = _interp(j, table.j, table.cp)
        return ct, cp, ext1

    def thrust(self, rpm: float, speed_ms: float, rho: float) -> float:
        n = rpm / 60.0
        ct, _, _ = self.coefficients(speed_ms / (n * self.diameter_m), rpm)
        return ct * rho * n**2 * self.diameter_m**4

    def _thrust_or_low(self, rpm: float, speed_ms: float, rho: float) -> float:
        """Thrust, or -inf when J lies beyond the measured data (there C_T is near or below zero)."""
        try:
            return self.thrust(rpm, speed_ms, rho)
        except ValueError:
            return float("-inf")

    def operating_point(self, thrust_n: float, speed_ms: float, rho: float) -> "PropPoint":
        """Find the RPM at which the propeller gives `thrust_n` at axial speed `speed_ms`.

        Bisection on RPM. Thrust grows with RPM at fixed airspeed for every propeller in
        normal operation, which makes the root unique.
        """
        if thrust_n <= 0:
            raise ValueError("thrust must be positive")
        d = self.diameter_m
        rpm_hi = 100_000.0
        if speed_ms > 0:
            if self.max_j <= 0:
                raise ValueError(f"{self.name}: no forward-flight data loaded")
            rpm_lo = speed_ms / (self.max_j * d) * 60.0 * (1 + 1e-9)   # lowest RPM still inside the data
        else:
            rpm_lo = 1.0
        if self._thrust_or_low(rpm_lo, speed_ms, rho) > thrust_n:
            raise ValueError(f"{self.name}: required thrust is below the measured range at "
                             f"{speed_ms:.1f} m/s (propeller would be close to windmilling)")
        if self._thrust_or_low(rpm_hi, speed_ms, rho) < thrust_n:
            raise ValueError(f"{self.name}: cannot reach {thrust_n:.1f} N below {rpm_hi:.0f} rpm")
        for _ in range(100):
            mid = 0.5 * (rpm_lo + rpm_hi)
            if self._thrust_or_low(mid, speed_ms, rho) < thrust_n:
                rpm_lo = mid
            else:
                rpm_hi = mid
            if rpm_hi - rpm_lo < 1e-6 * rpm_hi:
                break
        rpm = 0.5 * (rpm_lo + rpm_hi)
        n = rpm / 60.0
        j = speed_ms / (n * d)
        ct, cp, extrapolated = self.coefficients(j, rpm)
        power = cp * rho * n**3 * d**5
        return PropPoint(rpm, j, ct, cp, ct * rho * n**2 * d**4, power, power / (2 * pi * n),
                         speed_ms, extrapolated)


@dataclass
class PropPoint:
    rpm: float
    j: float
    ct: float
    cp: float
    thrust_n: float
    shaft_power_w: float
    torque_nm: float
    speed_ms: float
    extrapolated: bool

    @property
    def efficiency(self) -> float:
        """Propulsive efficiency T V / P (zero in hover by definition)."""
        return self.thrust_n * self.speed_ms / self.shaft_power_w

    @property
    def figure_of_merit(self) -> float:
        """Static figure of merit, from momentum theory: FM = C_T^1.5 / (C_P sqrt(pi/2))."""
        return static_figure_of_merit(self.ct, self.cp)


def static_figure_of_merit(ct: float, cp: float) -> float:
    """FM = P_ideal / P_measured, written in UIUC coefficients (derivation in physics-model.md)."""
    return ct**1.5 / (cp * sqrt(pi / 2.0))
