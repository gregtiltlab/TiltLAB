"""Brushed/brushless DC motor: first-order (three-constant) model.

Source: M. Drela, "First-Order DC Electric Motor Model", MIT Aero & Astro, February 2007.

    Q     = (I - I_0) / K_Q            shaft torque [N m]
    V     = I R_m + Omega / K_V        terminal voltage [V]
    eta_m = Q Omega / (V I)

with K_Q = K_V in rad/(s V) (energy conservation for the lossless motor).
Datasheets quote K_V in rpm/V, so K_V[rad/(s V)] = K_V[rpm/V] * 2 pi / 60.

Limits of this model (see docs/physics-model.md, section 6):
- I_0 is treated as constant; in reality no-load losses grow with speed.
- R_m is treated as constant; in reality it rises with winding temperature (~0.4 %/K for copper).
- No ESC switching losses, no magnetic saturation.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import pi

RPM_TO_RAD_S = 2.0 * pi / 60.0


@dataclass
class Motor:
    kv_rpm_per_v: float          # speed constant from the datasheet [rpm/V]
    r_m_ohm: float               # winding resistance [ohm]
    i0_a: float                  # no-load current [A]
    max_current_a: float | None = None   # continuous current limit from the datasheet
    mass_kg: float | None = None

    def __post_init__(self):
        if self.kv_rpm_per_v <= 0 or self.r_m_ohm < 0 or self.i0_a < 0:
            raise ValueError("Kv must be positive, R_m and I_0 non-negative")

    @property
    def kv_rad_s_per_v(self) -> float:
        return self.kv_rpm_per_v * RPM_TO_RAD_S

    @property
    def torque_constant_nm_per_a(self) -> float:
        """K_t = 1 / K_V (with K_V in rad/(s V))."""
        return 1.0 / self.kv_rad_s_per_v

    def operating_point(self, torque_nm: float, rpm: float) -> "MotorPoint":
        """Current, voltage and electrical power for a required shaft torque at a given speed."""
        if torque_nm < 0 or rpm < 0:
            raise ValueError("torque and rpm must be non-negative (no regeneration in this model)")
        omega = rpm * RPM_TO_RAD_S
        current = torque_nm / self.torque_constant_nm_per_a + self.i0_a
        voltage = current * self.r_m_ohm + omega / self.kv_rad_s_per_v
        p_el = voltage * current
        p_shaft = torque_nm * omega
        return MotorPoint(rpm, torque_nm, current, voltage, p_shaft, p_el)


@dataclass
class MotorPoint:
    rpm: float
    torque_nm: float
    current_a: float
    voltage_v: float
    shaft_power_w: float
    electrical_power_w: float

    @property
    def efficiency(self) -> float:
        return self.shaft_power_w / self.electrical_power_w if self.electrical_power_w > 0 else 0.0
