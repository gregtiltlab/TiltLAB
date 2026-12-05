"""Propulsor = propeller + motor + ESC, evaluated at a required thrust and airspeed.

Chain:  thrust, airspeed --(propeller data)--> rpm, torque
        rpm, torque      --(motor model)----->  motor current, motor voltage
        motor power      --(ESC efficiency)-->  power drawn from the battery

The ESC is still a constant efficiency (TEMPORARY, see docs/physics-model.md, section 6).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .motor import Motor, MotorPoint
from .propeller import Propeller, PropPoint


@dataclass
class Propulsor:
    propeller: Propeller
    motor: Motor
    eta_esc: float = 0.95

    def operate(self, thrust_n: float, speed_ms: float, rho: float,
                supply_voltage_v: float | None = None) -> "PropulsorPoint":
        prop = self.propeller.operating_point(thrust_n, speed_ms, rho)
        mot = self.motor.operating_point(prop.torque_nm, prop.rpm)
        warnings = []
        if supply_voltage_v is not None and mot.voltage_v > supply_voltage_v:
            warnings.append(f"OVERVOLTAGE: motor needs {mot.voltage_v:.1f} V at {prop.rpm:.0f} rpm, "
                            f"battery gives {supply_voltage_v:.1f} V (nominal)")
        if self.motor.max_current_a is not None and mot.current_a > self.motor.max_current_a:
            warnings.append(f"OVERCURRENT motor: {mot.current_a:.1f} A > "
                            f"{self.motor.max_current_a:.1f} A limit")
        if prop.extrapolated:
            warnings.append(f"{self.propeller.name}: {prop.rpm:.0f} rpm is outside the measured "
                            f"static RPM range, coefficients held at the end value")
        return PropulsorPoint(prop, mot, mot.electrical_power_w / self.eta_esc, warnings)


@dataclass
class PropulsorPoint:
    prop: PropPoint
    motor: MotorPoint
    battery_power_w: float
    warnings: list[str] = field(default_factory=list)

    @property
    def efficiency(self) -> float:
        """Overall: useful shaft power out / battery power in (excludes the propeller)."""
        return self.motor.shaft_power_w / self.battery_power_w
