"""Propulsor = propeller + motor + ESC, evaluated at a required thrust and airspeed.

Chain:  thrust, airspeed --(propeller data)--> rpm, torque
        rpm, torque      --(motor model)----->  motor current, motor voltage
        motor power      --(ESC efficiency)-->  power drawn from the battery

The ESC is still a constant efficiency (TEMPORARY, see docs/physics-model.md, section 6).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import pi, sqrt

from .motor import Motor, MotorPoint
from .propeller import Propeller, PropPoint
from .rotor import inclined_induced_velocity, inflow_components, profile_factor


@dataclass
class Propulsor:
    propeller: Propeller
    motor: Motor
    eta_esc: float = 0.95

    def operate(self, thrust_n: float, speed_ms: float, rho: float,
                supply_voltage_v: float | None = None) -> "PropulsorPoint":
        prop = self.propeller.operating_point(thrust_n, speed_ms, rho)
        return self._finish(prop, supply_voltage_v)

    def operate_inclined(self, thrust_n: float, speed_ms: float, tilt_rad: float, rho: float,
                         supply_voltage_v: float | None = None) -> "PropulsorPoint":
        """Operating point with the disk tilted: axial data + momentum-theory correction (v0.3).

        Measured data only exist for axial flow. TEMPORARY hybrid (physics-model.md 6.6):
        1. propeller data at the axial speed component V_ax+ = max(V_ax, 0) -> rpm, P_data
        2. split P_data into ideal power T (V_ax+ + v_i,ax) and the rest = profile losses
        3. replace the ideal part by T (V_ax + v_i) with the Glauert v_i for the real inclined
           inflow, and grow the profile part with (1 + 3 mu^2 + 3/8 mu^4), mu = V_ip / (Omega R)
        4. motor at that power and the rpm of step 1 (rpm change in edgewise flow ignored)
        """
        v_ax, v_ip = inflow_components(speed_ms, tilt_rad)
        v_data = max(v_ax, 0.0)
        prop = self.propeller.operating_point(thrust_n, v_data, rho)
        area = self.propeller.disk_area
        vh = sqrt(thrust_n / (2.0 * rho * area))
        vi_ax = -v_data / 2.0 + sqrt((v_data / 2.0) ** 2 + vh**2)
        p_prof = max(prop.shaft_power_w - thrust_n * (v_data + vi_ax), 0.0)
        vi = inclined_induced_velocity(thrust_n, area, rho, speed_ms, tilt_rad)
        omega = prop.rpm * 2.0 * pi / 60.0
        mu = v_ip / (omega * self.propeller.diameter_m / 2.0)
        p_ind = thrust_n * (v_ax + vi)
        warnings = []
        if p_ind < 0:
            warnings.append("windmill state: air flows up through a rotor tilted back, "
                            "momentum theory unreliable; induced power set to 0")
            p_ind = 0.0
        power = p_ind + p_prof * profile_factor(mu)
        n = prop.rpm / 60.0
        inclined = PropPoint(prop.rpm, prop.j, prop.ct, prop.cp, thrust_n, power,
                             power / (2.0 * pi * n), speed_ms, prop.extrapolated)
        point = self._finish(inclined, supply_voltage_v)
        point.warnings = warnings + point.warnings
        return point

    def _finish(self, prop: PropPoint, supply_voltage_v: float | None) -> "PropulsorPoint":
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
