"""Battery pack: energy budget and current check.

v0.1 uses a constant nominal voltage and a fixed usable fraction of capacity.
Voltage sag, Peukert effect and temperature are planned for a later version.
"""

from dataclasses import dataclass


@dataclass
class Battery:
    cells_series: int
    capacity_ah: float              # capacity of the whole pack (all parallel strings)
    cell_nominal_v: float = 3.7
    usable_fraction: float = 0.85   # never drain the pack to 0 %
    max_c_rate: float = 25.0        # continuous discharge limit
    mass_kg: float | None = None

    @property
    def nominal_voltage(self) -> float:
        return self.cells_series * self.cell_nominal_v

    @property
    def energy_wh(self) -> float:
        return self.nominal_voltage * self.capacity_ah

    @property
    def usable_energy_wh(self) -> float:
        return self.energy_wh * self.usable_fraction

    @property
    def max_current_a(self) -> float:
        return self.capacity_ah * self.max_c_rate

    def current(self, electrical_power_w: float) -> float:
        return electrical_power_w / self.nominal_voltage
