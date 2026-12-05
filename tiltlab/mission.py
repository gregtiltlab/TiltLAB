"""Mission energy budget for an electric VTOL aircraft.

A mission is a list of segments. Each segment returns the electrical power drawn from the
battery and its duration; the energies are summed and compared to the usable battery energy.

Configurations (v0.3):
- quadplane: separate lift rotors for VTOL, wing + cruise propeller for forward flight
- tiltrotor: the same rotors lift in hover and tilt forward to propel in cruise; wing fixed
- tiltwing:  wing and rotors tilt together; in transition the wing sits in the slipstream
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import sqrt

from .aero import Wing, cruise_power, drag, min_drag_speed, stall_speed
from .atmosphere import G, density
from .battery import Battery
from .propulsion import Propulsor
from .rotor import Rotor, hover_power, induced_velocity, inclined_rotor_power

CONFIGURATIONS = ("quadplane", "tiltrotor", "tiltwing")


@dataclass(kw_only=True)
class Aircraft:
    """VTOL aircraft: quadplane (default), tiltrotor or tiltwing (`configuration`).

    For tiltrotor and tiltwing, the `n_lift_rotors` rotors (lift_rotor / lift_propulsor) also
    propel the aircraft in cruise; there is no separate cruise propulsor.

    Mass, two ways (choose one):
    - v0.1 style: `mass_kg` = total take-off mass. Component masses are then ignored.
    - mass budget: `airframe_mass_kg` (structure, wiring, avionics, props, everything not listed
      separately) + `payload_kg` + battery.mass_kg + motor masses. Battery.mass_kg is required.

    Propulsion, two ways per rotor group:
    - v0.1 style: `lift_rotor` (momentum theory + FM) and constant eta_cruise_prop/eta_motor/eta_esc.
    - v0.2: `lift_propulsor` / `cruise_propulsor` (propeller data + motor model + ESC).
    """

    wing: Wing
    battery: Battery
    n_lift_rotors: int
    mass_kg: float | None = None
    airframe_mass_kg: float | None = None
    payload_kg: float = 0.0
    lift_rotor: Rotor | None = None
    lift_propulsor: Propulsor | None = None
    cruise_propulsor: Propulsor | None = None
    eta_cruise_prop: float = 0.65
    eta_motor: float = 0.85
    eta_esc: float = 0.95
    avionics_power_w: float = 10.0
    altitude_m: float = 0.0
    delta_isa_k: float = 0.0
    download_fraction: float = 0.0   # k = D_download / T in hover, see tiltlab/download.py
    # ---- v0.3
    configuration: str = "quadplane"
    cruise_rotor: Rotor | None = None          # quadplane, v0.1 path: cruise prop at low speed
    cl_transition: float | None = None         # wing CL limit in transition; None = CL_max / 1.2^2
    wing_rotor_distance_r: float = 0.5         # tiltwing, GUESS: wing 0.5 R behind the rotor disk
    max_back_tilt_deg: float = 15.0            # GUESS: how far thrust may tilt back past vertical

    def __post_init__(self):
        if self.configuration not in CONFIGURATIONS:
            raise ValueError(f"configuration must be one of {CONFIGURATIONS}")
        if self.configuration != "quadplane" and self.cruise_propulsor is not None:
            raise ValueError(f"a {self.configuration} cruises on its tilting rotors; "
                             "do not give cruise_propulsor")
        if (self.mass_kg is None) == (self.airframe_mass_kg is None):
            raise ValueError("give either mass_kg (total mass) or airframe_mass_kg (mass budget), not both")
        if self.airframe_mass_kg is not None and self.battery.mass_kg is None:
            raise ValueError("mass budget needs battery.mass_kg")
        if self.lift_rotor is None and self.lift_propulsor is None:
            raise ValueError("give lift_rotor (v0.1 model) or lift_propulsor (v0.2 model)")
        if not 0.0 <= self.download_fraction < 1.0:
            raise ValueError("download_fraction must be in [0, 1)")

    # ------------------------------------------------------------ mass

    def mass_breakdown(self) -> dict[str, float]:
        if self.mass_kg is not None:
            return {"total (given)": self.mass_kg}
        parts = {"airframe": self.airframe_mass_kg, "payload": self.payload_kg,
                 "battery": self.battery.mass_kg}
        if self.lift_propulsor and self.lift_propulsor.motor.mass_kg:
            label = "lift motors" if self.configuration == "quadplane" else "tilting motors"
            parts[label] = self.n_lift_rotors * self.lift_propulsor.motor.mass_kg
        if self.cruise_propulsor and self.cruise_propulsor.motor.mass_kg:
            parts["cruise motor"] = self.cruise_propulsor.motor.mass_kg
        return parts

    @property
    def total_mass_kg(self) -> float:
        return sum(self.mass_breakdown().values())

    @property
    def weight_n(self) -> float:
        return self.total_mass_kg * G

    @property
    def rho(self) -> float:
        return density(self.altitude_m, self.delta_isa_k)

    # ------------------------------------------------------------ power

    @property
    def eta_drive(self) -> float:
        return self.eta_motor * self.eta_esc

    def electrical(self, shaft_power_w: float) -> float:
        """v0.1 path: constant motor and ESC efficiency."""
        return shaft_power_w / self.eta_drive + self.avionics_power_w

    def hover_shaft_power(self) -> float:
        """v0.1 path: momentum theory + figure of merit."""
        thrust_per_rotor = self.weight_n / (1.0 - self.download_fraction) / self.n_lift_rotors
        return self.n_lift_rotors * hover_power(thrust_per_rotor, self.lift_rotor, self.rho)

    def vtol_power(self, climb_rate_ms: float = 0.0) -> tuple[float, str, list[str]]:
        """Battery power [W] on the lift rotors at a vertical climb rate (0 = hover).

        Each rotor carries W / n plus its share of the download: T = W / (n (1 - k)).
        """
        t = self.weight_n / (1.0 - self.download_fraction) / self.n_lift_rotors
        if self.lift_propulsor is not None:
            op = self.lift_propulsor.operate(t, climb_rate_ms, self.rho, self.battery.nominal_voltage)
            p = self.n_lift_rotors * op.battery_power_w + self.avionics_power_w
            note = f"{op.prop.rpm:.0f} rpm, motor {op.motor.efficiency:.0%}"
            return p, note, op.warnings
        vh = induced_velocity(t, self.lift_rotor, self.rho)
        vc = climb_rate_ms
        p_ideal_per_rotor = t * (vc / 2.0 + sqrt((vc / 2.0) ** 2 + vh**2))
        shaft = self.n_lift_rotors * p_ideal_per_rotor / self.lift_rotor.figure_of_merit
        return self.electrical(shaft), "", []

    @property
    def is_tilting(self) -> bool:
        return self.configuration != "quadplane"

    @property
    def rotor_diameter_m(self) -> float:
        if self.lift_propulsor is not None:
            return self.lift_propulsor.propeller.diameter_m
        return self.lift_rotor.diameter_m

    def forward_power(self, speed_ms: float) -> tuple[float, str, list[str]]:
        """Battery power [W] in level wing-borne flight."""
        propulsor = self.lift_propulsor if self.is_tilting else self.cruise_propulsor
        if propulsor is not None:
            if speed_ms <= stall_speed(self.weight_n, self.wing, self.rho):
                raise ValueError("cruise speed is at or below stall speed")
            d = drag(self.weight_n, self.wing, self.rho, speed_ms)
            n = self.n_lift_rotors if self.is_tilting else 1
            op = propulsor.operate(d / n, speed_ms, self.rho, self.battery.nominal_voltage)
            p = n * op.battery_power_w + self.avionics_power_w
            note = (f"{speed_ms:.1f} m/s, {op.prop.rpm:.0f} rpm, prop {op.prop.efficiency:.0%}, "
                    f"motor {op.motor.efficiency:.0%}")
            return p, note, op.warnings
        shaft = cruise_power(self.weight_n, self.wing, self.rho, speed_ms, self.eta_cruise_prop)
        return self.electrical(shaft), f"{speed_ms:.1f} m/s", []

    # ------------------------------------------------------------ v0.3: optimal speeds

    def _optimal_speed(self, cost) -> float:
        """Minimise cost(V) on [1.2 V_s, 4 V_md]: coarse scan, then golden-section search."""
        lo = 1.2 * stall_speed(self.weight_n, self.wing, self.rho)
        hi = max(4.0 * min_drag_speed(self.weight_n, self.wing, self.rho), 2.0 * lo)

        def c(v):
            try:
                return cost(v)
            except ValueError:          # e.g. outside the measured propeller data
                return float("inf")

        n = 80
        vs = [lo + (hi - lo) * i / n for i in range(n + 1)]
        cs = [c(v) for v in vs]
        i = min(range(n + 1), key=cs.__getitem__)
        if cs[i] == float("inf"):
            raise ValueError("no flyable cruise speed found between 1.2 V_s and 4 V_md")
        a, b = vs[max(i - 1, 0)], vs[min(i + 1, n)]
        g = (sqrt(5.0) - 1.0) / 2.0
        x1, x2 = b - g * (b - a), a + g * (b - a)
        f1, f2 = c(x1), c(x2)
        while b - a > 1e-7 * b:
            if f1 <= f2:
                b, x2, f2 = x2, x1, f1
                x1 = b - g * (b - a)
                f1 = c(x1)
            else:
                a, x1, f1 = x1, x2, f2
                x2 = a + g * (b - a)
                f2 = c(x2)
        v = 0.5 * (a + b)
        return v if c(v) <= cs[i] else vs[i]

    def best_range_speed(self) -> float:
        """Speed [m/s] with the least battery energy per metre, min P_battery(V) / V.

        Includes avionics power and, on the v0.2 path, the speed dependence of propeller and
        motor efficiency. Limited to >= 1.2 V_s. Without avionics and with constant
        efficiencies this is the minimum-drag speed V_md (physics-model.md, 5.2).
        """
        return self._optimal_speed(lambda v: self.forward_power(v)[0] / v)

    def best_endurance_speed(self) -> float:
        """Speed [m/s] with the least battery power, min P_battery(V), limited to >= 1.2 V_s."""
        return self._optimal_speed(lambda v: self.forward_power(v)[0])

    # ------------------------------------------------------------ v0.3: transition helpers

    def rotor_group_power(self, thrust_total_n: float, speed_ms: float,
                          tilt_rad: float) -> tuple[float, float | None, list[str]]:
        """Battery power [W] (no avionics) of all n_lift_rotors sharing a total thrust, with the
        thrust axis at `tilt_rad` above horizontal, at flight speed `speed_ms`.
        Returns (power, rpm or None, warnings)."""
        if thrust_total_n <= 1e-9:
            return 0.0, None, []      # rotors idle; windmilling drag of stopped rotors ignored
        t = thrust_total_n / self.n_lift_rotors
        if self.lift_propulsor is not None:
            op = self.lift_propulsor.operate_inclined(t, speed_ms, tilt_rad, self.rho,
                                                      self.battery.nominal_voltage)
            return self.n_lift_rotors * op.battery_power_w, op.prop.rpm, op.warnings
        shaft = self.n_lift_rotors * inclined_rotor_power(t, self.lift_rotor, self.rho,
                                                          speed_ms, tilt_rad)
        return shaft / self.eta_drive, None, []

    def cruise_prop_power(self, thrust_n: float, speed_ms: float) -> tuple[float, list[str]]:
        """Quadplane: battery power [W] (no avionics) of the cruise propeller at low speed."""
        if thrust_n <= 1e-9:
            return 0.0, []
        if self.cruise_propulsor is not None:
            op = self.cruise_propulsor.operate(thrust_n, speed_ms, self.rho,
                                               self.battery.nominal_voltage)
            return op.battery_power_w, op.warnings
        if self.cruise_rotor is not None:
            return inclined_rotor_power(thrust_n, self.cruise_rotor, self.rho, speed_ms,
                                        0.0) / self.eta_drive, []
        return (thrust_n * speed_ms / self.eta_cruise_prop / self.eta_drive,
                ["cruise prop: no cruise_rotor or cruise_propulsor given, T V / eta_prop "
                 "underestimates its power at low speed"])


# ---------------------------------------------------------------- segments


@dataclass
class SegmentResult:
    name: str
    duration_s: float
    electrical_power_w: float
    current_a: float
    energy_wh: float
    note: str = ""


class _Segment:
    """evaluate() keeps the v0.1 signature (power, duration, note);
    evaluate_full() adds the list of warnings from the propulsor model."""

    def evaluate(self, ac: Aircraft) -> tuple[float, float, str]:
        return self.evaluate_full(ac)[:3]


@dataclass
class Hover(_Segment):
    duration_s: float
    name: str = "Hover"

    def evaluate_full(self, ac: Aircraft) -> tuple[float, float, str, list[str]]:
        p, note, warn = ac.vtol_power(0.0)
        return p, self.duration_s, note, warn


@dataclass
class Climb(_Segment):
    """Vertical climb on the lift rotors.

    v0.1 path: momentum theory in axial climb. v0.2 path: propeller data at J = V_c / (n D).
    """

    height_m: float
    rate_ms: float = 2.0
    name: str = "Vertical climb"

    def evaluate_full(self, ac: Aircraft) -> tuple[float, float, str, list[str]]:
        p, note, warn = ac.vtol_power(self.rate_ms)
        return p, self.height_m / self.rate_ms, note, warn


@dataclass
class TransitionPlaceholder(_Segment):
    """The v0.1/v0.2 PLACEHOLDER: hover power times a factor, for a fixed duration.

    Kept for comparison only. Use `Transition` (physics-based, v0.3).
    """

    duration_s: float = 15.0
    power_factor: float = 1.2
    name: str = "Transition"

    def evaluate_full(self, ac: Aircraft) -> tuple[float, float, str, list[str]]:
        p_hover, _, warn = ac.vtol_power(0.0)
        p = (p_hover - ac.avionics_power_w) * self.power_factor + ac.avionics_power_w
        return p, self.duration_s, "placeholder model", warn


@dataclass
class Transition(_Segment):
    """Physics-based transition (v0.3), see tiltlab/transition.py and physics-model.md 4.

    direction "out": accelerate from hover (V = 0) to v_end at accel_ms2.
    direction "in":  decelerate from v_end to hover; the deceleration is reduced where drag
                     plus the allowed backward tilt of the thrust cannot provide it.
    v_end_ms None = 1.2 V_s, where the wing alone carries the weight at CL_max / 1.2^2.
    """

    direction: str = "out"
    accel_ms2: float = 1.5           # GUESS for a default; typical small-UAV values 1-3 m/s^2
    v_end_ms: float | None = None
    n_steps: int = 40
    name: str = "Transition"

    def __post_init__(self):
        if self.direction not in ("out", "in"):
            raise ValueError("Transition(direction=...) must be 'out' or 'in'. Since v0.3 the "
                             "transition is physics-based; for the old model with a fixed "
                             "duration use TransitionPlaceholder(duration_s=...)")
        if self.accel_ms2 <= 0:
            raise ValueError("accel_ms2 must be positive (use direction='in' to decelerate)")

    def profile(self, ac: Aircraft):
        from .transition import transition_profile
        return transition_profile(ac, self.direction, self.accel_ms2, self.v_end_ms, self.n_steps)

    def evaluate_full(self, ac: Aircraft) -> tuple[float, float, str, list[str]]:
        r = self.profile(ac)
        warn = list(r.warnings)
        i_peak = ac.battery.current(r.peak_power_w)
        if i_peak > ac.battery.max_current_a:
            warn.append(f"OVERCURRENT (peak) {i_peak:.1f} A > {ac.battery.max_current_a:.1f} A "
                        f"battery limit")
        span = f"0-{r.v_end_ms:.1f}" if self.direction == "out" else f"{r.v_end_ms:.1f}-0"
        note = (f"{span} m/s, peak {r.peak_power_w:.0f} W, "
                f"{r.distance_m:.0f} m flown")
        return r.average_power_w, r.duration_s, note, warn


@dataclass
class Cruise(_Segment):
    distance_m: float
    speed_ms: float | None = None      # None = best-range speed (numerical, v0.3)
    name: str = "Cruise"

    def evaluate_full(self, ac: Aircraft) -> tuple[float, float, str, list[str]]:
        v = self.speed_ms or ac.best_range_speed()
        p, note, warn = ac.forward_power(v)
        return p, self.distance_m / v, note, warn


@dataclass
class Loiter(_Segment):
    duration_s: float
    speed_ms: float | None = None      # None = best-endurance speed (numerical, v0.3)
    name: str = "Loiter"

    def evaluate_full(self, ac: Aircraft) -> tuple[float, float, str, list[str]]:
        # None: speed of minimum battery power, never below 1.2 x stall. With constant
        # efficiencies this is V_md / 3^(1/4) (physics-model.md 5.2).
        v = ac.best_endurance_speed() if self.speed_ms is None else self.speed_ms
        p, note, warn = ac.forward_power(v)
        return p, self.duration_s, note, warn


# ---------------------------------------------------------------- mission


@dataclass
class MissionResult:
    segments: list[SegmentResult]
    usable_energy_wh: float
    warnings: list[str] = field(default_factory=list)

    @property
    def total_energy_wh(self) -> float:
        return sum(s.energy_wh for s in self.segments)

    @property
    def reserve_wh(self) -> float:
        return self.usable_energy_wh - self.total_energy_wh

    @property
    def reserve_fraction(self) -> float:
        return self.reserve_wh / self.usable_energy_wh

    @property
    def feasible(self) -> bool:
        return self.reserve_wh >= 0 and not any(w.startswith("OVER") for w in self.warnings)

    def table(self) -> str:
        lines = [f"{'Segment':<16}{'Time':>9}{'Power':>10}{'Current':>10}{'Energy':>10}  Note",
                 f"{'':<16}{'[s]':>9}{'[W]':>10}{'[A]':>10}{'[Wh]':>10}"]
        for s in self.segments:
            lines.append(f"{s.name:<16}{s.duration_s:>9.0f}{s.electrical_power_w:>10.0f}"
                         f"{s.current_a:>10.1f}{s.energy_wh:>10.1f}  {s.note}")
        lines.append("-" * 60)
        lines.append(f"{'Total':<16}{'':>29}{self.total_energy_wh:>10.1f}")
        lines.append(f"Usable battery energy: {self.usable_energy_wh:.1f} Wh")
        lines.append(f"Reserve: {self.reserve_wh:.1f} Wh ({self.reserve_fraction:.0%})")
        lines.append("Mission feasible" if self.feasible else "Mission NOT feasible")
        lines += [f"! {w}" for w in self.warnings]
        return "\n".join(lines)


def run_mission(ac: Aircraft, segments: list) -> MissionResult:
    results: list[SegmentResult] = []
    warnings: list[str] = []
    for seg in segments:
        try:
            p_el, duration, note, seg_warnings = seg.evaluate_full(ac)
        except ValueError as e:
            raise ValueError(f"segment '{seg.name}': {e}") from e
        warnings += [f"{w} [{seg.name}]" for w in seg_warnings]
        current = ac.battery.current(p_el)
        if current > ac.battery.max_current_a:
            warnings.append(f"OVERCURRENT in {seg.name}: {current:.1f} A > "
                            f"{ac.battery.max_current_a:.1f} A battery limit")
        results.append(SegmentResult(seg.name, duration, p_el, current,
                                     p_el * duration / 3600.0, note))
    return MissionResult(results, ac.battery.usable_energy_wh, warnings)


def max_cruise_range_m(ac: Aircraft, vtol_segments: list, speed_ms: float | None = None) -> float:
    """Cruise distance left after the given VTOL segments, using all usable energy."""
    base = run_mission(ac, vtol_segments)
    v = speed_ms or ac.best_range_speed()
    p_el, _, _ = ac.forward_power(v)
    remaining_wh = max(base.reserve_wh, 0.0)
    return remaining_wh * 3600.0 / p_el * v
