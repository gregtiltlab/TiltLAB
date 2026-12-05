"""TiltLab: mission-level sizing and performance for electric VTOL drones."""

from .atmosphere import density
from .rotor import Rotor, hover_power
from .aero import Wing, cruise_power, best_range_speed
from .battery import Battery
from .motor import Motor
from .propeller import Propeller, load_uiuc_performance, load_uiuc_static, static_figure_of_merit
from .propulsion import Propulsor
from .mission import Aircraft, Hover, Transition, Climb, Cruise, Loiter, run_mission

__version__ = "0.2.0"

__all__ = [
    "density",
    "Rotor",
    "hover_power",
    "Wing",
    "cruise_power",
    "best_range_speed",
    "Battery",
    "Motor",
    "Propeller",
    "load_uiuc_static",
    "load_uiuc_performance",
    "static_figure_of_merit",
    "Propulsor",
    "Aircraft",
    "Hover",
    "Transition",
    "Climb",
    "Cruise",
    "Loiter",
    "run_mission",
]
