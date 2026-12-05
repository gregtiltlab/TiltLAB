"""Shared aircraft definitions for the case studies: one 5 kg-class design, three configurations.

All three share airframe structure, payload, battery and rotors. They differ where the
configuration forces a difference. Every value marked ASSUMED is a design guess for this study,
not data from a real aircraft; the case-study scripts show how sensitive the conclusions are to them.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # run without installing

from tiltlab import Battery, Rotor, Wing  # noqa: E402
from tiltlab.download import (CD_AIRFOIL_NORMAL, CD_ROUND_TUBE, Obstruction,  # noqa: E402
                              download_fraction)
from tiltlab.mission import Aircraft  # noqa: E402
from tiltlab.rotor import INCH  # noqa: E402

CONFIGS = ("quadplane", "tiltrotor", "tiltwing")

ROTOR_IN = 15.0
BASE = dict(
    structure_kg=2.6,        # ASSUMED: fuselage, wing, avionics, wiring, propellers
    payload_kg=0.5,
    battery_kg=1.7,          # 6S 16 Ah Li-ion, 355 Wh -> 209 Wh/kg
    max_c_rate=5.0,          # ASSUMED high-drain 21700 cells (6S4P of ~4 Ah cells, 80 A pack limit)
)

# Per configuration: what the layout adds or changes (all ASSUMED unless a source is named).
DIFFERENCES = {
    "quadplane": dict(
        extra_mass_kg=4 * 0.15 + 0.15 + 0.20,  # 4 lift motors, 1 cruise motor, 2 booms
        cd0=0.032,          # booms + stopped lift rotors: ~30 % over a clean 0.025 (physics-model.md 5.1)
        eta_cruise_prop=0.65,   # dedicated cruise propeller
        note="separate lift rotors on booms, dedicated cruise propeller"),
    "tiltrotor": dict(
        extra_mass_kg=4 * 0.15 + 0.25,       # 4 motors, tilt servos and nacelle hinges
        cd0=0.028,          # nacelles, no stopped rotors
        eta_cruise_prop=0.55,   # hover rotor used as cruise propeller: low pitch, too large
        note="4 rotors on tilting nacelles, wing fixed"),
    "tiltwing": dict(
        extra_mass_kg=4 * 0.15 + 0.35,       # 4 motors, wing pivot and actuator
        cd0=0.027,          # cleanest cruise shape
        eta_cruise_prop=0.55,
        note="wing and 4 rotors tilt together"),
}


def download_k(configuration: str) -> float:
    """Hover download fraction from the TEMPORARY geometric model (tiltlab/download.py).

    ASSUMED layouts, rotor-centred axes (x along the chord / boom, y spanwise), 6 cm gap:
    - quadplane: 25 mm boom under the full disk; the wing edge 0.12 m from the rotor axis
    - tiltrotor: nacelle pivot ahead of the wing; rotor axis 0.10 m in front of the leading edge,
      wing (0.20 m chord) on both sides. Gives k ~ 0.13, close to the ~0.10-0.13 quoted for
      tiltrotors in Harris (physics-model.md download section); a tip-mounted rotor directly over
      the wing would give k ~ 0.3-0.4.
    - tiltwing: the wing stands vertical in hover, parallel to the wake: k = 0
    """
    d = ROTOR_IN * INCH
    r = d / 2
    if configuration == "quadplane":
        obs = [Obstruction(-r, r, -0.0125, 0.0125, 0.06, CD_ROUND_TUBE, "boom"),
               Obstruction(0.12, 0.32, -5.0, 5.0, 0.06, CD_AIRFOIL_NORMAL, "wing")]
    elif configuration == "tiltrotor":
        obs = [Obstruction(0.10, 0.30, -5.0, 5.0, 0.06, CD_AIRFOIL_NORMAL, "wing")]
    else:
        return 0.0
    return download_fraction(d, obs)


def make(configuration: str, **override) -> Aircraft:
    """The study aircraft. `override` changes any DIFFERENCES entry or Aircraft field."""
    diff = {**DIFFERENCES[configuration]}
    for key in list(override):
        if key in diff:
            diff[key] = override.pop(key)
    kw = dict(
        configuration=configuration,
        airframe_mass_kg=BASE["structure_kg"] + diff["extra_mass_kg"],
        payload_kg=BASE["payload_kg"],
        n_lift_rotors=4,
        lift_rotor=Rotor.from_inches(ROTOR_IN, figure_of_merit=0.55),
        cruise_rotor=Rotor.from_inches(13, figure_of_merit=0.5) if configuration == "quadplane" else None,
        wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=diff["cd0"], oswald=0.8, cl_max=1.3),
        battery=Battery(cells_series=6, capacity_ah=16.0, max_c_rate=BASE["max_c_rate"], mass_kg=BASE["battery_kg"]),
        eta_cruise_prop=diff["eta_cruise_prop"],
        download_fraction=download_k(configuration),
    )
    kw.update(override)
    return Aircraft(**kw)


def group_energy(result) -> dict[str, float]:
    """Mission energy split into VTOL (hover, climb), transition and wing-borne flight [Wh]."""
    out = {"VTOL": 0.0, "transition": 0.0, "wing-borne": 0.0}
    for s in result.segments:
        n = s.name.lower()
        key = "transition" if "transition" in n else (
            "wing-borne" if ("cruise" in n or "loiter" in n) else "VTOL")
        out[key] += s.energy_wh
    return out
