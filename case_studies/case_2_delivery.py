"""Case study 2: parcel delivery, a hover-heavy mission.

One delivery cycle: climb 30 m, transition, cruise d km, transition back, hover t minutes at the
customer (descend, lower the parcel, climb back), then fly home WITHOUT the 0.5 kg payload and
land with a 45 s hover.

Question: how many deliveries per battery charge, and from which hover time or distance does the
ranking between quadplane, tiltrotor and tiltwing change?

Method: the energy of one cycle splits into three parts,
    E = E_fixed  +  e_km * d  +  P_hover * t
E_fixed (climbs, transitions, landing hover) does not depend on d or t, e_km is the cruise energy
per km and P_hover the hover power. These three numbers are computed once per configuration (with
and without payload) from the TiltLab segments, so the sweeps below cost nothing extra. A full
run_mission() of the baseline cycle checks that the split adds up.
"""

from __future__ import annotations

from common import CONFIGS, ROTOR_IN, make

from tiltlab import Rotor
from tiltlab.mission import Climb, Cruise, Hover, Transition, run_mission

RESERVE = 0.20          # keep 20 % of usable energy for a go-around and battery ageing (ASSUMED)
BASE_KM = 5.0
BASE_HOVER_MIN = 3.0


def legs(d_km: float, hover_min: float):
    """(outbound with payload, return without payload) segment lists."""
    out = [Climb(30, 2.0, "Climb"), Transition("out", 1.5, name="Transition out"),
           Cruise(d_km * 1000, name="Cruise out"), Transition("in", 1.5, name="Transition in"),
           Hover(hover_min * 60, "Delivery hover")]
    back = [Climb(30, 2.0, "Climb 2"), Transition("out", 1.5, name="Transition out 2"),
            Cruise(d_km * 1000, name="Cruise back"), Transition("in", 1.5, name="Transition in 2"),
            Hover(45, "Landing hover")]
    return out, back


def coefficients(cfg: str, **override) -> dict:
    """E_fixed [Wh], e_km [Wh/km] and P_hover [W] for one delivery cycle."""
    loaded = make(cfg, **override)
    empty = make(cfg, **{**override, "payload_kg": 0.0})
    fixed = 0.0
    e_km = 0.0
    warnings = []
    for ac, segs in ((loaded, legs(1.0, 0.0)[0]), (empty, legs(1.0, 0.0)[1])):
        r = run_mission(ac, segs)
        warnings += r.warnings
        for seg, s in zip(segs, r.segments):
            if isinstance(seg, Cruise):
                e_km += s.energy_wh            # 1 km legs: energy per km directly
            elif seg.name != "Delivery hover":
                fixed += s.energy_wh
    return {"config": cfg, "E_fixed": fixed, "e_km": e_km,
            "P_hover": loaded.vtol_power(0.0)[0], "usable_wh": loaded.battery.usable_energy_wh,
            "warnings": sorted(set(warnings))}


def cycle_energy(c: dict, d_km: float, hover_min: float) -> float:
    return c["E_fixed"] + c["e_km"] * d_km + c["P_hover"] * hover_min / 60.0


def deliveries_per_charge(c: dict, d_km: float, hover_min: float) -> float:
    return (1 - RESERVE) * c["usable_wh"] / cycle_energy(c, d_km, hover_min)


def check_split(cfg: str, c: dict) -> float:
    """Full run_mission of the baseline cycle; returns the relative error of the split."""
    out, back = legs(BASE_KM, BASE_HOVER_MIN)
    e = run_mission(make(cfg), out).total_energy_wh + \
        run_mission(make(cfg, payload_kg=0.0), back).total_energy_wh
    return abs(e - cycle_energy(c, BASE_KM, BASE_HOVER_MIN)) / e


def main():
    print(__doc__)
    coef = {cfg: coefficients(cfg) for cfg in CONFIGS}

    print(f"Baseline cycle: {BASE_KM:.0f} km each way, {BASE_HOVER_MIN:.0f} min hover at the customer, "
          f"{RESERVE:.0%} reserve\n")
    print(f"{'':<11}{'E_fixed':>9}{'e_km':>8}{'P_hover':>9}{'E_cycle':>9}{'hover share':>13}{'per charge':>12}")
    print(f"{'':<11}{'[Wh]':>9}{'[Wh/km]':>8}{'[W]':>9}{'[Wh]':>9}{'[%]':>13}{'[-]':>12}")
    for cfg, c in coef.items():
        e = cycle_energy(c, BASE_KM, BASE_HOVER_MIN)
        share = 100 * c["P_hover"] * BASE_HOVER_MIN / 60 / e
        print(f"{cfg:<11}{c['E_fixed']:9.1f}{c['e_km']:8.2f}{c['P_hover']:9.0f}{e:9.1f}{share:13.0f}"
              f"{deliveries_per_charge(c, BASE_KM, BASE_HOVER_MIN):12.2f}")
        print(f"{'':<11}(split check against a full run_mission: {100 * check_split(cfg, c):.3f} % error)")
    for cfg, c in coef.items():
        for w in c["warnings"]:
            print(f"  ! {cfg}: {w}")

    print("\nDeliveries per charge vs hover time at the customer (5 km each way)")
    hovers = (0.5, 1, 2, 3, 5, 8)
    print(f"{'hover [min]':<12}" + "".join(f"{c:>11}" for c in CONFIGS) + "   best")
    for t in hovers:
        n = {cfg: deliveries_per_charge(coef[cfg], BASE_KM, t) for cfg in CONFIGS}
        print(f"{t:<12}" + "".join(f"{n[c]:11.2f}" for c in CONFIGS) + f"   {max(n, key=n.get)}")

    print("\nDeliveries per charge vs distance (3 min hover)")
    print(f"{'d [km]':<12}" + "".join(f"{c:>11}" for c in CONFIGS) + "   best")
    for d in (1, 2, 5, 10, 20, 30):
        n = {cfg: deliveries_per_charge(coef[cfg], d, BASE_HOVER_MIN) for cfg in CONFIGS}
        print(f"{d:<12}" + "".join(f"{n[c]:11.2f}" for c in CONFIGS) + f"   {max(n, key=n.get)}")

    # Crossover: tiltwing (lowest hover power) vs quadplane (lowest cruise energy per km).
    q, t = coef["quadplane"], coef["tiltwing"]
    # Equal cycle energy: (Ef_q - Ef_t) + (ek_q - ek_t) d + (Ph_q - Ph_t) h/60 = 0
    for d in (5, 10, 20):
        h = -((q["E_fixed"] - t["E_fixed"]) + (q["e_km"] - t["e_km"]) * d) * 60 / (q["P_hover"] - t["P_hover"])
        print(f"At {d:>2} km the tiltwing beats the quadplane once the hover is longer than "
              f"{max(h, 0):.1f} min")

    print("\nRobustness of the tiltwing lead (deliveries per charge, 5 km, 3 min hover)")
    checks = [("baseline", {}),
              ("tiltwing download 0.07 instead of 0 (fuselage under the inner rotors)",
               {"tiltwing": {"download_fraction": 0.07}}),
              ("figure of merit 0.65 for all (better hover propellers)",
               {c: {"lift_rotor": Rotor.from_inches(ROTOR_IN, figure_of_merit=0.65)}
                for c in CONFIGS})]
    print(f"{'case':<72}" + "".join(f"{c:>11}" for c in CONFIGS))
    for name, ov in checks:
        n = [deliveries_per_charge(coefficients(c, **ov.get(c, {})), BASE_KM, BASE_HOVER_MIN)
             for c in CONFIGS]
        print(f"{name:<72}" + "".join(f"{v:11.2f}" for v in n))
    return coef


if __name__ == "__main__":
    main()
