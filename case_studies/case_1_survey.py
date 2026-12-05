"""Case study 1: survey mission, same aircraft as quadplane, tiltrotor and tiltwing.

Mission: 30 m climb, transition, 15 km out, 20 min loiter, 15 km back, transition, 45 s hover.
Question: which configuration flies this mission with the most reserve, and which ASSUMED
inputs decide that?
"""

from common import CONFIGS, DIFFERENCES, group_energy, make

from tiltlab.mission import (Climb, Cruise, Hover, Loiter, Transition, max_cruise_range_m,
                             run_mission)


def mission():
    return [Climb(30, 2.0, "Take-off climb"), Transition("out", 1.5, name="Transition out"),
            Cruise(15_000, name="Cruise out"), Loiter(20 * 60, name="Survey loiter"),
            Cruise(15_000, name="Cruise back"), Transition("in", 1.5, name="Transition in"),
            Hover(45, "Landing hover")]


def vtol_only(m):
    return [s for s in m if not isinstance(s, (Cruise, Loiter))]


def evaluate(cfg: str, **override) -> dict:
    ac = make(cfg, **override)
    m = mission()
    r = run_mission(ac, m)
    g = group_energy(r)
    return {"config": cfg, "mass_kg": ac.total_mass_kg, "k_download": ac.download_fraction,
            "hover_W": ac.vtol_power(0.0)[0], "cruise_W": ac.forward_power(ac.best_range_speed())[0],
            **{f"E_{k}": v for k, v in g.items()}, "E_total": r.total_energy_wh,
            "reserve_pct": 100 * r.reserve_fraction, "feasible": r.feasible,
            "range_km": max_cruise_range_m(ac, vtol_only(m)) / 1000.0, "warnings": r.warnings}


def main():
    print(__doc__)
    rows = [evaluate(c) for c in CONFIGS]
    print(f"{'':<11}{'mass':>6}{'k_dl':>6}{'hover':>7}{'cruise':>7}{'E_VTOL':>8}{'E_trans':>8}"
          f"{'E_wing':>8}{'E_tot':>7}{'reserve':>8}{'range':>7}")
    print(f"{'':<11}{'[kg]':>6}{'[-]':>6}{'[W]':>7}{'[W]':>7}{'[Wh]':>8}{'[Wh]':>8}"
          f"{'[Wh]':>8}{'[Wh]':>7}{'[%]':>8}{'[km]':>7}")
    for r in rows:
        print(f"{r['config']:<11}{r['mass_kg']:6.2f}{r['k_download']:6.3f}{r['hover_W']:7.0f}"
              f"{r['cruise_W']:7.0f}{r['E_VTOL']:8.1f}{r['E_transition']:8.1f}{r['E_wing-borne']:8.1f}"
              f"{r['E_total']:7.1f}{r['reserve_pct']:8.1f}{r['range_km']:7.1f}")
    for r in rows:
        for w in r["warnings"]:
            print(f"  ! {r['config']}: {w}")
    best = max(rows, key=lambda r: r["range_km"])
    print(f"\nLongest max range with the baseline assumptions: {best['config']}")

    print("\nSensitivity: which assumption decides the ranking? (max cruise range [km])")
    tests = [
        ("baseline", {}),
        ("tilt rotors cruise as well as a dedicated prop (eta 0.65)",
         {"tiltrotor": {"eta_cruise_prop": 0.65}, "tiltwing": {"eta_cruise_prop": 0.65}}),
        ("all C_D0 equal (0.030)", {c: {"cd0": 0.030} for c in CONFIGS}),
        ("no tilt-mechanism mass", {"tiltrotor": {"extra_mass_kg": 0.60},
                                    "tiltwing": {"extra_mass_kg": 0.60}}),
        ("no download", {c: {"download_fraction": 0.0} for c in CONFIGS}),
    ]
    print(f"{'case':<58}" + "".join(f"{c:>11}" for c in CONFIGS))
    for name, ov in tests:
        vals = [evaluate(c, **ov.get(c, {}))["range_km"] for c in CONFIGS]
        print(f"{name:<58}" + "".join(f"{v:11.1f}" for v in vals))
    print("\nAssumed differences:")
    for c in CONFIGS:
        d = DIFFERENCES[c]
        print(f"  {c:<10} +{d['extra_mass_kg']:.2f} kg, C_D0 {d['cd0']}, eta_prop {d['eta_cruise_prop']}: "
              f"{d['note']}")
    return rows


if __name__ == "__main__":
    main()
