"""Case study 3: the transition itself, at three accelerations.

Same three aircraft as cases 1 and 2. The transition runs from hover to 1.2 x stall speed (out) and
back (in). A faster transition is shorter, so the rotors carry the weight for less time; but the
rotors must also push the aircraft forward harder, so peak power, battery current and (tiltwing)
the tilt rate go up.

Question: is there an energy-optimal acceleration, and what limits a fast transition in practice:
battery current, tilt-actuator speed or wing stall?
"""

from __future__ import annotations

from common import CONFIGS, make

from tiltlab.transition import transition_profile

ACCELS = (0.75, 1.5, 3.0)        # m/s^2
TILT_RATE_LIMIT = 60.0           # deg/s, ASSUMED design target for a geared tilt actuator (a guess)


def evaluate(cfg: str, direction: str, accel: float, **override) -> dict:
    ac = make(cfg, **override)
    r = transition_profile(ac, direction, accel)
    stall = [w for w in r.warnings if "STALL" in w]
    return {"config": cfg, "direction": direction, "accel": accel, "duration_s": r.duration_s,
            "energy_wh": r.energy_wh, "distance_m": r.distance_m, "peak_w": r.peak_power_w,
            "peak_a": ac.battery.current(r.peak_power_w), "max_a": ac.battery.max_current_a,
            "tilt_rate": r.max_tilt_rate_deg_s, "stall": bool(stall), "warnings": r.warnings,
            "hover_w": ac.vtol_power(0.0)[0]}


def main():
    print(__doc__)
    rows = []
    for direction in ("out", "in"):
        print(f"\nTransition {direction}")
        print(f"{'':<11}{'a':>6}{'time':>7}{'dist':>7}{'E':>7}{'E/E_hov':>9}{'peak P':>8}{'peak I':>8}"
              f"{'tilt rate':>10}  stall")
        print(f"{'':<11}{'[m/s2]':>6}{'[s]':>7}{'[m]':>7}{'[Wh]':>7}{'[-]':>9}{'[W]':>8}{'[A]':>8}"
              f"{'[deg/s]':>10}")
        for cfg in CONFIGS:
            for a in ACCELS:
                r = evaluate(cfg, direction, a)
                rows.append(r)
                # Energy compared with simply hovering for the same time:
                e_hover = r["hover_w"] * r["duration_s"] / 3600
                print(f"{cfg if a == ACCELS[0] else '':<11}{a:6.2f}{r['duration_s']:7.1f}"
                      f"{r['distance_m']:7.0f}{r['energy_wh']:7.2f}{r['energy_wh'] / e_hover:9.2f}"
                      f"{r['peak_w']:8.0f}{r['peak_a']:8.1f}{r['tilt_rate']:10.1f}  "
                      f"{'yes' if r['stall'] else '-'}")
    print(f"\nBattery current limit: {rows[0]['max_a']:.0f} A")
    print("E/E_hov < 1: the transition costs less than hovering for the same time, because the wing")
    print("starts to carry weight as soon as the aircraft moves.")

    print("\nWhat limits a fast transition?")
    for cfg in CONFIGS:
        for direction in ("out", "in"):
            sub = [r for r in rows if r["config"] == cfg and r["direction"] == direction]
            best = min(sub, key=lambda r: r["energy_wh"])
            limits = []
            for r in sub:
                why = []
                if r["peak_a"] > r["max_a"]:
                    why.append("battery current")
                if cfg != "quadplane" and r["tilt_rate"] > TILT_RATE_LIMIT:
                    why.append(f"tilt rate {r['tilt_rate']:.0f} deg/s > {TILT_RATE_LIMIT:.0f}")
                if r["stall"]:
                    why.append("wing stall")
                if any("below the requested" in w for w in r["warnings"]):
                    why.append("requested deceleration not reached")
                limits.append(f"{r['accel']}: {', '.join(why) or 'ok'}")
            print(f"  {cfg:<10}{direction:<4} lowest energy at {best['accel']} m/s2;  " + " | ".join(limits))

    print("\nWarnings (first per case):")
    for r in rows:
        if r["warnings"]:
            print(f"  ! {r['config']} {r['direction']} {r['accel']} m/s2: {r['warnings'][0]}")
    return rows


if __name__ == "__main__":
    main()
