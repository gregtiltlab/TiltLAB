# Worked case studies

Three studies that fly **one 5 kg-class design** as a quadplane, a tiltrotor and a tiltwing, and
compare them on the same mission. Run any of them from the repository root:

```bash
python case_studies/case_1_survey.py       # ~15 s
python case_studies/case_2_delivery.py     # ~12 s
python case_studies/case_3_transition.py   # ~3 s
```

## The aircraft (`common.py`)

Shared: 2.6 kg structure, 0.5 kg payload, 6S 16 Ah Li-ion pack (1.7 kg, 80 A limit), four 15 in
lift rotors (FM 0.55), wing 0.45 m², AR 9. Total mass 5.65–5.75 kg.

| | extra mass | C_D0 | cruise η_prop | hover download k |
|---|---|---|---|---|
| quadplane | +0.95 kg (4 lift motors, cruise motor, booms) | 0.032 | 0.65 (dedicated prop) | 0.135 |
| tiltrotor | +0.85 kg (4 motors, tilt servos) | 0.028 | 0.55 (hover rotor in cruise) | 0.126 |
| tiltwing | +0.95 kg (4 motors, wing pivot) | 0.027 | 0.55 | 0 |

**Every difference in this table is ASSUMED**: design guesses for the study, not data from real
aircraft. The download values come from the TEMPORARY geometric model in `tiltlab/download.py`
with assumed layouts. The studies therefore print sensitivity tables: a conclusion only counts if
it survives them.

## Results with the baseline assumptions

**Case 1, survey (30 km cruise + 20 min loiter).** Quadplane 115 km max range, tiltwing 108 km,
tiltrotor 107 km. The ranking is decided almost entirely by the cruise propeller efficiency: if
the tilting rotors cruise as well as a dedicated propeller (η 0.65), the tiltwing (126 km) and
tiltrotor (125 km) pass the quadplane. Transition energy (3–4 Wh) is small next to cruise (~120 Wh).

**Case 2, delivery (5 km each way, 3 min hover).** Hover is about half of the cycle energy, so the
lowest hover power wins: tiltwing 2.5 deliveries per charge, tiltrotor 2.3, quadplane 2.2. The
tiltwing lead comes from k = 0 download; with k = 0.07 it shrinks from 0.21 to 0.04 deliveries.
The quadplane only catches up on long legs with short hovers (20 km and < 1.3 min hover).

**Case 3, transition at 0.75 / 1.5 / 3 m/s².** In this quasi-steady model a faster transition
always costs less energy, because the rotors carry the weight for less time. What stops a fast
transition is not the battery (peak current ≤ 59 A of 80 A) but: tilt rate for the tiltrotor
(back-transition needs ~110 deg/s at 1.5 m/s²) and tiltwing (85–170 deg/s on the way out at
1.5–3 m/s²), and partial wing stall for the tiltwing at every acceleration. The quadplane and
tiltrotor cannot reach the requested deceleration with 15° back tilt, so their back-transition
takes longer than asked.

## Limits

- Quasi-steady transition: no pitch dynamics, no control margins, no gusts.
- The tilt-rate limit of 60 deg/s used in case 3 is a guess, not a requirement.
- No structural mass penalty for a tilt mechanism beyond the +0.25/+0.35 kg above.
- See `docs/physics-model.md` for every model and its assumptions.
