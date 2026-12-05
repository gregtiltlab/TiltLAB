"""Example: how much does the rotor wake on the wing and booms cost in hover?

Illustrative 5.2 kg quadplane (same as quadplane_example.py). Layout values are ASSUMED.
"""

from tiltlab import Battery, Rotor, Wing
from tiltlab.download import (CD_AIRFOIL_NORMAL, CD_ROUND_TUBE, Obstruction, download_fraction,
                              hover_power_factor)
from tiltlab.mission import Aircraft
from tiltlab.rotor import INCH

D = 15 * INCH                 # lift rotor diameter
R = D / 2
z = 0.06                      # wing and boom 6 cm below the rotor plane

# Rotor-centred axes: x forward/aft (along the boom), y spanwise.
# The wing edge lies 0.12 m from the rotor axis, so the wing covers the outer part of the disk.
wing = Obstruction(x_min=0.12, x_max=0.12 + 0.20, y_min=-5.0, y_max=5.0, z_m=z,
                   cd=CD_AIRFOIL_NORMAL, name="wing")
boom = Obstruction(x_min=-R, x_max=R, y_min=-0.0125, y_max=0.0125, z_m=z,
                   cd=CD_ROUND_TUBE, name="25 mm boom")

k = download_fraction(D, [wing, boom])
print(f"Download fraction k = {k:.1%}  ->  hover power x {hover_power_factor(k):.3f}")
print(f"  boom only: {download_fraction(D, [boom]):.1%}, wing only: {download_fraction(D, [wing]):.1%}")
print("  Stagnation method, lambda calibrated on XV-15 (validation.md, section D1).")
print(f"  Lower-bound 'dynamic' method: {download_fraction(D, [wing, boom], method='dynamic'):.1%}")

for kk in (0.0, k):
    ac = Aircraft(mass_kg=5.2, n_lift_rotors=4, lift_rotor=Rotor.from_inches(15, figure_of_merit=0.6),
                  wing=Wing(area_m2=0.45, aspect_ratio=9.0, cd0=0.030),
                  battery=Battery(cells_series=6, capacity_ah=16.0, max_c_rate=3.0),
                  download_fraction=kk)
    print(f"k = {kk:.3f}: hover battery power {ac.vtol_power(0.0)[0]:.0f} W")
