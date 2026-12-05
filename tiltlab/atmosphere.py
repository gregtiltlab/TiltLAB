"""ISA standard atmosphere, troposphere only (0-11 km)."""

RHO_0 = 1.225        # kg/m^3, sea-level density
T_0 = 288.15         # K, sea-level temperature
LAPSE = 0.0065       # K/m, temperature lapse rate
G = 9.80665          # m/s^2
R_AIR = 287.05       # J/(kg K)
_EXPONENT = G / (R_AIR * LAPSE) - 1.0   # ~4.256


def density(altitude_m: float = 0.0, delta_isa_k: float = 0.0) -> float:
    """Air density [kg/m^3] at a pressure altitude, with an optional ISA temperature offset.

    Valid from 0 to 11 000 m. A temperature offset changes density at constant pressure.
    """
    if not 0.0 <= altitude_m <= 11_000.0:
        raise ValueError("altitude must be between 0 and 11 000 m")
    t_isa = T_0 - LAPSE * altitude_m
    rho_isa = RHO_0 * (t_isa / T_0) ** _EXPONENT
    return rho_isa * t_isa / (t_isa + delta_isa_k)
