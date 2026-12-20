"""Nitrous tank fill helpers: fill mass for a target ullage and the liquid
fraction the same charge reaches when the tank warms up.

For a sealed tank of volume V holding mass m of saturated N2O at temperature
T, the specific volume v = V/m is fixed. With saturated liquid/vapour
specific volumes v_l(T), v_v(T) the vapour quality is x = (v - v_l)/(v_v - v_l)
and the liquid volume fraction is (1 - x) m v_l / V. As T rises, v_l grows
quickly near the critical point (309.5 K) and the liquid can fill the tank
(v <= v_l): hydraulic lock and a large pressure spike.
"""

from __future__ import annotations

from dataclasses import dataclass

from CoolProp.CoolProp import PropsSI

FLUID = "NitrousOxide"
T_CRIT_K = PropsSI("Tcrit", FLUID)


def fill_mass_kg(tank_volume_l: float, ullage_fraction: float, temperature_c: float) -> float:
    """Liquid mass that leaves ``ullage_fraction`` of the tank as vapour at ``temperature_c``.

    Counts only the liquid, as the original calculator did; the vapour in the
    ullage adds a few percent of mass at room temperature.
    """
    if not 0.0 <= ullage_fraction < 1.0:
        raise ValueError("ullage_fraction must be in [0, 1).")
    rho_l = PropsSI("D", "T", temperature_c + 273.15, "Q", 0, FLUID)
    return rho_l * (1.0 - ullage_fraction) * tank_volume_l * 1e-3


@dataclass
class WarmState:
    temperature_c: float
    liquid_volume_fraction: float  # 1.0 means liquid-full
    liquid_full: bool
    supercritical: bool
    pressure_bar: float


def state_after_warming(mass_kg: float, tank_volume_l: float, temperature_c: float,
                        ullage_vapour_mass_kg: float = 0.0) -> WarmState:
    """Liquid volume fraction of a sealed charge at a new temperature."""
    t_k = temperature_c + 273.15
    v = tank_volume_l * 1e-3 / (mass_kg + ullage_vapour_mass_kg)
    if t_k >= T_CRIT_K:
        p = PropsSI("P", "T", t_k, "D", 1.0 / v, FLUID) / 1e5
        return WarmState(temperature_c, float("nan"), False, True, p)
    v_l = 1.0 / PropsSI("D", "T", t_k, "Q", 0, FLUID)
    v_v = 1.0 / PropsSI("D", "T", t_k, "Q", 1, FLUID)
    p_sat = PropsSI("P", "T", t_k, "Q", 0, FLUID) / 1e5
    if v <= v_l:
        p = PropsSI("P", "T", t_k, "D", 1.0 / v, FLUID) / 1e5
        return WarmState(temperature_c, 1.0, True, False, p)
    x = (v - v_l) / (v_v - v_l)
    frac = (1.0 - x) * v_l / v
    return WarmState(temperature_c, frac, False, False, p_sat)


def ullage_vapour_mass_kg(tank_volume_l: float, ullage_fraction: float, temperature_c: float) -> float:
    rho_v = PropsSI("D", "T", temperature_c + 273.15, "Q", 1, FLUID)
    return rho_v * ullage_fraction * tank_volume_l * 1e-3


def liquid_full_temperature_c(mass_kg: float, tank_volume_l: float, ullage_vapour_mass_kg: float = 0.0,
                              t_low_c: float = -40.0) -> float:
    """Temperature at which the sealed charge becomes liquid-full (NaN if it never does below Tcrit)."""
    def full(tc):
        return state_after_warming(mass_kg, tank_volume_l, tc, ullage_vapour_mass_kg).liquid_full

    hi = T_CRIT_K - 273.15 - 1e-3
    if not full(hi):
        return float("nan")
    lo = t_low_c
    if full(lo):
        return lo
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if full(mid):
            hi = mid
        else:
            lo = mid
    return hi
