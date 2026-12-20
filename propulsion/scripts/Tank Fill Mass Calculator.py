"""N2O tank fill mass for a target ullage, with a warm-up check.

Computes the liquid N2O mass that leaves ULLAGE_FRACTION of the tank as
vapour at the fill temperature, then checks what liquid fraction the same
sealed charge reaches at MAX_EXPECTED_TEMPERATURE_C. N2O's critical point is
36.4 C, so a few degrees of warming near ambient can take a tank liquid-full
(hydraulic lock, pressure spike into the relief device). The script prints
the temperature at which the charge goes liquid-full and warns if that is
below the maximum expected temperature.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from CoolProp.CoolProp import PropsSI  # noqa: E402

from gtpl_prop import n2o_tank  # noqa: E402


def calculate_nitrous_fill_mass(tank_volume_L: float = 2.8, ullage_fraction: float = 0.15,
                                temperature_C: float = 26.0) -> dict:
    temperature_K = temperature_C + 273.15
    liquid_fraction = 1.0 - ullage_fraction
    liquid_volume_L = liquid_fraction * tank_volume_L
    density_kg_m3 = PropsSI("D", "T", temperature_K, "Q", 0, "N2O")
    sat_pressure_bar = PropsSI("P", "T", temperature_K, "Q", 0, "N2O") / 1e5
    fill_mass_kg = n2o_tank.fill_mass_kg(tank_volume_L, ullage_fraction, temperature_C)
    return {
        "tank_volume_L": tank_volume_L,
        "ullage_fraction_%": ullage_fraction * 100,
        "liquid_fraction_%": liquid_fraction * 100,
        "liquid_volume_L": liquid_volume_L,
        "fill_temperature_C": temperature_C,
        "fill_temperature_K": temperature_K,
        "sat_pressure_bar": sat_pressure_bar,
        "liquid_density_kg_m3": density_kg_m3,
        "fill_mass_kg": fill_mass_kg,
        "fill_mass_g": fill_mass_kg * 1e3,
    }


def warm_up_check(r: dict, ullage_fraction: float, max_temperature_C: float) -> dict:
    """Liquid fraction of the sealed charge at max_temperature_C and the lock temperature."""
    vapour_kg = n2o_tank.ullage_vapour_mass_kg(r["tank_volume_L"], ullage_fraction, r["fill_temperature_C"])
    hot = n2o_tank.state_after_warming(r["fill_mass_kg"], r["tank_volume_L"], max_temperature_C, vapour_kg)
    t_full = n2o_tank.liquid_full_temperature_c(r["fill_mass_kg"], r["tank_volume_L"], vapour_kg)
    return {"hot": hot, "liquid_full_temperature_C": t_full}


def print_results(r: dict, check: dict, max_temperature_C: float) -> None:
    print("       N2O Tank Fill Mass Calculator")
    print(f"  Tank volume          : {r['tank_volume_L']:.3f} L")
    print(f"  Ullage requirement   : {r['ullage_fraction_%']:.1f} %")
    print(f"  Liquid fill fraction : {r['liquid_fraction_%']:.1f} %")
    print(f"  Liquid volume        : {r['liquid_volume_L']:.4f} L")
    print("-" * 5)
    print(f"  Fill temperature     : {r['fill_temperature_C']:.1f} C  ({r['fill_temperature_K']:.2f} K)")
    print(f"  Sat. pressure (N2O)  : {r['sat_pressure_bar']:.3f} bar")
    print(f"  Liquid density       : {r['liquid_density_kg_m3']:.2f} kg/m^3")
    print("-" * 5)
    print(f"  FILL MASS         : {r['fill_mass_kg']:.4f} kg  ({r['fill_mass_g']:.1f} g)")
    print("-" * 5)
    hot = check["hot"]
    t_full = check["liquid_full_temperature_C"]
    print(f"  Warm-up check at {max_temperature_C:.1f} C:")
    if hot.supercritical:
        print(f"    Above N2O critical temperature; single phase at {hot.pressure_bar:.1f} bar.")
    else:
        print(f"    Liquid volume fraction : {100 * hot.liquid_volume_fraction:.1f} %")
        print(f"    Tank pressure          : {hot.pressure_bar:.1f} bar")
    print(f"  Charge goes liquid-full at : {t_full:.2f} C")
    if hot.liquid_full or hot.supercritical:
        print(f"  WARNING: this fill is liquid-full (or supercritical) at {max_temperature_C:.1f} C. "
              "Increase ullage, fill colder, or keep the tank below "
              f"{t_full:.1f} C.")


if __name__ == "__main__":
    TANK_VOLUME_L = 2.8                 # L
    ULLAGE_FRACTION = 0.15              # 15 % vapour space at fill (was 0.10 with a "15 %" comment)
    TEMPERATURE_C = 29.5                # C, fill (ambient) temperature
    MAX_EXPECTED_TEMPERATURE_C = 35.0   # C, worst case the sealed tank can reach (sun, hot pad). TODO confirm

    results = calculate_nitrous_fill_mass(TANK_VOLUME_L, ULLAGE_FRACTION, TEMPERATURE_C)
    check = warm_up_check(results, ULLAGE_FRACTION, MAX_EXPECTED_TEMPERATURE_C)
    print_results(results, check, MAX_EXPECTED_TEMPERATURE_C)
