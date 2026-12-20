"""API 520 Part I subcooled-liquid (flashing) relief sizing for N2O, omega method.

Device configurations:
  "prv_only"      PRV only, Kd = 0.65 (API preliminary value for subcooled liquid)
  "disk_only"     rupture disk only, Kd = 0.62 (coefficient method); result is MNFA
  "disk_plus_prv" disk upstream of a PRV: PRV Kd and Kc (0.90 if no published value),
                  i.e. capacity(combination) = Kc * capacity(PRV). This is not 0.62 * 0.9.

Fixed: omega_s now squares only (v_vls / h_vls), per the API 520 Annex C
(older editions Annex D, Eq. D.8) formula. The old script squared the whole
product, giving omega_s ~ 5.7e6 instead of ~2.6. The low-subcooling branch
is now implemented instead of stopping. Equations: gtpl_prop/relief.py.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gtpl_prop import relief  # noqa: E402

# Inputs
fluid = "NitrousOxide"
T_C = 20.0                     # inlet liquid temperature [C]
set_pressure_bar_g = 80.0      # set pressure [bar(g)]
overpressure_frac = 0.10       # allowable overpressure fraction (10% typical)
Pa_bar_a = 1.01325             # downstream total back pressure [bar(a)]

# Relief scenario. API 520 sizes the device for the governing credible
# overpressure case from the hazard analysis (fire exposure, pressurant
# regulator failed open, blocked-in liquid thermal expansion, ...).
# The flow below is the ENGINE oxidizer flow carried over from the original
# script; it is a placeholder, not a relief scenario.
# TODO: replace with the governing scenario and its required relieving flow.
RELIEF_SCENARIO = {
    "name": "PLACEHOLDER: engine oxidizer flow (0.56 kg/s), not a relief case",
    "mdot_kg_s": 0.56,
    "is_placeholder": True,
}

device_mode = "disk_plus_prv"  # "prv_only", "disk_only" or "disk_plus_prv"
Kb = 1.0                       # back-pressure correction (liquid); 1.0 for conventional valve, low built-up BP
Kc = relief.KC_NO_PUBLISHED_VALUE  # replace with a published Kc for the actual disk/valve pair


def main():
    if device_mode == "prv_only":
        kd, kc = relief.KD_PRV_LIQUID_PRELIM, 1.0
    elif device_mode == "disk_only":
        kd, kc = relief.KD_RUPTURE_DISK, 1.0
    elif device_mode == "disk_plus_prv":
        kd, kc = relief.KD_PRV_LIQUID_PRELIM, Kc
    else:
        raise SystemExit("device_mode must be: 'prv_only', 'disk_only', or 'disk_plus_prv'.")

    T_K = T_C + 273.15
    Po_bar_a = set_pressure_bar_g * (1.0 + overpressure_frac) + 1.01325
    mdot = RELIEF_SCENARIO["mdot_kg_s"]
    r = relief.size_subcooled_liquid_coolprop(mdot, fluid, T_K, Po_bar_a * 1e5, Pa_bar_a * 1e5,
                                              kd=kd, kb=Kb, kc=kc)

    print("=== API 520 Subcooled Liquid Relief Sizing, omega method (CoolProp) ===")
    print(f"Fluid: {fluid}")
    print(f"Mode: {device_mode}")
    print(f"Relief scenario: {RELIEF_SCENARIO['name']}")
    print()
    print(f"T_inlet = {T_C:.2f} C")
    print(f"Pset = {set_pressure_bar_g:.2f} bar(g)  | Overpressure = {overpressure_frac * 100:.1f}%")
    print(f"Po (relieving inlet) = {Po_bar_a:.3f} bar(a)")
    print(f"Pa (back pressure)   = {Pa_bar_a:.3f} bar(a)")
    print(f"Psat(To)             = {r['ps_pa'] / 1e5:.3f} bar(a)")
    print()
    print(f"rho_lo(Po,To) = {r['rho_lo']:.2f} kg/m^3")
    print(f"Cp(Po,To)     = {r['cp']:.1f} J/kg-K")
    print(f"hvls(To)      = {r['h_vls'] / 1000:.2f} kJ/kg")
    print(f"vvls(To)      = {r['v_vls']:.6e} m^3/kg")
    print()
    print(f"omega_s = {r['omega_s']:.4f}")
    print(f"eta_st  = {r['eta_st']:.4f}   eta_s = Ps/Po = {r['eta_s']:.4f}")
    print(f"Region  = {r['region']} subcooling")
    print(f"Flow    = {r['regime']}")
    print(f"Mass flux G = {r['G']:.2f} kg/s/m^2")
    print()
    print(f"mdot_required = {mdot:.6f} kg/s")
    print(f"Kd_used = {kd:.3f} | Kb = {Kb:.3f} | Kc_used = {kc:.3f}")
    print(f"A_required = {r['area_mm2'] * 1e-6:.6e} m^2  = {r['area_in2']:.6f} in^2")
    print()
    if device_mode in ("prv_only", "disk_plus_prv"):
        pick = relief.api526_orifice(r["area_mm2"])
        print(f"API 526 PRV orifice pick: {pick if pick else 'Larger than T / custom'}")
    else:
        print("Disk-only: select a rupture disk device whose MINIMUM NET FLOW AREA >= A_required.")
        print("           (Use manufacturer 'net flow area', not API 526 orifice letters.)")
    if RELIEF_SCENARIO["is_placeholder"]:
        print("\nWARNING: relief flow is a placeholder (engine oxidizer flow). Size against the "
              "governing relief scenario before using this area.")


if __name__ == "__main__":
    main()
