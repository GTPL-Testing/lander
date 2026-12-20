"""API 520 Part I preliminary relief sizing: gas/vapour PRVs and rupture
disks, and subcooled-liquid (flashing) sizing with the omega method.

Gas / vapour (API 520 Part I, SI form, A in mm^2, W in kg/h, P in kPa abs,
T in K, M in kg/kmol)
    critical     A = 13160 W sqrt(T Z / M) / (C Kd P1 Kb Kc)
    subcritical  A = 17.9 W sqrt(Z T / (M P1 (P1 - P2))) / (F2 Kd Kc)
    C  = 520 sqrt(k (2/(k+1))^((k+1)/(k-1)))
API 520 defines k for these equations as the ideal-gas ratio of specific
heats, with real-gas behaviour carried by Z. Using a real-gas cp/cv from
CoolProp (about 1.46 for N2 at 34 bar, 300 K) mixes the two bases, so the
default here is ``k_basis="ideal"`` (k = cp0 / (cp0 - R/M), 1.40 for N2).

Rupture disk alone: same equations with Kd = 0.62 (coefficient-of-discharge
method, only when its restrictions hold; see
``coefficient_method_is_applicable``), and the result is a minimum net flow
area. Disk upstream of a PRV: size the PRV and divide by Kc (0.9 without a
published value).

Subcooled liquid (API 520 Part I, Annex C omega method, Leung)
    omega_s = rho_lo Cp T0 Ps (v_vls / h_vls)^2         (SI, dimensionless)
    US-unit form: 0.185 rho Cp T Ps (v/h)^2 with lb/ft3, Btu/lb-R, R, psia,
    ft3/lb, Btu/lb. Only the (v/h) ratio is squared.
    eta_st = 2 omega_s / (1 + 2 omega_s)
    High subcooling (Ps < eta_st P0): G = sqrt(2 rho_lo (P0 - P)) with
        P = Ps if Ps >= Pa (choked at Ps), else P = Pa.
    Low subcooling (Ps >= eta_st P0): flashing upstream of the throat,
        eta_c = eta_s (2w/(2w-1)) [1 - sqrt(1 - (1/eta_s)(2w-1)/(2w))]
        G = sqrt(2(1-eta_s) + 2[w eta_s ln(eta_s/eta) - (w-1)(eta_s-eta)]) sqrt(P0 rho_lo)
            / (w (eta_s/eta - 1) + 1)
        with eta = eta_c if Pa < eta_c P0 (critical), else eta = Pa/P0.
    A = W / (Kd Kb Kc Kv G). Both regions meet continuously at eta_s = eta_st.
"""

from __future__ import annotations

import math
from typing import Dict, Tuple

R_UNIVERSAL = 8.314462618  # J/(mol K)

# API 526 standard PRV orifice areas [in^2]
API_526_ORIFICES_IN2 = {
    "D": 0.110, "E": 0.196, "F": 0.307, "G": 0.503, "H": 0.785,
    "J": 1.287, "K": 1.838, "L": 2.853, "M": 3.600, "N": 4.340,
    "P": 6.380, "Q": 11.050, "R": 16.000, "T": 26.000,
}
MM2_PER_IN2 = 645.16

# Preliminary coefficients
KD_PRV_GAS = 0.975
KD_PRV_LIQUID_PRELIM = 0.65   # API 520 Annex C preliminary value for subcooled liquid
KD_RUPTURE_DISK = 0.62
KC_NO_PUBLISHED_VALUE = 0.90


# ---------------------------------------------------------------------------
# Gas / vapour
# ---------------------------------------------------------------------------

def _validate_k(k: float) -> None:
    if k <= 1.0:
        raise ValueError("k must be greater than 1.0 for these equations.")


def api_c(k: float) -> float:
    """API 520 coefficient C (SI) for ideal-gas specific heat ratio k."""
    _validate_k(k)
    return 520.0 * math.sqrt(k * (2.0 / (k + 1.0)) ** ((k + 1.0) / (k - 1.0)))


def critical_pressure_ratio(k: float) -> float:
    _validate_k(k)
    return (2.0 / (k + 1.0)) ** (k / (k - 1.0))


def api_f2(k: float, pressure_ratio: float) -> float:
    _validate_k(k)
    if not 0.0 < pressure_ratio < 1.0:
        raise ValueError("P2/P1 must be between zero and one.")
    r = pressure_ratio
    return math.sqrt((k / (k - 1.0)) * r ** (2.0 / k) * (1.0 - r ** ((k - 1.0) / k)) / (1.0 - r))


def gas_properties(fluid: str, pressure_pa_abs: float, temperature_k: float,
                   k_basis: str = "ideal") -> Tuple[float, float, float]:
    """(k, Z, M[kg/kmol]) from CoolProp. ``k_basis`` "ideal" (API 520) or "real" (cp/cv at P, T)."""
    from CoolProp.CoolProp import PropsSI

    molar_mass = PropsSI("M", fluid)  # kg/mol
    z = PropsSI("Z", "P", pressure_pa_abs, "T", temperature_k, fluid)
    if k_basis == "ideal":
        cp0 = PropsSI("CP0MASS", "P", pressure_pa_abs, "T", temperature_k, fluid)
        k = cp0 / (cp0 - R_UNIVERSAL / molar_mass)
    elif k_basis == "real":
        k = (PropsSI("CPMASS", "P", pressure_pa_abs, "T", temperature_k, fluid)
             / PropsSI("CVMASS", "P", pressure_pa_abs, "T", temperature_k, fluid))
    else:
        raise ValueError("k_basis must be 'ideal' or 'real'.")
    return k, z, molar_mass * 1000.0


def size_gas(mass_flow_kg_s: float, p1_pa_abs: float, temperature_k: float, p2_pa_abs: float,
             k: float, z: float, molecular_weight: float, *, kd: float = KD_PRV_GAS,
             kb: float = 1.0, kc: float = 1.0) -> Dict[str, float]:
    """Required effective area [mm^2] for one gas/vapour relieving condition."""
    if mass_flow_kg_s <= 0.0:
        raise ValueError("mass_flow_kg_s must be greater than zero.")
    if p1_pa_abs <= p2_pa_abs or p2_pa_abs < 0.0:
        raise ValueError("Pressures must satisfy P1 > P2 >= 0, in absolute Pa.")
    if temperature_k <= 0.0:
        raise ValueError("Temperature must be greater than zero.")
    _validate_k(k)
    if z <= 0.0 or molecular_weight <= 0.0:
        raise ValueError("Z and molecular weight must be greater than zero.")
    for name, val in (("Kd", kd), ("Kb", kb), ("Kc", kc)):
        if not 0.0 < val <= 1.0:
            raise ValueError(f"{name} must be in the interval (0, 1].")

    w = mass_flow_kg_s * 3600.0
    p1, p2 = p1_pa_abs / 1000.0, p2_pa_abs / 1000.0
    pcf = critical_pressure_ratio(k) * p1_pa_abs
    if p2_pa_abs <= pcf:
        regime = "critical"
        area = 13_160.0 * w / (api_c(k) * kd * p1 * kb * kc) * math.sqrt(temperature_k * z / molecular_weight)
    else:
        regime = "subcritical"
        f2 = api_f2(k, p2_pa_abs / p1_pa_abs)
        area = 17.9 * w / (f2 * kd * kc) * math.sqrt(z * temperature_k / (molecular_weight * p1 * (p1 - p2)))
    return {
        "area_mm2": area,
        "equivalent_diameter_mm": math.sqrt(4.0 * area / math.pi),
        "flow_regime": regime,
        "critical_pressure_pa_abs": pcf,
        "k": k,
        "Z": z,
        "molecular_weight_kg_kmol": molecular_weight,
    }


def size_gas_coolprop(mass_flow_kg_s: float, fluid: str, p1_pa_abs: float, temperature_k: float,
                      p2_pa_abs: float, *, device: str = "prv", kd: float = None, kb: float = 1.0,
                      kc: float = 1.0, k_basis: str = "ideal") -> Dict[str, float]:
    """Gas sizing with properties from CoolProp.

    device "prv" (Kd 0.975 default) or "rupture_disk" (Kd 0.62, Kb not used;
    result is the required minimum net flow area).
    """
    if device not in ("prv", "rupture_disk"):
        raise ValueError("device must be 'prv' or 'rupture_disk'.")
    if kd is None:
        kd = KD_PRV_GAS if device == "prv" else KD_RUPTURE_DISK
    if device == "rupture_disk":
        kb = 1.0
    k, z, mw = gas_properties(fluid, p1_pa_abs, temperature_k, k_basis)
    res = size_gas(mass_flow_kg_s, p1_pa_abs, temperature_k, p2_pa_abs, k, z, mw, kd=kd, kb=kb, kc=kc)
    res["device"] = device
    res["k_basis"] = k_basis
    return res


def coefficient_method_is_applicable(inlet_distance_pipe_diameters: float, outlet_length_pipe_diameters: float,
                                     inlet_pipe_not_smaller_than_disk: bool,
                                     outlet_pipe_not_smaller_than_disk: bool,
                                     discharges_directly_to_atmosphere: bool) -> bool:
    """Basic API 520 restrictions for using Kd = 0.62 on a standalone rupture disk."""
    return (inlet_distance_pipe_diameters <= 8.0 and outlet_length_pipe_diameters <= 5.0
            and inlet_pipe_not_smaller_than_disk and outlet_pipe_not_smaller_than_disk
            and discharges_directly_to_atmosphere)


def api526_orifice(area_mm2: float):
    """Smallest API 526 letter orifice at least ``area_mm2``, or None."""
    for letter, a_in2 in sorted(API_526_ORIFICES_IN2.items(), key=lambda kv: kv[1]):
        if a_in2 * MM2_PER_IN2 >= area_mm2:
            return letter
    return None


# ---------------------------------------------------------------------------
# Subcooled liquid (omega method)
# ---------------------------------------------------------------------------

def omega_s(rho_lo: float, cp: float, t0_k: float, ps_pa: float, v_vls: float, h_vls: float) -> float:
    """Saturated omega parameter, SI units (kg/m^3, J/kg-K, K, Pa, m^3/kg, J/kg)."""
    return rho_lo * cp * t0_k * ps_pa * (v_vls / h_vls) ** 2


def eta_critical_low_subcooling(omega: float, eta_s: float) -> float:
    """Critical pressure ratio for flashing flow (low subcooling region)."""
    two_w = 2.0 * omega
    inner = 1.0 - (1.0 / eta_s) * (two_w - 1.0) / two_w
    return eta_s * (two_w / (two_w - 1.0)) * (1.0 - math.sqrt(max(inner, 0.0)))


def subcooled_mass_flux(p0: float, ps: float, pa: float, rho_lo: float, omega: float) -> Dict[str, float]:
    """Omega-method mass flux [kg/m^2/s] and the region/regime used."""
    if p0 <= pa:
        raise ValueError("Relieving pressure must exceed back pressure.")
    eta_st = 2.0 * omega / (1.0 + 2.0 * omega)
    eta_s = ps / p0
    if eta_s < eta_st:
        region = "high"
        if ps >= pa:
            regime, p_use = "critical", ps
        else:
            regime, p_use = "subcritical (all liquid)", pa
        g = math.sqrt(2.0 * rho_lo * (p0 - p_use))
        eta_c = float("nan")
    else:
        region = "low"
        eta_c = eta_critical_low_subcooling(omega, eta_s)
        eta_a = pa / p0
        if eta_a < eta_c:
            regime, eta = "critical", eta_c
        else:
            regime, eta = "subcritical", eta_a
        num = 2.0 * (1.0 - eta_s) + 2.0 * (omega * eta_s * math.log(eta_s / eta) - (omega - 1.0) * (eta_s - eta))
        g = math.sqrt(max(num, 0.0)) * math.sqrt(p0 * rho_lo) / (omega * (eta_s / eta - 1.0) + 1.0)
    return {"G": g, "region": region, "regime": regime, "eta_st": eta_st, "eta_s": eta_s, "eta_c": eta_c}


def size_subcooled_liquid_coolprop(mass_flow_kg_s: float, fluid: str, t0_k: float, p0_pa_abs: float,
                                   pa_pa_abs: float, *, kd: float = KD_PRV_LIQUID_PRELIM, kb: float = 1.0,
                                   kc: float = 1.0, kv: float = 1.0) -> Dict[str, float]:
    """Annex C subcooled-liquid sizing with N2O (or other) properties from CoolProp."""
    from CoolProp.CoolProp import PropsSI

    ps = PropsSI("P", "T", t0_k, "Q", 0, fluid)
    rho_lo = PropsSI("D", "T", t0_k, "P", p0_pa_abs, fluid)
    cp = PropsSI("CPMASS", "T", t0_k, "P", p0_pa_abs, fluid)
    v_vls = 1.0 / PropsSI("D", "T", t0_k, "Q", 1, fluid) - 1.0 / PropsSI("D", "T", t0_k, "Q", 0, fluid)
    h_vls = PropsSI("Hmass", "T", t0_k, "Q", 1, fluid) - PropsSI("Hmass", "T", t0_k, "Q", 0, fluid)
    w = omega_s(rho_lo, cp, t0_k, ps, v_vls, h_vls)
    flux = subcooled_mass_flux(p0_pa_abs, ps, pa_pa_abs, rho_lo, w)
    area_m2 = mass_flow_kg_s / (kd * kb * kc * kv * flux["G"])
    return {
        "area_mm2": area_m2 * 1e6, "area_in2": area_m2 * 1e6 / MM2_PER_IN2,
        "omega_s": w, "ps_pa": ps, "rho_lo": rho_lo, "cp": cp, "v_vls": v_vls, "h_vls": h_vls,
        "kd": kd, "kb": kb, "kc": kc, **flux,
    }
