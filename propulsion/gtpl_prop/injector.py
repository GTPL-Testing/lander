"""Injector / orifice flow: single-phase incompressible (SPI), homogeneous
equilibrium (HEM) and Dyer non-equilibrium models for self-pressurised N2O.

SPI     G = sqrt(2 rho (p1 - p2))
HEM     isentropic, equilibrium expansion from the upstream state:
        G(p) = rho(p, s1) * sqrt(2 (h1 - h(p, s1))), taking the maximum over
        p2 <= p <= p1 so the flow chokes when the downstream pressure is low.
Dyer    G = k/(1+k) G_SPI + 1/(1+k) G_HEM,  k = sqrt((p1 - p2) / (pv - p2))
        (Dyer et al., AIAA 2007-5702). k -> infinity (SPI) when pv <= p2.

mdot = Cd * A * G for every model. SPI over-predicts N2O flow when the
liquid is near saturation; HEM under-predicts it for short orifices; Dyer
sits between and is the usual choice for nitrous hybrids.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

N2O = "NitrousOxide"


# ---------------------------------------------------------------------------
# Single-phase incompressible
# ---------------------------------------------------------------------------

def _positive(**kw) -> None:
    for name, value in kw.items():
        if not value > 0:
            raise ValueError(f"{name} must be greater than 0.")


def spi_mass_flux(rho: float, dp: float) -> float:
    _positive(rho=rho)
    if dp < 0:
        raise ValueError("dp must be non-negative.")
    return math.sqrt(2.0 * rho * dp)


def spi_mass_flow(cd: float, area: float, rho: float, dp: float) -> float:
    """mdot = Cd A sqrt(2 rho dp)."""
    return cd * area * spi_mass_flux(rho, dp)


def spi_cd(mdot: float, area: float, rho: float, dp: float) -> float:
    _positive(mdot=mdot, area=area, rho=rho, dp=dp)
    return mdot / (area * spi_mass_flux(rho, dp))


def spi_area(mdot: float, cd: float, rho: float, dp: float) -> float:
    """Total geometric area needed for mdot at Cd and dp."""
    _positive(mdot=mdot, cd=cd, rho=rho, dp=dp)
    return mdot / (cd * spi_mass_flux(rho, dp))


def spi_dp(mdot: float, cda: float, rho: float) -> float:
    """Pressure drop for mdot through an effective area CdA: (mdot/CdA)^2 / (2 rho)."""
    _positive(cda=cda, rho=rho)
    return (mdot / cda) ** 2 / (2.0 * rho)


# ---------------------------------------------------------------------------
# Two-phase (N2O)
# ---------------------------------------------------------------------------

def upstream_state(p1: float, t1: float, fluid: str = N2O) -> Tuple[float, float, float, float]:
    """(rho1, h1, s1, pv) upstream. If p1 is at or below Psat(T1) the liquid is taken as saturated."""
    from CoolProp.CoolProp import PropsSI

    pv = PropsSI("P", "T", t1, "Q", 0, fluid)
    if p1 <= pv * (1.0 + 1e-6):
        rho = PropsSI("D", "T", t1, "Q", 0, fluid)
        h = PropsSI("Hmass", "T", t1, "Q", 0, fluid)
        s = PropsSI("Smass", "T", t1, "Q", 0, fluid)
    else:
        rho = PropsSI("D", "T", t1, "P", p1, fluid)
        h = PropsSI("Hmass", "T", t1, "P", p1, fluid)
        s = PropsSI("Smass", "T", t1, "P", p1, fluid)
    return rho, h, s, pv


def hem_mass_flux(p1: float, t1: float, p2: float, fluid: str = N2O, n_points: int = 60) -> float:
    """HEM mass flux [kg/m^2/s], choked if the maximum lies above p2."""
    from CoolProp.CoolProp import PropsSI

    if p2 >= p1:
        return 0.0
    _, h1, s1, _ = upstream_state(p1, t1, fluid)
    best = 0.0
    for p in np.linspace(p2, p1, n_points, endpoint=False):
        h = PropsSI("Hmass", "P", p, "Smass", s1, fluid)
        rho = PropsSI("D", "P", p, "Smass", s1, fluid)
        g = rho * math.sqrt(max(2.0 * (h1 - h), 0.0))
        best = max(best, g)
    return best


def dyer_mass_flux(p1: float, t1: float, p2: float, fluid: str = N2O) -> float:
    """Dyer non-homogeneous non-equilibrium mass flux [kg/m^2/s]."""
    rho1, _, _, pv = upstream_state(p1, t1, fluid)
    g_spi = spi_mass_flux(rho1, max(p1 - p2, 0.0))
    if pv <= p2:
        return g_spi
    k = math.sqrt((p1 - p2) / (pv - p2))
    return k / (1.0 + k) * g_spi + 1.0 / (1.0 + k) * hem_mass_flux(p1, t1, p2, fluid)


def mass_flux(model: str, p1: float, t1: float, p2: float, fluid: str = N2O,
              rho: Optional[float] = None) -> float:
    """Mass flux for model 'spi', 'hem' or 'dyer'. ``rho`` overrides the SPI density."""
    model = model.lower()
    if model == "spi":
        if rho is None:
            rho = upstream_state(p1, t1, fluid)[0]
        return spi_mass_flux(rho, p1 - p2)
    if model == "hem":
        return hem_mass_flux(p1, t1, p2, fluid)
    if model == "dyer":
        return dyer_mass_flux(p1, t1, p2, fluid)
    raise ValueError("model must be 'spi', 'hem' or 'dyer'.")


def mass_flow(cd: float, area: float, p1: float, t1: float, p2: float, model: str = "spi",
              fluid: str = N2O) -> float:
    return cd * area * mass_flux(model, p1, t1, p2, fluid)
