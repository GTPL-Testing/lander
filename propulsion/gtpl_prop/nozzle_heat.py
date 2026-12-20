"""Gas-side nozzle heat transfer with the Bartz correlation.

Python port of ``Nozzle Thermal Analysis/Nozzle_Flow.m``. Geometry is the
conical nozzle with an optional circular-arc throat (DiameterCurved.m), the
flow is quasi-1D isentropic with gamma varying linearly from chamber to
exit, and gas properties come from a CEA run (chamber Tc, gamma, cp,
viscosity, Prandtl number and c*).

Bartz (1957), SI form, with the property-variation factor sigma (omega = 0.6):

    h = 0.026 / Dt^0.2 * (mu0^0.2 cp0 / Pr0^0.6) * (pc / c*)^0.8 * (Dt / rc)^0.1
        * (At / A)^0.9 * sigma
    sigma = 1 / ( [0.5 Tw/T0 (1 + (g-1)/2 M^2) + 0.5]^0.68 * [1 + (g-1)/2 M^2]^0.12 )

Adiabatic wall temperature uses a turbulent recovery factor r = Pr^(1/3).
Wall heat flux through a wall of thickness t and conductivity k with a known
back-face temperature T_back: q = (T_aw - T_back) / (1/h + t/k), iterating
the hot-wall temperature Tw = T_aw - q/h that sigma needs.

The old MATLAB used Dittus-Boelter with air viscosity (Sutherland) and an air
Prandtl fit, and hand-typed gas properties (Tc 2746 K, gamma 1.207) that do
not match the committed CEA run. ``dittus_boelter_air_h`` keeps that model
for comparison only.
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict

import numpy as np
from scipy.optimize import brentq


@dataclass
class GasProperties:
    t0_k: float            # chamber (stagnation) temperature
    pc_pa: float           # chamber pressure
    gamma_c: float         # chamber gamma
    gamma_e: float         # exit gamma
    cp: float              # J/kg-K
    mu: float              # Pa s
    pr: float              # Prandtl number
    cstar: float           # m/s
    rho0: float = float("nan")

    @classmethod
    def from_cea_csv(cls, path: Path) -> "GasProperties":
        """Read the chamber-properties CSV written next to a CEA run."""
        with open(path, newline="") as fh:
            row = next(csv.DictReader(fh))
        return cls(
            t0_k=float(row["t_chamber_K"]),
            pc_pa=float(row["pc_bar"]) * 1e5,
            gamma_c=float(row["gamma"]),
            gamma_e=float(row["exit_gamma"]),
            cp=float(row["cp_kJ_per_kg_K"]) * 1000.0,
            mu=float(row["mu_Pa_s"]),
            pr=float(row["prandtl_number"]),
            cstar=float(row["cstar_m_per_s"]),
        )


@dataclass
class NozzleGeometry:
    throat_position_mm: float = 27.72
    throat_diameter_mm: float = 14.56
    converging_angle_rad: float = math.pi / 4
    diverging_angle_rad: float = math.pi / 12
    curve_radius_mm: float = 0.0


@dataclass
class Wall:
    back_face_temperature_k: float = 673.0
    thickness_m: float = 15e-3
    conductivity_w_mk: float = 92.67   # graphite value used in Nozzle_Flow_Heatflux.m


def diameter_mm(g: NozzleGeometry, x_mm) -> np.ndarray:
    """Port of DiameterCurved.m."""
    x = np.asarray(x_mm, dtype=float)
    r, xt, dt = g.curve_radius_mm, g.throat_position_mm, g.throat_diameter_mm
    xl = xt - r * math.sin(g.converging_angle_rad)
    xr = xt + r * math.sin(g.diverging_angle_rad)
    dl = dt + 2 * (r - math.sqrt(r**2 - (xt - xl) ** 2))
    dr = dt + 2 * (r - math.sqrt(r**2 - (xt - xr) ** 2))
    d1 = (dl - 2 * math.tan(g.converging_angle_rad) * (x - xl)) * (x <= xl)
    inside = np.clip(r**2 - (xt - x) ** 2, 0.0, None)
    d2 = (dt + 2 * (r - np.sqrt(inside))) * (x > xl) * (x <= xr)
    d3 = (dr + 2 * math.tan(g.diverging_angle_rad) * (x - xr)) * (x > xr)
    return d1 + d2 + d3


def mach_from_area_ratio(area_ratio: float, supersonic: bool, gamma: float) -> float:
    if abs(area_ratio - 1.0) < 1e-9:
        return 1.0
    gp1, gm1 = gamma + 1.0, gamma - 1.0

    def f(m):
        return (1.0 / m) * ((2.0 / gp1) * (1.0 + 0.5 * gm1 * m * m)) ** (gp1 / (2.0 * gm1)) - area_ratio

    return brentq(f, 1.0, 50.0) if supersonic else brentq(f, 1e-6, 1.0)


def bartz_h(dt_m: float, gas: GasProperties, area_ratio: float, mach: float, gamma: float,
            tw_k: float, rc_m: float) -> float:
    """Bartz gas-side heat transfer coefficient [W/m^2-K]."""
    base = (0.026 / dt_m**0.2) * (gas.mu**0.2 * gas.cp / gas.pr**0.6) * (gas.pc_pa / gas.cstar) ** 0.8 \
        * (dt_m / rc_m) ** 0.1
    stag = 1.0 + 0.5 * (gamma - 1.0) * mach**2
    sigma = 1.0 / ((0.5 * tw_k / gas.t0_k * stag + 0.5) ** 0.68 * stag**0.12)
    return base * (1.0 / area_ratio) ** 0.9 * sigma


def adiabatic_wall_temperature(t0_k: float, pr: float, gamma: float, mach: float) -> float:
    k = 0.5 * (gamma - 1.0) * mach**2
    return t0_k * (1.0 + pr ** (1.0 / 3.0) * k) / (1.0 + k)


def analyze(gas: GasProperties, geom: NozzleGeometry, wall: Wall, x_mm, n_iter: int = 30) -> Dict[str, np.ndarray]:
    """h, T_aw, Tw and wall heat flux along the nozzle, Bartz gas side."""
    x = np.asarray(x_mm, dtype=float)
    d = diameter_mm(geom, x)
    ar = (d / geom.throat_diameter_mm) ** 2
    gamma = gas.gamma_c + (gas.gamma_e - gas.gamma_c) * (x - x[0]) / (x[-1] - x[0])
    mach = np.array([mach_from_area_ratio(a, xi > geom.throat_position_mm, g)
                     for a, xi, g in zip(ar, x, gamma)])
    taw = np.array([adiabatic_wall_temperature(gas.t0_k, gas.pr, g, m) for g, m in zip(gamma, mach)])
    dt_m = geom.throat_diameter_mm / 1000.0
    # Bartz throat curvature term: use the throat arc radius, or the throat
    # radius when the throat is a sharp corner (curve_radius = 0).
    rc_m = geom.curve_radius_mm / 1000.0 if geom.curve_radius_mm > 0 else dt_m / 2.0

    tw = np.full_like(x, 0.5 * (gas.t0_k + wall.back_face_temperature_k))
    for _ in range(n_iter):
        h = np.array([bartz_h(dt_m, gas, a, m, g, t, rc_m) for a, m, g, t in zip(ar, mach, gamma, tw)])
        q = (taw - wall.back_face_temperature_k) / (1.0 / h + wall.thickness_m / wall.conductivity_w_mk)
        tw_new = taw - q / h
        if np.max(np.abs(tw_new - tw)) < 0.01:
            tw = tw_new
            break
        tw = tw_new

    side = np.sqrt(np.diff(d / 2000.0) ** 2 + np.diff(x / 1000.0) ** 2)
    area = np.pi * (d[:-1] / 2000.0 + d[1:] / 2000.0) * side
    return {
        "x_mm": x, "diameter_mm": d, "area_ratio": ar, "gamma": gamma, "mach": mach,
        "h": h, "t_aw": taw, "t_wall_hot": tw, "q": q,
        "surface_area_m2": float(np.sum(area)),
        "total_heat_w": float(np.sum(0.5 * (q[:-1] + q[1:]) * area)),
        "throat_index": int(np.argmin(np.abs(x - geom.throat_position_mm))),
    }


# ---------------------------------------------------------------------------
# Legacy model, for before/after comparison only
# ---------------------------------------------------------------------------

def dittus_boelter_air_h(geom: NozzleGeometry, x_mm, t0=2746.0, p0=40e5, rho0=4.754,
                         gamma_pts=((0, 1.2071), (27.72, 1.2259), (64.12, 1.2556)),
                         cp_pts=((0, 1926.3), (27.72, 1706.7), (64.12, 1500.0))) -> Dict[str, np.ndarray]:
    """Re-implementation of the original Nozzle_Flow.m (Dittus-Boelter, air mu and Pr)."""
    x = np.asarray(x_mm, dtype=float)
    gx, gy = np.array(gamma_pts).T
    cx, cy = np.array(cp_pts).T
    gamma = np.polyval(np.polyfit(gx, gy, 1), x)
    cp = np.polyval(np.polyfit(cx, cy, 1), x)
    d = diameter_mm(geom, x)
    ar = (d / geom.throat_diameter_mm) ** 2
    mach = np.array([mach_from_area_ratio(a, xi > geom.throat_position_mm, g) for a, xi, g in zip(ar, x, gamma)])
    k = 1.0 + 0.5 * (gamma - 1.0) * mach**2
    temp = t0 / k
    pres = p0 * k ** (-gamma / (gamma - 1.0))
    rho = rho0 * k ** (-1.0 / (gamma - 1.0))
    mu = 1.716e-5 * (temp / 273.15) ** 1.5 * (273.15 + 110.4) / (temp + 110.4)
    pr = np.where(temp <= 2000, -6.786e-6 * temp + 0.7138, -4.107e-8 * temp**2 + 1.534e-4 * temp + 0.5573)
    u = np.sqrt(gamma * pres / rho) * mach
    re = rho * u * (d / 1000.0) / mu
    h = 0.023 * re ** (-0.2) / pr**0.6 * rho * u * cp
    taw = t0 * (1 + pr ** (1 / 3) * (k - 1)) / k
    q = (taw - 673.0) / (1.0 / h + 15e-3 / 92.67)
    side = np.sqrt(np.diff(d / 2000.0) ** 2 + np.diff(x / 1000.0) ** 2)
    area = np.pi * (d[:-1] / 2000.0 + d[1:] / 2000.0) * side
    return {"x_mm": x, "h": h, "t_aw": taw, "q": q, "total_heat_w": float(np.sum(0.5 * (q[:-1] + q[1:]) * area))}


DEFAULT_POSITIONS_MM = np.array([0, 5, 10, 15, 20, 25, 26, 27, 27.5, 27.72, 28, 29, 30, 35, 40, 45, 50, 55, 60, 64.12])
