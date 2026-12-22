"""Fit the simulator's ideal c* and Isp curves against O/F.

Prints the `cstar_coeff` and `isp_coeff` used in
sim/RocketSimulation/rust_rocket_sim/src/fluid_dynamics.rs. The simulator multiplies both by its
`combustion_efficiency`, so the curves here are ideal.

N2O is liquid at the simulator's tank state. The curves before 2026-12 came from a run with the N2O
enthalpy at zero, which `--n2o-enthalpy 0` reproduces: c* 11 % and Isp 12 % low at O/F 7.
"""

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from gtpl_prop.equilibrium import N2O_FORMULA, mixture, rocket  # noqa: E402

PC_BAR = 40.0
PE_BAR = 1.01325
OF_MIN, OF_MAX = 3.5, 13.0  # keep in step with `of_curve_range` in fluid_dynamics.rs
DEGREE = 6
# Liquid N2O at 301.15 K and 65 bar [J/mol]: cea.n2o_liquid_enthalpy_kj_mol(298.15) = 71.5 kJ/mol, plus
# 10.7 kJ/kg from the simulator's isobaric_liquid_nitrous_oxide.csv.
N2O_TANK_H = 71970.0


def curves(n2o_h=N2O_TANK_H, step=0.25):
    of = np.arange(OF_MIN, OF_MAX + 1e-9, step)
    runs = [rocket(mixture(x, N2O_FORMULA, n2o_h), PC_BAR, PE_BAR) for x in of]
    return of, np.array([r["cstar"] for r in runs]), np.array([r["isp"] for r in runs])


def fit(of, y):
    c = np.polynomial.Polynomial.fit(of, y, DEGREE).convert().coef
    c = np.array([float(f"{v:.6g}") for v in c])  # as written in the simulator
    return c, np.max(np.abs(np.polynomial.polynomial.polyval(of, c) / y - 1))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n2o-enthalpy", type=float, default=N2O_TANK_H, help="J/mol (default %(default)s)")
    of, cstar, isp = curves(ap.parse_args().n2o_enthalpy)
    print("  O/F   c* [m/s]  Isp [m/s]  Isp [s]")
    for row in zip(of[::2], cstar[::2], isp[::2]):
        print(f"{row[0]:5.1f} {row[1]:10.1f} {row[2]:10.1f} {row[2] / 9.80665:8.1f}")
    for name, y in (("cstar_coeff", cstar), ("isp_coeff", isp)):
        c, err = fit(of, y)
        print(f"{name}: [{', '.join(f'{v:.6g}' for v in c)}]  (fit error at most {100 * err:.2f} %)")
