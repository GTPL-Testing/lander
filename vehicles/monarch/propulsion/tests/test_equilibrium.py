"""gtpl_prop.equilibrium against the committed CEA run, and the simulator's curves against it."""

import re
from pathlib import Path

import numpy as np
import pytest

from conftest import DATA_DIR
from gtpl_prop import cea
from gtpl_prop.equilibrium import N2O_FORMULA, O2_FORMULA, mixture, rocket

SIM = Path(__file__).resolve().parents[4] / "sim/RocketSimulation/rust_rocket_sim/src/fluid_dynamics.rs"
N2O_TANK_H = 71970.0  # J/mol, see scripts/Simulator Engine Curves.py


def test_matches_cea_for_lox_paraffin():
    ref = cea.parse_cea_output((DATA_DIR / "cea_lox_paraffin_pc40_of7p1.out").read_text())
    r = rocket(mixture(7.1, O2_FORMULA, -12979.0), 40.0, 1.01325)
    assert r["cstar"] == pytest.approx(ref["cstar"], rel=5e-4)
    assert r["isp"] == pytest.approx(ref["isp_ms"], rel=5e-4)
    assert r["tc"] == pytest.approx(ref["t_c"], abs=3.0)
    assert r["te"] == pytest.approx(ref["t_e"], abs=3.0)
    assert r["mw"] == pytest.approx(ref["mw_c"], rel=5e-4)
    assert r["x"]["CO2"] == pytest.approx(0.243587, rel=2e-3)
    assert r["x"]["OH"] == pytest.approx(0.053349, rel=5e-3)


@pytest.mark.parametrize("of", [4.0, 5.5, 7.1, 9.0, 12.0])
def test_simulator_curves(of):
    text = SIM.read_text()

    def curve(name):
        coeffs = re.search(rf"{name}: array!\[(.*?)\]", text, re.S).group(1)
        return np.polynomial.polynomial.polyval(of, [float(c) for c in coeffs.split(",") if c.strip()])

    r = rocket(mixture(of, N2O_FORMULA, N2O_TANK_H), 40.0, 1.01325)
    assert curve("cstar_coeff") == pytest.approx(r["cstar"], rel=3e-3)
    assert curve("isp_coeff") == pytest.approx(r["isp"], rel=3e-3)
