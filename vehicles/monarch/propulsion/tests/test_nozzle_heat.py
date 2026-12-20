import math

import numpy as np
import pytest

from conftest import PROPULSION_DIR
from gtpl_prop import nozzle_heat as nh

CSV = (PROPULSION_DIR / "Regen & Film Cooling" / "CEA OF7.1 PC40 N2OPW"
       / "chamber_props_pc_40p00_of_7p100_chamber_properties.csv")


@pytest.fixture(scope="module")
def gas():
    return nh.GasProperties.from_cea_csv(CSV)


def test_reads_cea_csv(gas):
    assert gas.t0_k == pytest.approx(3150.81)
    assert gas.gamma_c == pytest.approx(1.1372)
    assert gas.cp == pytest.approx(3641.2)
    assert gas.mu == pytest.approx(1.0456e-4)
    assert gas.cstar == pytest.approx(1452.88, abs=0.01)


def test_mach_from_area_ratio_round_trip():
    g = 1.2
    for m in (0.3, 2.5):
        ar = (1 / m) * ((2 / (g + 1)) * (1 + 0.5 * (g - 1) * m * m)) ** ((g + 1) / (2 * (g - 1)))
        assert nh.mach_from_area_ratio(ar, m > 1, g) == pytest.approx(m, rel=1e-8)


def test_bartz_throat_hand_calc(gas):
    dt, tw = 0.01456, 1000.0
    stag = 1 + 0.5 * (gas.gamma_c - 1)
    sigma = 1 / ((0.5 * tw / gas.t0_k * stag + 0.5) ** 0.68 * stag ** 0.12)
    expected = 0.026 / dt ** 0.2 * gas.mu ** 0.2 * gas.cp / gas.pr ** 0.6 * (gas.pc_pa / gas.cstar) ** 0.8 * sigma
    assert nh.bartz_h(dt, gas, 1.0, 1.0, gas.gamma_c, tw, dt) == pytest.approx(expected)


def test_heat_flux_peaks_at_throat_and_balances(gas):
    g, w = nh.NozzleGeometry(), nh.Wall()
    r = nh.analyze(gas, g, w, nh.DEFAULT_POSITIONS_MM)
    i = r["throat_index"]
    assert r["mach"][i] == pytest.approx(1.0)
    assert int(np.argmax(r["q"])) == i
    # Convective and conductive fluxes agree at the converged hot-wall temperature.
    conv = r["h"] * (r["t_aw"] - r["t_wall_hot"])
    cond = (r["t_wall_hot"] - w.back_face_temperature_k) * w.conductivity_w_mk / w.thickness_m
    assert np.allclose(conv, cond, rtol=1e-3)
    assert np.all(r["t_aw"] < gas.t0_k) and np.all(r["t_aw"] > 0.9 * gas.t0_k)


def test_curved_throat_geometry_is_continuous():
    g = nh.NozzleGeometry(curve_radius_mm=10.0)
    x = np.linspace(0, 64.12, 2001)
    d = nh.diameter_mm(g, x)
    assert np.min(d) == pytest.approx(g.throat_diameter_mm, abs=1e-3)
    assert np.max(np.abs(np.diff(d))) < 0.1
