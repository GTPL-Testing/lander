import importlib.util
import sys

import pytest

from conftest import PROPULSION_DIR

_path = PROPULSION_DIR / "Pressure Ladder" / "Pressure Ladder Calculator.py"
_spec = importlib.util.spec_from_file_location("pressure_ladder", _path)
pl = importlib.util.module_from_spec(_spec)
sys.modules["pressure_ladder"] = pl
_spec.loader.exec_module(pl)


def test_tube_inner_diameter():
    assert pl.tube_inner_diameter_m(0.5, 0.035 * pl.IN_TO_M) == pytest.approx(10.922e-3, abs=1e-6)
    with pytest.raises(ValueError):
        pl.tube_inner_diameter_m(0.25, 0.2 * pl.IN_TO_M)


@pytest.mark.parametrize("beta", [1.0, 0.8, 0.6])
def test_converging_wye_matches_crane_eq_2_35(beta):
    q = 0.4
    c, d, e, f = pl.tee_c_converging(q, beta), 1.0, 2.0, 1.41
    expected = c * (1 + d * (q / beta**2) ** 2 - e * (1 - q) ** 2 - (f / beta**2) * q**2)
    assert pl.crane_tee_wye_k("converging", "branch", 45.0, q, beta) == pytest.approx(expected)


def test_gas_cv_tends_to_liquid_formula_at_small_dp():
    # At x -> 0 the ISA gas relation reduces to the liquid one, which ties the
    # N6 constant to the gpm/psi liquid formula used for liquids.
    rho, p1, cv, mdot = 50.0, 60e5, 4.3, 0.01
    gas_dp = pl.gas_cv_pressure_drop_pa(mdot, cv, p1, rho, gamma=1.4)
    q_gpm = mdot / rho * pl.M3_S_TO_GPM
    liquid_dp = (rho / pl.WATER_DENSITY_KG_M3) * (q_gpm / cv) ** 2 * pl.PSI_TO_PA
    assert gas_dp / p1 < 0.01
    assert gas_dp == pytest.approx(liquid_dp, rel=0.02)


def test_gas_cv_choked_raises():
    with pytest.raises(ValueError, match="choked"):
        pl.gas_cv_pressure_drop_pa(5.0, 0.1, 10e5, 11.0, gamma=1.4)


def test_gas_case_uses_compressible_cv():
    case = pl.FlowCase(fluid="GN2", temperature_k=293.15, inlet_pressure_pa=60e5, mass_flow_kg_s=0.05,
                       pipe_inner_diameter_m=pl.tube_inner_diameter_m(0.5, 0.035 * pl.IN_TO_M), nominal_size_in=0.5)
    rows = pl.run_pressure_ladder(case, [pl.ComponentSpec("Valve", "custom_cv", custom_cv=0.5)])
    assert 0.0 < rows[0].delta_p_pa < 0.5 * 60e5


def test_negative_outlet_pressure_is_rejected():
    case = pl.FlowCase(fluid="WATER", temperature_k=293.15, inlet_pressure_pa=2e5, mass_flow_kg_s=2.0,
                       pipe_inner_diameter_m=0.005, nominal_size_in=0.5)
    with pytest.raises(ValueError, match="exceeds"):
        pl.run_pressure_ladder(case, [pl.ComponentSpec("Long thin line", "pipe", length_m=50.0)])


def test_monarch_ladder_loads_and_runs():
    case, comps = pl.load_ladder_file(str(PROPULSION_DIR / "Pressure Ladder" / "MonarchGroundPFS.json"))
    assert case.pipe_inner_diameter_m == pytest.approx(10.922e-3, abs=1e-6)
    rows = pl.run_pressure_ladder(case, comps)
    assert sum(r.delta_p_pa for r in rows) / 1e5 == pytest.approx(3.21, abs=0.05)
