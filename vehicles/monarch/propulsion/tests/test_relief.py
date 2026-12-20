import math

import pytest

from gtpl_prop import relief as r


def test_ideal_gas_k_for_nitrogen_is_1p40():
    k, z, mw = r.gas_properties("Nitrogen", 3.4e6, 300.0, "ideal")
    assert k == pytest.approx(1.40, abs=0.002)
    assert mw == pytest.approx(28.013, abs=1e-3)
    k_real, _, _ = r.gas_properties("Nitrogen", 3.4e6, 300.0, "real")
    assert k_real > 1.44  # the value the old scripts used


def test_api_c_reference_value():
    # API 520 Table: C = 356 (US) for k = 1.40; SI C = 520 sqrt(...) = 2.7024 * ... ; check via ratio.
    assert r.api_c(1.40) / 520.0 == pytest.approx(math.sqrt(1.4 * (2 / 2.4) ** (2.4 / 0.4)))
    assert r.critical_pressure_ratio(1.4) == pytest.approx(0.5283, abs=1e-4)


def test_gas_area_scales_with_kd_and_kc():
    base = r.size_gas(0.1642, 3.4e6, 300.0, 101325.0, 1.4, 1.0, 28.0, kd=0.975)
    disk = r.size_gas(0.1642, 3.4e6, 300.0, 101325.0, 1.4, 1.0, 28.0, kd=0.62)
    combo = r.size_gas(0.1642, 3.4e6, 300.0, 101325.0, 1.4, 1.0, 28.0, kd=0.975, kc=0.9)
    assert base["flow_regime"] == "critical"
    assert disk["area_mm2"] == pytest.approx(base["area_mm2"] * 0.975 / 0.62)
    assert combo["area_mm2"] == pytest.approx(base["area_mm2"] / 0.9)


def test_subcritical_branch():
    res = r.size_gas(0.1, 2.0e5, 300.0, 1.5e5, 1.4, 1.0, 28.0)
    assert res["flow_regime"] == "subcritical"


def test_omega_si_matches_us_form():
    # Same state in both unit systems: SI omega must equal 0.185 * (US group).
    rho, cp, t, ps, v, h = 841.3, 2393.1, 293.15, 5.0525e6, 5.056e-3, 1.6993e5
    w_si = r.omega_s(rho, cp, t, ps, v, h)
    us = 0.185 * (rho * 0.0624279606) * (cp * 0.000238845897) * (t * 1.8) * (ps / 6894.757) * (
        (v * 16.01846337) / (h * 0.000429922614)) ** 2
    assert w_si == pytest.approx(us, rel=2e-3)
    assert 1.0 < w_si < 10.0  # not the ~5.7e6 the old squared form gave


@pytest.mark.parametrize("omega", [0.8, 2.6, 10.0])
def test_low_and_high_subcooling_regions_meet(omega):
    p0, rho = 90e5, 800.0
    eta_st = 2 * omega / (1 + 2 * omega)
    lo = r.subcooled_mass_flux(p0, eta_st * p0 * (1 - 1e-9), 1e5, rho, omega)
    hi = r.subcooled_mass_flux(p0, eta_st * p0 * (1 + 1e-9), 1e5, rho, omega)
    assert lo["region"] == "high" and hi["region"] == "low"
    assert hi["G"] == pytest.approx(lo["G"], rel=1e-4)


def test_n2o_relief_case_is_high_subcooling():
    p0 = (80.0 * 1.1 + 1.01325) * 1e5
    res = r.size_subcooled_liquid_coolprop(0.56, "NitrousOxide", 293.15, p0, 101325.0, kd=0.65, kc=0.9)
    assert res["region"] == "high" and res["regime"] == "critical"
    assert res["omega_s"] == pytest.approx(2.64, abs=0.02)
    assert res["area_mm2"] == pytest.approx(11.895, rel=1e-3)
