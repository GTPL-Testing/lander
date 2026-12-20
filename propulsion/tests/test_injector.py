import math

import pytest
from CoolProp.CoolProp import PropsSI

from gtpl_prop import injector as inj

T = 293.15
PV = PropsSI("P", "T", T, "Q", 0, "NitrousOxide")


def test_spi_round_trip():
    rho, dp, area, cd = 785.0, 15e5, 8.4e-5, 0.31
    mdot = inj.spi_mass_flow(cd, area, rho, dp)
    assert mdot == pytest.approx(cd * area * math.sqrt(2 * rho * dp))
    assert inj.spi_cd(mdot, area, rho, dp) == pytest.approx(cd)
    assert inj.spi_area(mdot, cd, rho, dp) == pytest.approx(area)
    assert inj.spi_dp(mdot, cd * area, rho) == pytest.approx(dp)


def test_spi_rejects_bad_inputs():
    with pytest.raises(ValueError):
        inj.spi_cd(0.4, 1e-5, 785.0, 0.0)


def test_models_are_ordered_for_saturated_n2o():
    p2 = 30e5
    g_spi = inj.mass_flux("spi", PV, T, p2)
    g_hem = inj.mass_flux("hem", PV, T, p2)
    g_dyer = inj.mass_flux("dyer", PV, T, p2)
    assert g_hem < g_dyer < g_spi


def test_hem_chokes():
    # Below the critical pressure ratio the HEM flux stops growing.
    assert inj.hem_mass_flux(PV, T, 15e5) == pytest.approx(inj.hem_mass_flux(PV, T, 20e5), rel=0.01)


def test_dyer_is_spi_when_vapour_pressure_below_downstream():
    # Strongly subcooled: pv < p2, so Dyer collapses to SPI.
    p1, p2 = 80e5, 60e5
    assert inj.dyer_mass_flux(p1, T, p2) == pytest.approx(inj.mass_flux("spi", p1, T, p2))
