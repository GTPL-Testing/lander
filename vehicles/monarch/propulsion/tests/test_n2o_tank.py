import math

import pytest

from gtpl_prop import n2o_tank as t


def test_fill_mass_matches_density_times_liquid_volume():
    m = t.fill_mass_kg(2.8, 0.15, 29.5)
    assert m == pytest.approx(694.54 * 0.85 * 2.8e-3, rel=1e-3)


def test_state_at_fill_temperature_reproduces_ullage():
    m = t.fill_mass_kg(2.8, 0.15, 20.0)
    mv = t.ullage_vapour_mass_kg(2.8, 0.15, 20.0)
    s = t.state_after_warming(m, 2.8, 20.0, mv)
    assert s.liquid_volume_fraction == pytest.approx(0.85, abs=1e-6)
    assert not s.liquid_full


def test_more_ullage_raises_lock_temperature():
    def lock(u):
        return t.liquid_full_temperature_c(t.fill_mass_kg(2.8, u, 29.5), 2.8,
                                           t.ullage_vapour_mass_kg(2.8, u, 29.5))
    assert 32.0 < lock(0.10) < lock(0.15) < lock(0.20) < 36.4


def test_supercritical_flag():
    s = t.state_after_warming(1.0, 2.8, 40.0)
    assert s.supercritical and math.isnan(s.liquid_volume_fraction)
