"""Smoke and consistency tests for gtpl_prop.hre_design with a synthetic CEA table."""

import numpy as np
import pytest

from gtpl_prop import hre_design as hd


def synthetic_profile(of_min, of_max, step=0.2):
    of = np.arange(of_min, of_max + 0.5 * step, step)
    cstar = np.maximum(800.0, 1500 - 20 * (of - 7) ** 2)
    cf = 1.40 + 0.01 * of
    isp = cstar * cf / hd.cea.G0
    return {"of": of, "cf": cf, "isp_s": isp, "ivac_s": 1.1 * isp, "cstar": cstar,
            "tc": np.maximum(1200.0, 3000 - 30 * (of - 7) ** 2)}


def quiet(*_):
    pass


def test_fixed_of_hits_targets():
    inp = hd.HybridInputs(target_avg_of=7.1)
    res = hd.run("fixed_of", inp, synthetic_profile, log=quiet)
    assert res.converged
    assert res.final["avg_thrust"] == pytest.approx(1000.0, abs=1e-3)
    assert res.final["avg_of_ratio"] == pytest.approx(7.1, abs=1e-3)
    # Same numbers the pre-refactor script printed for this synthetic table.
    assert res.final["L"] == pytest.approx(0.215846, abs=2e-6)
    assert res.final["m_dot_o"] == pytest.approx(0.492599, abs=2e-6)
    assert res.nozzle["dt_mm"] == pytest.approx(15.5059, abs=1e-3)


def test_optimal_isp_uses_peak_of():
    res = hd.run("optimal_isp", hd.HybridInputs(), synthetic_profile, log=quiet)
    # Isp = c*(O/F) * Cf(O/F) peaks slightly above the c* peak at 7.
    assert 7.0 < res.target_of < 7.5
    assert res.final["avg_of_ratio"] == pytest.approx(res.target_of, abs=1e-3)


def test_fixed_config_auto_throat_gives_nominal_mean_pc():
    inp = hd.HybridInputs(grain_length_m=0.2, m_dot_ox_kg_s=0.45)
    res = hd.run("fixed_config", inp, synthetic_profile, log=quiet)
    assert np.mean(res.nozzle["pc_profile_bar"]) == pytest.approx(40.0, rel=1e-9)
    assert res.final["avg_thrust"] == pytest.approx(908.96, abs=0.01)


def test_fixed_config_out_of_bounds_is_rejected():
    inp = hd.HybridInputs(grain_length_m=5.0, m_dot_ox_kg_s=0.45)
    with pytest.raises(RuntimeError, match="outside the allowed range"):
        hd.run("fixed_config", inp, synthetic_profile, log=quiet)


def test_length_for_target_of_is_exact():
    inp = hd.HybridInputs()
    L = hd.length_for_target_avg_of(0.5, 6.5, inp)
    ev = hd.evaluate_design(L, 0.5, synthetic_profile(0.3, 20), inp, log=quiet)
    assert ev["avg_of_ratio"] == pytest.approx(6.5, rel=1e-12)
