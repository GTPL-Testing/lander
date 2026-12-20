"""Tests for gtpl_prop.cea against a committed CEA output.

tests/data/cea_lox_paraffin_pc40_of7p1.out is a copy of
"Regen & Film Cooling/CEA OF7.1 PC40 N2OPW/chamber_props_pc_40p00_of_7p100.out".
Despite that folder name the run is O2(L)/paraffin (see the reactant block).
"""

import os
import stat
import sys
from pathlib import Path

import pytest

from conftest import DATA_DIR
from gtpl_prop import cea

OUT = (DATA_DIR / "cea_lox_paraffin_pc40_of7p1.out").read_text()


def test_chamber_molecular_weight_is_not_the_label_digit():
    # Old parsers returned 1.0 here because the "1" in "M, (1/n)" was captured.
    d = cea.parse_cea_output(OUT)
    assert d["mw_c"] == pytest.approx(30.6719)
    assert d["mw_t"] == pytest.approx(30.9832)
    assert d["mw_e"] == pytest.approx(31.9811)


def test_station_values():
    d = cea.parse_cea_output(OUT)
    assert d["t_c"] == pytest.approx(3150.81)
    assert d["t_t"] == pytest.approx(2978.07)
    assert d["t_e"] == pytest.approx(2010.06)
    assert d["gamma_c"] == pytest.approx(1.1372)
    assert d["gamma_e"] == pytest.approx(1.1912)
    assert d["rho_c"] == pytest.approx(4.683)
    assert d["cp_c"] == pytest.approx(3.6412)
    assert d["visc_millipoise_c"] == pytest.approx(1.0456)
    # "Son. Vel., m/s" was never matched by the old "SON VEL" label.
    assert d["sonic_e"] == pytest.approx(788.99)
    assert d["mach_e"] == pytest.approx(2.8404)


def test_performance_values():
    d = cea.parse_cea_output(OUT)
    assert d["cf"] == pytest.approx(1.5425)
    assert d["cstar"] == pytest.approx(1452.90)
    assert d["ae_at"] == pytest.approx(6.3359)
    assert d["isp_s"] == pytest.approx(2241.07 / cea.G0)
    assert d["ivac_s"] == pytest.approx(2474.25 / cea.G0)
    # c* from CEA agrees with Isp/Cf to print precision.
    assert d["isp_ms"] / d["cf"] == pytest.approx(d["cstar"], rel=2e-4)


def test_parse_fortran_d_exponent_and_missing_row():
    text = " P, BAR   0.4000D+02  0.2307D+02  0.1013D+01\n"
    assert cea.parse_property_row(text, "P, BAR") == pytest.approx([40.0, 23.07, 1.013])
    assert cea.parse_property_row(text, "T, K") == []


def test_n2o_liquid_enthalpy():
    # Liquid at 298 K sits ~10.5 kJ/mol below the 82.05 kJ/mol gas value.
    assert cea.n2o_liquid_enthalpy_kj_mol(298.15) == pytest.approx(71.5, abs=0.3)
    assert cea.n2o_liquid_enthalpy_kj_mol(293.15) < cea.n2o_liquid_enthalpy_kj_mol(298.15)
    with pytest.raises(ValueError):
        cea.n2o_liquid_enthalpy_kj_mol(315.0)


def test_input_deck_uses_liquid_n2o_by_default():
    deck = cea.build_input_text(40.0, 7.1, 39.48)
    assert "oxid=N2O(L) N 2 O 1" in deck
    assert "h,kj/mol=" in deck
    assert "C 73 H 124" in deck
    legacy = cea.build_input_text(40.0, 7.1, 39.48, oxidizer="N2O(G)")
    assert "oxid=N2O wt%=100 t(k)=298.15" in legacy


@pytest.mark.skipif(sys.platform.startswith("win"), reason="uses a POSIX shell script as fake CEA")
def test_runner_and_sweep_with_fake_cea(tmp_path):
    # Fake executable: copies the committed output to <base>.out, like CEA does.
    fake = tmp_path / "cea.exe"
    fake.write_text(f"#!/bin/sh\ncp '{DATA_DIR / 'cea_lox_paraffin_pc40_of7p1.out'}' \"$1.out\"\n")
    fake.chmod(fake.stat().st_mode | stat.S_IEXEC)
    runner = cea.CEARunner(exe=fake, data_dir=tmp_path)
    res = cea.sweep_of(runner, 40.0, 1.01325, [6.0, 7.0], tmp_path / "out", log=None)
    assert list(res["of"]) == [6.0, 7.0]
    assert res["mw_c"] == pytest.approx([30.6719, 30.6719])
    assert (tmp_path / "out" / "pc_40p00_of_6p0000.inp").exists()


def test_runner_missing_exe(tmp_path):
    runner = cea.CEARunner(exe=tmp_path / "nope.exe", data_dir=tmp_path)
    with pytest.raises(FileNotFoundError):
        runner.run("x", "deck", tmp_path)
