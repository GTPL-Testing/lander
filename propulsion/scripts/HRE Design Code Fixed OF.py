"""Hybrid engine sizing at a fixed target average O/F.

Solves grain length and oxidizer flow so the burn-averaged thrust and O/F hit
their targets. Logic lives in gtpl_prop/hre_design.py (mode "fixed_of").

Needs cea.exe: set CEA_EXE / CEA_DATA_DIR, or put cea.exe and data/ in this
folder. CEA runs are written to CEA_Results/ next to this script.
"""

import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent))

from gtpl_prop.hre_design import HybridInputs, main  # noqa: E402

INPUTS = HybridInputs(
    target_avg_thrust_n=1000.0,
    target_avg_of=7.1,
    port_diameter_initial_m=0.05,
    regression_a=0.0000722,
    regression_n=0.67,
    fuel_density_kg_m3=900.0,
    p_cham_pa=40e5,
    expansion_ratio=5.4830,
    burn_time_s=40.0,
    n2o_temperature_c=20.0,
    cea_oxidizer="N2O(L)",
    eta_cstar=0.90,
    eta_cf=0.90,
)

if __name__ == "__main__":
    main("fixed_of", INPUTS, SCRIPT_DIR)
