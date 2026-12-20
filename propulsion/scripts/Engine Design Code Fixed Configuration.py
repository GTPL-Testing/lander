"""Evaluate a fixed hybrid engine configuration (given grain length and mdot_ox).

Computes the burn history (port growth, O/F, thrust, Pc) for the inputs below.
If THROAT_DIAMETER_MM is None the throat is sized so the burn-averaged Pc
equals p_cham. Logic lives in gtpl_prop/hre_design.py (mode "fixed_config").

Needs cea.exe: set CEA_EXE / CEA_DATA_DIR, or put cea.exe and data/ in this
folder. CEA runs are written to CEA_Results/ next to this script (the old
hardcoded C:\\Users\\... paths are gone).
"""

import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent))

from gtpl_prop.hre_design import HybridInputs, main  # noqa: E402

INPUTS = HybridInputs(
    grain_length_m=0.2,
    m_dot_ox_kg_s=0.45,
    throat_diameter_mm=None,   # set if the real throat diameter is known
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
    main("fixed_config", INPUTS, SCRIPT_DIR)
