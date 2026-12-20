"""O/F sweep for LOX / paraffin at Pc = 40 bar, Pe = 1 atm.

Runs NASA CEA through gtpl_prop.cea and plots Cf, Isp, c*, Tc, gamma, MW and
exit Mach versus O/F. Needs cea.exe: set CEA_EXE / CEA_DATA_DIR or put
cea.exe and data/ next to this script. Outputs go to CEA_Results/run_<time>/.

"""

import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent))

from gtpl_prop.of_sweep import plot_of_sweep, run_of_sweep, summarize  # noqa: E402

PRESSURE_BAR = 40.0
PE_BAR = 1.01325  # 1 atm exit pressure
OX_NAME, FUEL_NAME = "LOX", "Paraffin"
OXIDIZER = "O2(L)"
OX_TEMP_K = 90.17
FUEL = "paraffin"
FUEL_TEMP_K = 298.15

if __name__ == "__main__":
    res = run_of_sweep(
        SCRIPT_DIR,
        oxidizer=OXIDIZER,
        ox_temp_k=OX_TEMP_K,
        fuel=FUEL,
        fuel_temp_k=FUEL_TEMP_K,
        pc_bar=PRESSURE_BAR,
        pe_bar=PE_BAR,
    )
    plot_of_sweep(res, f"{OX_NAME} / {FUEL_NAME} O/F Sweep at Pc = {PRESSURE_BAR:.1f} bar, Pe = {PE_BAR:.5f} bar")
    summarize(res)
