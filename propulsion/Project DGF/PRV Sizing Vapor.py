"""API 520 Part I preliminary sizing for a gas/vapour PRV (one relieving condition).

Calculates the required effective discharge area for the condition in
USER_INPUTS. It does not determine relief scenarios or the required
relieving flow. Equations and coefficient notes: gtpl_prop/relief.py.

k uses the ideal-gas basis that the API 520 equations are written for
(1.40 for N2); real-gas effects enter through Z. Set "k_basis": "real" only
to reproduce the old numbers. Select and verify the final valve with
certified manufacturer capacity data.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gtpl_prop import relief  # noqa: E402

# All pressures ABSOLUTE.
USER_INPUTS = {
    "mass_flow_kg_s": 0.1642,           # required relieving flow [kg/s]
    "fluid": "Nitrogen",                # CoolProp fluid name
    "p1_pa_abs": 3_401_325.0,           # relieving pressure at PRV inlet [Pa abs]
    "temperature_k": 300.0,             # relieving temperature [K]
    "p2_pa_abs": 101_325.0,             # back pressure at PRV outlet [Pa abs]
    "kd": relief.KD_PRV_GAS,            # API preliminary PRV coefficient (0.975)
    "kb": 1.0,                          # back-pressure correction
    "k_basis": "ideal",
}

if __name__ == "__main__":
    result = relief.size_gas_coolprop(device="prv", **USER_INPUTS)
    print("PRV preliminary API 520 sizing")
    for key, value in result.items():
        print(f"{key}: {value}")
    print(f"Smallest API 526 orifice: {relief.api526_orifice(result['area_mm2']) or 'larger than T'}")
