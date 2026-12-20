"""API 520 Part I sizing for a standalone gas/vapour rupture disk.

Coefficient-of-discharge method (Kd = 0.62) for one relieving condition. The
result is the minimum net flow area (MNFA) the selected disk must have. It
does not size a disk/PRV combination (use the PRV script with kc=0.9) and it
does not determine relief scenarios. Kd = 0.62 is valid only when the API 520
restrictions checked by relief.coefficient_method_is_applicable hold;
otherwise use the flow-resistance (KR) method with manufacturer data.
Equations: gtpl_prop/relief.py. k uses the ideal-gas basis (see PRV script).
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gtpl_prop import relief  # noqa: E402

# All pressures ABSOLUTE.
USER_INPUTS = {
    "mass_flow_kg_s": 0.1642,           # required relieving flow [kg/s]
    "fluid": "Nitrogen",                # CoolProp fluid name
    "p1_pa_abs": 4_061_325.0,           # relieving pressure at disk inlet [Pa abs]
    "temperature_k": 300.0,             # relieving temperature [K]
    "p2_pa_abs": 101_325.0,             # back pressure at disk outlet [Pa abs]
    "kd": relief.KD_RUPTURE_DISK,       # API standalone-disk coefficient (0.62)
    "k_basis": "ideal",
}

if __name__ == "__main__":
    result = relief.size_gas_coolprop(device="rupture_disk", **USER_INPUTS)
    result["required_mnfa_mm2"] = result.pop("area_mm2")
    print("Standalone rupture-disk preliminary API 520 sizing")
    for key, value in result.items():
        print(f"{key}: {value}")
    print("Select a disk whose manufacturer MNFA is at least the required MNFA.")
