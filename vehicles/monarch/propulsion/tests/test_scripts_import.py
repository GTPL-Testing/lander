"""Every entry script must at least load (inputs parse, imports resolve).

Scripts are run with a run_name other than "__main__", so guarded scripts
only define their inputs; unguarded calculators (Showerhead, GN2 blowdown)
run fully, which takes well under a second each.
"""

import os
import runpy

import pytest

from conftest import PROPULSION_DIR

os.environ.setdefault("MPLBACKEND", "Agg")

SCRIPTS = [
    "scripts/API 520 D2.2 Subcooled Liquid Relief Sizing.py",
    "scripts/Engine Design Code Fixed Configuration.py",
    "scripts/GN2 Blowdown Source Check.py",
    "scripts/HRE Design Code Fixed OF.py",
    "scripts/HRE Design Code Optimal Isp.py",
    "scripts/Injector Cd Calculator.py",
    "scripts/Simulator Engine Curves.py",
    "scripts/Showerhead Orifice & SMD Calculator.py",
    "scripts/Tank Fill Mass Calculator.py",
    "OF Properties/N2OPW.py",
    "OF Properties/LOXPW.py",
    "OF Properties/LOXRP1.py",
    "Project DGF/PRV Sizing Vapor.py",
    "Project DGF/RD Sizing Vapor.py",
    "Pressure Ladder/Pressure Ladder Calculator.py",
    "mtv-sim/dynamic_pid.py",
    "mtv-sim/pid_tuning_runner.py",
    "mtv-sim/valve-sim/valve_sim.py",
]


@pytest.mark.parametrize("rel", SCRIPTS)
def test_script_loads(rel, capsys):
    path = PROPULSION_DIR / rel
    assert path.exists(), rel
    if rel.endswith("valve_sim.py"):
        pytest.importorskip("pandas")
    runpy.run_path(str(path), run_name="script_smoke_test")


def test_every_python_script_is_listed():
    found = {
        str(p.relative_to(PROPULSION_DIR))
        for p in PROPULSION_DIR.rglob("*.py")
        if "gtpl_prop" not in p.parts and "tests" not in p.parts and "Design Literature" not in p.parts
    }
    assert found == set(SCRIPTS)
