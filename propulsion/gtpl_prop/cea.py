"""Shared NASA CEA wrapper and output parser.

Every propulsion script that runs CEA goes through this module so that the
input deck, the executable lookup and the output parser live in one place.

Executable lookup
-----------------
``CEA_EXE`` and ``CEA_DATA_DIR`` environment variables win. Otherwise the
caller passes ``exe``/``data_dir`` (usually ``<script dir>/cea.exe`` and
``<script dir>/data``). Nothing here hardcodes a personal machine path.

Oxidizer state
--------------
The hybrid feeds N2O as a saturated liquid. CEA's thermo library only has
gaseous N2O, so ``oxidizer_card("N2O(L)", ...)`` writes a custom reactant with
an explicit enthalpy equal to the liquid enthalpy at the feed temperature
(see :func:`n2o_liquid_enthalpy_kj_mol`). Entering N2O as gas at 298 K
over-states the propellant energy by about 10.5 to 11.5 kJ/mol of N2O
(the vaporisation enthalpy plus real-gas departure), which raises Tc, c* and
Isp slightly. The old behaviour is still available as ``"N2O(G)"``.
"""

from __future__ import annotations

import os
import re
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional

import numpy as np

G0 = 9.80665

# NIST Chemistry WebBook, nitrous oxide: standard enthalpy of formation of the
# ideal gas at 298.15 K.
N2O_HF298_GAS_KJ_MOL = 82.05

# Paraffin (C73H124) card used by every team script so far.
PARAFFIN_CARD = "fuel=Paraffin wt%=100 t(k)={t_k} h,cal/mol=-444600 C 73 H 124"

_FUEL_CARDS = {
    "paraffin": PARAFFIN_CARD,
    "rp-1": "fuel=RP-1 wt%=100 t(k)={t_k}",
}

# Matches a CEA number: 3150.81, -1.0175, 0.4683E+1, 6.002E-4, NaN.
_FLOAT_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[Ee][-+]?\d+)?|NAN")


# ---------------------------------------------------------------------------
# Input deck
# ---------------------------------------------------------------------------

def n2o_liquid_enthalpy_kj_mol(temperature_k: float) -> float:
    """Absolute molar enthalpy of saturated liquid N2O at ``temperature_k``.

    Built as Hf(gas, 298.15 K) + [h_liq,sat(T) - h_gas(298.15 K, 1 atm)], with
    the bracket taken from CoolProp so both states share one reference.
    About 71.5 kJ/mol at 298 K and 70.9 kJ/mol at 293 K.
    """
    from CoolProp.CoolProp import PropsSI

    t_crit = PropsSI("Tcrit", "NitrousOxide")
    if not 182.0 < temperature_k < t_crit:
        raise ValueError(
            f"N2O liquid enthalpy needs 182 K < T < Tcrit={t_crit:.2f} K, got {temperature_k:.2f} K."
        )
    molar_mass = PropsSI("M", "NitrousOxide")  # kg/mol
    h_liq = PropsSI("Hmass", "T", temperature_k, "Q", 0, "NitrousOxide")
    h_gas_ref = PropsSI("Hmass", "T", 298.15, "P", 101325.0, "NitrousOxide")
    return N2O_HF298_GAS_KJ_MOL + (h_liq - h_gas_ref) * molar_mass / 1000.0


def oxidizer_card(oxidizer: str = "N2O(L)", temperature_k: Optional[float] = None) -> str:
    """Return the CEA ``oxid=`` reactant line.

    oxidizer:
        ``"N2O(L)"``  saturated liquid nitrous at ``temperature_k`` (default 293.15 K)
        ``"N2O(G)"``  legacy: library gaseous N2O at ``temperature_k`` (default 298.15 K)
        ``"O2(L)"``   liquid oxygen at ``temperature_k`` (default 90.17 K)
    """
    key = oxidizer.upper()
    if key == "N2O(L)":
        t_k = 293.15 if temperature_k is None else temperature_k
        h = n2o_liquid_enthalpy_kj_mol(t_k)
        return f"oxid=N2O(L) N 2 O 1 wt%=100 t(k)={t_k:.2f} h,kj/mol={h:.4f}"
    if key in ("N2O(G)", "N2O"):
        t_k = 298.15 if temperature_k is None else temperature_k
        return f"oxid=N2O wt%=100 t(k)={t_k}"
    if key in ("O2(L)", "LOX"):
        t_k = 90.17 if temperature_k is None else temperature_k
        return f"oxid=O2(L) wt%=100 t(k)={t_k}"
    raise ValueError(f"Unknown oxidizer {oxidizer!r}; use N2O(L), N2O(G) or O2(L).")


def fuel_card(fuel: str = "paraffin", temperature_k: float = 298.15) -> str:
    try:
        return _FUEL_CARDS[fuel.lower()].format(t_k=temperature_k)
    except KeyError:
        raise ValueError(f"Unknown fuel {fuel!r}; known: {sorted(_FUEL_CARDS)}") from None


def build_input_text(
    pc_bar: float,
    of_ratio: float,
    pressure_ratio: float,
    *,
    oxidizer: str = "N2O(L)",
    ox_temp_k: Optional[float] = None,
    fuel: str = "paraffin",
    fuel_temp_k: float = 298.15,
    transport: bool = False,
) -> str:
    """CEA rocket problem deck for one (Pc, O/F, Pc/Pe) point."""
    output = "output siunits transport" if transport else "output siunits"
    return (
        "problem rocket equilibrium\n"
        f"  p(bar)={pc_bar}\n"
        f"  o/f={of_ratio}\n"
        f"  pi/p={pressure_ratio}\n"
        "reactants\n"
        f"  {fuel_card(fuel, fuel_temp_k)}\n"
        f"  {oxidizer_card(oxidizer, ox_temp_k)}\n"
        f"{output}\n"
        "end\n"
    )


# ---------------------------------------------------------------------------
# Running CEA
# ---------------------------------------------------------------------------

@dataclass
class CEARunner:
    """Locates the CEA executable and runs decks in a results folder."""

    exe: Path
    data_dir: Path

    @classmethod
    def from_env(cls, default_dir: Path) -> "CEARunner":
        """Use $CEA_EXE / $CEA_DATA_DIR, else ``default_dir/cea.exe`` and ``default_dir/data``."""
        default_dir = Path(default_dir)
        exe = Path(os.environ.get("CEA_EXE", default_dir / "cea.exe"))
        data = Path(os.environ.get("CEA_DATA_DIR", default_dir / "data"))
        return cls(exe=exe, data_dir=data)

    def run(self, case_name: str, input_text: str, results_dir: Path, quiet: bool = False) -> str:
        results_dir = Path(results_dir)
        results_dir.mkdir(parents=True, exist_ok=True)
        base = results_dir / case_name
        base.with_suffix(".inp").write_text(input_text, encoding="utf-8")

        if not self.exe.exists():
            raise FileNotFoundError(
                f"CEA executable not found at {self.exe}. Set the CEA_EXE environment variable "
                "or place cea.exe next to the script."
            )
        env = os.environ.copy()
        env["CEA_DATA_DIR"] = str(self.data_dir)
        kwargs = {"stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL} if quiet else {}
        subprocess.run([str(self.exe), str(base)], check=True, cwd=str(results_dir), env=env, **kwargs)
        return base.with_suffix(".out").read_text(encoding="utf-8", errors="ignore")


# ---------------------------------------------------------------------------
# Parsing
# ---------------------------------------------------------------------------

def _to_float(token: str) -> float:
    try:
        return float(token)
    except ValueError:
        return float("nan")


def parse_property_row(out_text: str, label: str) -> List[float]:
    """Numbers on the first CEA table row whose label starts with ``label``.

    The label is matched case-insensitively against the start of the stripped
    line and the numbers are only read from the text *after* the label, so
    labels with digits in them (``M, (1/n)``) no longer leak into the values.
    Fortran ``D`` exponents are converted to ``E``. Returns [] if not found.
    """
    label_up = label.upper()
    for line in out_text.splitlines():
        stripped = line.strip()
        if not stripped.upper().startswith(label_up):
            continue
        rest = stripped[len(label_up):]
        # Drop any remainder of the label (e.g. "Ivac, m/s" when matching "IVAC")
        # by starting at the first run of whitespace followed by a number.
        m = re.search(r"\s+(?=[-+]?(?:\d|\.\d|NaN))", rest, flags=re.IGNORECASE)
        if m is None:
            return []
        values = rest[m.end():].upper().replace("D", "E")
        return [_to_float(tok) for tok in _FLOAT_RE.findall(values)]
    return []


def parse_cea_output(out_text: str) -> Dict[str, float]:
    """Parse the main rocket table of a CEA ``.out`` file.

    Returns chamber (``_c``), throat (``_t``) and exit (``_e``) values where
    CEA prints them, plus performance numbers. Isp/Ivac are converted from
    m/s (SI output) to seconds. c* is read directly from CEA; if CEA did not
    print it, it is rebuilt as Isp*g0/Cf.
    """
    nan = float("nan")
    data: Dict[str, float] = {}

    def station_values(prefix: str, label: str) -> None:
        vals = parse_property_row(out_text, label)
        data[f"{prefix}_c"] = vals[0] if len(vals) >= 1 else nan
        data[f"{prefix}_t"] = vals[1] if len(vals) >= 3 else nan
        data[f"{prefix}_e"] = vals[-1] if len(vals) >= 2 else nan

    station_values("p_bar", "P, BAR")
    station_values("t", "T, K")
    station_values("rho", "DENSITY")
    station_values("mw", "M, (1/N)")
    if np.isnan(data["mw_c"]):
        station_values("mw", "MW, MOL WT")
    station_values("cp", "CP, KJ/(KG-K)")
    station_values("gamma", "GAMMA")
    station_values("son_vel", "SON. VEL.")
    station_values("mach", "MACH")
    station_values("visc_millipoise", "VISC, MILLIPOIS")

    def perf(label: str) -> float:
        vals = parse_property_row(out_text, label)
        return vals[-1] if vals else nan

    data["cf"] = perf("CF")
    data["isp_ms"] = perf("ISP")
    data["ivac_ms"] = perf("IVAC")
    data["ae_at"] = perf("AE/AT")
    data["cstar"] = perf("C*")

    data["isp_s"] = data["isp_ms"] / G0
    data["ivac_s"] = data["ivac_ms"] / G0
    if np.isnan(data["cstar"]) and data["cf"] > 0:
        data["cstar"] = data["isp_ms"] / data["cf"]

    # Backwards-compatible names used by the older scripts.
    data["tc"] = data["t_c"]
    data["te"] = data["t_e"]
    data["sonic_e"] = data["son_vel_e"]
    return data


# ---------------------------------------------------------------------------
# Sweeps
# ---------------------------------------------------------------------------

SWEEP_KEYS = ("of", "cf", "isp_s", "ivac_s", "cstar", "tc", "te", "gamma_c", "gamma_e", "mw_c", "mw_e", "mach_e", "sonic_e")


def sweep_of(
    runner: CEARunner,
    pc_bar: float,
    pe_bar: float,
    of_values: Iterable[float],
    results_dir: Path,
    *,
    oxidizer: str = "N2O(L)",
    ox_temp_k: Optional[float] = None,
    fuel: str = "paraffin",
    fuel_temp_k: float = 298.15,
    log=print,
) -> Dict[str, np.ndarray]:
    """Run CEA over ``of_values`` at fixed Pc and Pe. Failed points are NaN."""
    rows = {k: [] for k in SWEEP_KEYS}
    pressure_ratio = pc_bar / pe_bar
    for of_ratio in of_values:
        of_ratio = float(of_ratio)
        case = f"pc_{pc_bar:.2f}_of_{of_ratio:.4f}".replace(".", "p")
        try:
            text = runner.run(
                case,
                build_input_text(
                    pc_bar, of_ratio, pressure_ratio,
                    oxidizer=oxidizer, ox_temp_k=ox_temp_k, fuel=fuel, fuel_temp_k=fuel_temp_k,
                ),
                results_dir,
                quiet=True,
            )
            parsed = parse_cea_output(text)
        except Exception as exc:  # keep sweeping; one bad point should not kill a sweep
            if log:
                log(f"CEA failed at O/F={of_ratio:.3f}: {exc}")
            parsed = {}
        rows["of"].append(of_ratio)
        for key in SWEEP_KEYS[1:]:
            rows[key].append(parsed.get(key, np.nan))
        if log and parsed:
            log(
                f"O/F={of_ratio:.3f} Cf={parsed['cf']:.4f} Isp={parsed['isp_s']:.2f} s "
                f"c*={parsed['cstar']:.1f} m/s Tc={parsed['tc']:.1f} K MWc={parsed['mw_c']:.3f}"
            )
    return {k: np.asarray(v, dtype=float) for k, v in rows.items()}
