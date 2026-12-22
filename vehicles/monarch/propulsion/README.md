# Propulsion

Propulsion design and analysis for GT Propulsive Landers: hybrid engine
sizing (N2O / paraffin, 1000 N, Pc 40 bar, O/F 7.1), feed system, relief
sizing, nozzle thermal analysis and the MTV throttle-valve simulation.

## Setup

```
cd propulsion
python -m pip install -r requirements.txt      # or: pip install -e .[test,valve-sim]
python -m pytest                                # library and script smoke tests
```

Scripts that run NASA CEA need the CEA executable. Set `CEA_EXE` (path to
`cea.exe` or the Unix build) and `CEA_DATA_DIR` (folder with `thermo.lib` and
`trans.lib`), or place `cea.exe` and `data/` next to the script. CEA runs and
caches are written next to the script in `CEA_Results/`, `CEA_Cache/` and
`FF_Cache/` (gitignored). No script contains a personal machine path.

Every script adds `vehicles/monarch/propulsion/` to `sys.path` itself, so they run from any
working directory without installing anything.

## Shared library: `gtpl_prop/`

| Module | What it does |
|--------|--------------|
| `cea.py` | CEA deck builder, runner (`CEARunner.from_env`) and output parser, O/F sweeps. N2O can be fed as saturated liquid (`"N2O(L)"`, custom reactant with the CoolProp liquid enthalpy) or as the old library gas at 298 K (`"N2O(G)"`). |
| `equilibrium.py` | Shifting-equilibrium c*, Isp and temperatures for paraffin with N2O or O2, for machines without CEA. Agrees with the committed CEA run to 0.02 % on c* and Isp. |
| `of_sweep.py` | O/F sweep driver and plots used by `OF Properties/`. |
| `hre_design.py` | Hybrid engine sizing: regression law, CEA performance table, solver. Modes `optimal_isp`, `fixed_of`, `fixed_config`. |
| `injector.py` | Orifice flow: SPI `Cd*A*sqrt(2*rho*dP)` helpers, HEM and Dyer two-phase mass flux for N2O. |
| `n2o_tank.py` | Fill mass for a target ullage, liquid fraction after warming, liquid-full temperature. |
| `relief.py` | API 520 Part I: gas/vapour PRV and rupture disk sizing, subcooled-liquid omega method, API 526 orifice pick. |
| `nozzle_heat.py` | Bartz gas-side heat transfer along the nozzle; Python twin of `Nozzle Thermal Analysis/Nozzle_Flow.m`. |

Tests are in `tests/` (`tests/data/` holds a committed CEA output used by the
parser tests).

## Scripts

Status: **OK** runs as is; **needs CEA** runs once a CEA executable is
available; **check** works but has an open modelling question noted.

### `scripts/`

| Script | Inputs (top of file) | Outputs | Status |
|--------|----------------------|---------|--------|
| `HRE Design Code Optimal Isp.py` | `HybridInputs`: target thrust, regression a/n, grain and nozzle data, efficiencies | Grain length, mdot_ox, burn history (thrust, Pc, O/F, port), throat/exit sizes, plots. O/F = peak CEA Isp. | needs CEA |
| `HRE Design Code Fixed OF.py` | as above plus `target_avg_of` (7.1) | same, at the fixed O/F | needs CEA |
| `Engine Design Code Fixed Configuration.py` | grain length, mdot_ox, optional throat diameter | burn history for that hardware; throat sized for mean Pc if not given | needs CEA |
| `Simulator Engine Curves.py` | N2O enthalpy | c* and Isp against O/F, and the polynomial coefficients the flight simulator uses | OK |
| `Injector Cd Calculator.py` | measured mdot, dP, flow area, T; optional inlet pressure | Cd (SPI, plus HEM and Dyer if inlet pressure given) | OK |
| `Showerhead Orifice & SMD Calculator.py` | target mdot, Cd, orifice count, dP, T, `FLOW_MODEL` | orifice diameter, velocity, Sauter mean diameter | OK |
| `Tank Fill Mass Calculator.py` | tank volume, ullage (15 %), fill T, max expected T | fill mass, liquid fraction at max T, liquid-full temperature, warning | check: with 15 % ullage at 29.5 C the tank goes liquid-full at 33.8 C; `MAX_EXPECTED_TEMPERATURE_C` (35 C) needs confirming |
| `GN2 Blowdown Source Check.py` | source and run tank volumes, pressures, T | final source pressure and GN2 used (isothermal) | OK |
| `API 520 D2.2 Subcooled Liquid Relief Sizing.py` | N2O T, set pressure, overpressure, device mode, `RELIEF_SCENARIO` | omega_s, subcooling region, mass flux, required area, API 526 letter | check: relief flow is a placeholder (engine mdot 0.56 kg/s), replace with the governing scenario |

### `OF Properties/`

`N2OPW.py`, `LOXPW.py`, `LOXRP1.py`: CEA O/F sweeps at Pc 40 bar, Pe 1 atm
for N2O/paraffin, LOX/paraffin and LOX/RP-1. Outputs Cf, Isp, Ivac, c*, Tc,
gamma, MW and exit Mach vs O/F and a peak-c* summary. Status: needs CEA.

### `Project DGF/`

`PRV Sizing Vapor.py` and `RD Sizing Vapor.py`: API 520 gas sizing of a PRV
(Kd 0.975) and of a standalone rupture disk (Kd 0.62, result is the minimum
net flow area) for one relieving condition in `USER_INPUTS`. Uses ideal-gas
k with Z from CoolProp. Status: OK.

### `Pressure Ladder/`

`Pressure Ladder Calculator.py`: Tk GUI (or `--cli [ladder.json]`) that
walks a feed line component by component (Darcy-Weisbach pipe, Crane K
fittings, tees/wyes, transitions, custom K / Cv / CdA) and reports P, dP,
velocity and Re at each step plus saturation margin. Pipe size is the tube
OD with a wall-thickness input. Gas Cv valves use the ISA-75.01 relation
with a choked-flow check; gas pipe and fitting losses are still
incompressible. `MonarchGroundPFS.json` is the saved ground N2O feed
(1/2 in x 0.035 in tube; TODO confirm the wall). Status: OK.

### `Nozzle Thermal Analysis/` (MATLAB)

`Nozzle_Flow.m` computes Bartz h, adiabatic wall temperature, wall heat
flux and total heat load along the conical nozzle, reading gas properties
from the CEA CSV in `Regen & Film Cooling/`. Helpers: `Bartz.m`,
`ReadCEAProperties.m`, `DiameterCurved.m`, `MachNumber.m`, `Gamma.m`,
`AreaRatio.m`, `T_awRatio.m` and the isentropic ratio functions.
`Heat_diffusion.m` runs a semi-infinite wall transient at the throat.
Status: check. MATLAB was not available when this was rewritten; the Python
twin `gtpl_prop/nozzle_heat.py` is tested. The default CEA properties are
equilibrium cp and Prandtl number; frozen values would lower h by about 60 %.

### `Regen & Film Cooling/`

Ansys Workbench / Fluent project for the regen-cooled 3D nozzle (final case
`FFF-15`), the CEA run used for chamber properties, and theoretical heat
flux CSVs. Note: the CEA run in `CEA OF7.1 PC40 LOXPW/` is **O2(L)/paraffin**
(the folder was renamed to say so; it used to be called `N2OPW`). It should be rerun with
N2O before its numbers are used for this engine.

### `mtv-sim/`

| File | What it does | Status |
|------|--------------|--------|
| `dynamic_pid.py` | Coupled feed system (tank, PFS, MTV valve, injector) and hybrid chamber time-march with feedforward plus PID throttle control; CEA Pc/O-F grid with caching. | needs CEA |
| `pid_tuning_runner.py` | Entry point: `python pid_tuning_runner.py Single` runs one burn, `Optimize` tunes Kp/Ki/Kd for thrust IAE. | needs CEA |
| `valve-sim/valve_sim.py` | Servo-driven V-port ball valve travel and thrust response; CSV log in `valve-sim/logs/`. Needs pandas and openpyxl. | OK |

### Other folders

`VISIO P&ID Versions/` holds P&ID drawings, `Design Literature/` reference
papers (see its `REFERENCES.md`).

## Conventions

- Pressures in the libraries are SI (Pa) unless a name says `_bar`; scripts
  keep the units they had.
- N2O is `"NitrousOxide"` in CoolProp.
- New shared code goes in `gtpl_prop/` with a test in `tests/`; scripts stay
  thin input blocks.
