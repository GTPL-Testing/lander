"""Hybrid rocket engine (N2O / paraffin) sizing with a CEA performance table.

This is the shared core of the three former scripts

* ``HRE Design Code Optimal Isp.py``   -> mode ``"optimal_isp"`` (base logic)
* ``HRE Design Code Fixed OF.py``      -> mode ``"fixed_of"``
* ``Engine Design Code Fixed Configuration.py`` -> mode ``"fixed_config"``

Model
-----
Port regression r = a * Gox^n with a circular single port, integrated in
closed form for constant oxidizer flow. Fuel flow, O/F(t), and then c*(O/F),
Cf(O/F), Isp(O/F) from a CEA O/F sweep at the nominal chamber pressure, with
efficiency factors eta_c* and eta_Cf. Thrust(t) = mdot_total * c* * Cf.

Modes
-----
optimal_isp   target average O/F = O/F of peak ideal CEA Isp; solve L and mdot_ox
              so average thrust and average O/F hit their targets.
fixed_of      same solve with a user target average O/F.
fixed_config  evaluate a given L and mdot_ox; throat either given or sized so
              the average Pc equals the nominal Pc.

The CEA table is supplied by a callable ``profile_fn(of_min, of_max)`` so
tests and offline runs can substitute a stored table for the executable.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from . import cea

ProfileFn = Callable[[float, float], Dict[str, np.ndarray]]

PROFILE_KEYS = ("of", "cf", "isp_s", "ivac_s", "cstar", "tc")


@dataclass
class HybridInputs:
    # Targets
    target_avg_thrust_n: float = 1000.0
    target_avg_of: Optional[float] = None       # fixed_of mode; optimal_isp computes it
    of_optimization_property: str = "isp_s"     # "isp_s" (ambient) or "ivac_s" (vacuum)

    # Fixed configuration (fixed_config mode)
    grain_length_m: float = 0.30
    m_dot_ox_kg_s: float = 0.45
    throat_diameter_mm: Optional[float] = None  # None: size throat so mean Pc = p_cham

    # Grain and ballistics
    port_diameter_initial_m: float = 0.05
    regression_a: float = 0.0000722             # r = a * Gox^n, SI (m/s, kg/m^2/s)
    regression_n: float = 0.67
    fuel_density_kg_m3: float = 900.0
    burn_time_s: float = 40.0
    n_time_points: int = 1000

    # Chamber and nozzle
    p_cham_pa: float = 40e5
    pe_bar: float = 1.01325
    expansion_ratio: float = 5.4830
    divergent_half_angle_deg: float = 15.0
    eta_cstar: float = 0.90
    eta_cf: float = 0.90

    # Oxidizer
    n2o_temperature_c: float = 20.0
    cea_oxidizer: str = "N2O(L)"                 # "N2O(G)" reproduces the old gas-at-298 K deck

    # Solver limits
    L_min_m: float = 0.1
    L_max_m: float = 0.8
    m_dot_ox_min: float = 0.2
    m_dot_ox_max: float = 0.8
    of_min_allowed: float = 0.2
    of_max_allowed: float = 16.0
    m_dot_f_min: float = 1e-8
    tolerance: float = 0.001
    max_iterations: int = 9000

    # CEA sweep
    cea_of_min: float = 0.30
    cea_of_max: float = 20.0
    cea_of_step: float = 0.20

    @property
    def time_s(self) -> np.ndarray:
        return np.linspace(0.0, self.burn_time_s, self.n_time_points)

    @property
    def pc_bar(self) -> float:
        return self.p_cham_pa / 1e5


# ---------------------------------------------------------------------------
# CEA profile
# ---------------------------------------------------------------------------

def clean_profile(raw: Dict[str, np.ndarray]) -> Dict[str, np.ndarray]:
    prof = {k: np.asarray(raw[k], dtype=float) for k in PROFILE_KEYS}
    valid = np.ones_like(prof["of"], dtype=bool)
    for k in ("of", "cf", "isp_s", "cstar", "tc"):
        valid &= np.isfinite(prof[k])
    prof = {k: v[valid] for k, v in prof.items()}
    if len(prof["of"]) < 4:
        raise RuntimeError("CEA sweep did not produce enough valid points to build interpolation profiles.")
    return prof


def cea_profile_fn(inp: HybridInputs, script_dir: Path, log=print) -> ProfileFn:
    """Profile callable backed by the CEA executable (see gtpl_prop.cea.CEARunner.from_env)."""
    runner = cea.CEARunner.from_env(script_dir)
    ox_temp_k = inp.n2o_temperature_c + 273.15 if inp.cea_oxidizer.upper() == "N2O(L)" else None

    def fn(of_min: float, of_max: float) -> Dict[str, np.ndarray]:
        results_dir = Path(script_dir) / "CEA_Results" / datetime.now().strftime("cea_profile_%Y-%m-%d_%H-%M-%S")
        if log:
            log(f"Generating CEA profile in: {results_dir}")
        of_values = np.arange(of_min, of_max + 0.5 * inp.cea_of_step, inp.cea_of_step)
        raw = cea.sweep_of(
            runner, inp.pc_bar, inp.pe_bar, of_values, results_dir,
            oxidizer=inp.cea_oxidizer, ox_temp_k=ox_temp_k, log=log,
        )
        return clean_profile(raw)

    return fn


def ensure_cea_range(profile, needed_of, profile_fn: Optional[ProfileFn], log=print):
    cur_min, cur_max = float(np.min(profile["of"])), float(np.max(profile["of"]))
    need_min, need_max = float(np.min(needed_of)), float(np.max(needed_of))
    if (need_min >= cur_min and need_max <= cur_max) or profile_fn is None:
        return profile, False
    new_min = min(cur_min, max(0.2, 0.9 * need_min))
    new_max = max(cur_max, 1.1 * need_max)
    if log:
        log(f"Expanding CEA O/F range from [{cur_min:.3f}, {cur_max:.3f}] to [{new_min:.3f}, {new_max:.3f}]")
    return profile_fn(new_min, new_max), True


def find_optimal_of(profile, metric_key: str, of_min: float, of_max: float) -> Tuple[float, float]:
    """O/F that maximises a CEA metric, refined with a 3-point parabola."""
    if metric_key not in profile:
        raise KeyError(f"CEA profile does not contain metric '{metric_key}'.")
    of_values = np.asarray(profile["of"], dtype=float)
    metric = np.asarray(profile[metric_key], dtype=float)
    valid = np.isfinite(of_values) & np.isfinite(metric) & (of_values >= of_min) & (of_values <= of_max)
    if not np.any(valid):
        raise RuntimeError(f"No valid CEA points were available to optimize {metric_key}.")
    idx = np.flatnonzero(valid)
    best = int(idx[np.argmax(metric[valid])])
    opt_of, opt_val = float(of_values[best]), float(metric[best])
    if 0 < best < len(of_values) - 1:
        loc = np.array([best - 1, best, best + 1])
        if np.all(valid[loc]):
            a2, b2, c2 = np.polyfit(of_values[loc], metric[loc], 2)
            if a2 < 0:
                peak = -b2 / (2.0 * a2)
                if of_values[loc[0]] <= peak <= of_values[loc[-1]]:
                    opt_of, opt_val = float(peak), float(a2 * peak * peak + b2 * peak + c2)
    return opt_of, opt_val


# ---------------------------------------------------------------------------
# Ballistics and performance
# ---------------------------------------------------------------------------

def port_history(m_dot_ox: float, inp: HybridInputs):
    """Closed-form port diameter, Gox and regression rate for constant mdot_ox."""
    a, n, d0, t = inp.regression_a, inp.regression_n, inp.port_diameter_initial_m, inp.time_s
    dp = (d0 ** (2 * n + 1) + ((2 * n + 1) * 2 ** (2 * n + 1) * a * m_dot_ox ** n * t) / np.pi ** n) ** (
        1.0 / (2 * n + 1)
    )
    gox = 4.0 * m_dot_ox / (np.pi * dp * dp)
    rdot = a * gox ** n
    return dp, gox, rdot


def evaluate_design(L: float, m_dot_ox: float, profile, inp: HybridInputs,
                    profile_fn: Optional[ProfileFn] = None, apply_efficiency: bool = True, log=print) -> Dict:
    """Burn history for one (L, mdot_ox). Returns {"valid": False, "reason": ...} on failure."""
    L, m_dot_ox = float(L), float(m_dot_ox)
    if not (np.isfinite(L) and np.isfinite(m_dot_ox)):
        return {"valid": False, "reason": "Fuel grain length and oxidizer flow must be finite numbers."}
    if not inp.L_min_m <= L <= inp.L_max_m:
        return {"valid": False, "reason": f"Fuel grain length is outside the allowed range: L = {L:.6f} m"}
    if not inp.m_dot_ox_min <= m_dot_ox <= inp.m_dot_ox_max:
        return {"valid": False, "reason": f"Oxidizer mass flow is outside the allowed range: m_dot_o = {m_dot_ox:.6f} kg/s"}

    dp, gox, rdot = port_history(m_dot_ox, inp)
    m_dot_f = inp.fuel_density_kg_m3 * np.pi * dp * L * rdot
    if not np.all(np.isfinite(m_dot_f)):
        return {"valid": False, "reason": "Non-finite fuel mass flow encountered."}
    if np.min(m_dot_f) <= 0 or np.mean(m_dot_f) < inp.m_dot_f_min:
        return {"valid": False, "reason": "Fuel mass flow collapsed or became non-positive."}

    of = m_dot_ox / m_dot_f
    if np.min(of) < inp.of_min_allowed or np.max(of) > inp.of_max_allowed:
        return {"valid": False,
                "reason": f"Nonphysical O/F encountered: min = {np.min(of):.3f}, max = {np.max(of):.3f}"}

    profile, expanded = ensure_cea_range(profile, of, profile_fn, log=log)
    cof = profile["of"]
    if np.min(of) < np.min(cof) or np.max(of) > np.max(cof):
        return {"valid": False,
                "reason": (f"O/F outside CEA interpolation range: burn range = [{np.min(of):.3f}, {np.max(of):.3f}], "
                           f"CEA range = [{np.min(cof):.3f}, {np.max(cof):.3f}]")}

    ideal = {k: np.interp(of, cof, profile[k]) for k in ("cstar", "cf", "isp_s", "ivac_s", "tc")}
    if not (np.all(np.isfinite(ideal["cstar"])) and np.all(np.isfinite(ideal["cf"]))):
        return {"valid": False, "reason": "Interpolated CEA properties became non-finite."}

    ec, ef = (inp.eta_cstar, inp.eta_cf) if apply_efficiency else (1.0, 1.0)
    cstar = ideal["cstar"] * ec
    cf = ideal["cf"] * ef
    isp = ideal["isp_s"] * ec * ef
    ivac = ideal["ivac_s"] * ec * ef
    thrust = (m_dot_ox + m_dot_f) * cstar * cf
    if not np.all(np.isfinite(thrust)):
        return {"valid": False, "reason": "Non-finite thrust encountered."}

    return {
        "valid": True, "reason": "OK", "cea_profile": profile, "expanded_cea": expanded,
        "L": L, "m_dot_o": m_dot_ox, "Dp_t": dp, "Gox": gox, "r_dot_t": rdot, "r_dot_t_mm": rdot * 1000.0,
        "m_dot_f": m_dot_f, "of_ratio": of,
        "cstar_profile": cstar, "cf_profile": cf, "isp_profile": isp, "ivac_profile": ivac,
        "cstar_ideal_profile": ideal["cstar"], "cf_ideal_profile": ideal["cf"],
        "isp_ideal_profile": ideal["isp_s"], "ivac_ideal_profile": ideal["ivac_s"],
        "tc_profile": ideal["tc"], "thrust": thrust,
        "avg_thrust": float(np.mean(thrust)), "avg_of_ratio": float(np.mean(of)),
    }


def length_for_target_avg_of(m_dot_ox: float, target_of: float, inp: HybridInputs) -> float:
    """Grain length giving mean O/F = target for fixed mdot_ox (closed form)."""
    dp, _, rdot = port_history(m_dot_ox, inp)
    per_m = inp.fuel_density_kg_m3 * np.pi * dp * rdot
    if not np.all(np.isfinite(per_m)) or np.min(per_m) <= 0:
        return float("nan")
    return float(m_dot_ox * np.mean(1.0 / per_m) / target_of)


def solve_for_targets(target_of: float, profile, inp: HybridInputs,
                      profile_fn: Optional[ProfileFn] = None, log=print):
    """Bisection on mdot_ox with L from the closed-form mean O/F relation."""

    def at(mdot):
        L = length_for_target_avg_of(mdot, target_of, inp)
        if not np.isfinite(L):
            return {"valid": False, "reason": "Could not compute a finite length for target average O/F."}
        if not inp.L_min_m <= L <= inp.L_max_m:
            return {"valid": False, "reason": f"Length required for target average O/F is out of bounds: L = {L:.6f} m"}
        return evaluate_design(L, mdot, profile, inp, profile_fn, log=log)

    lo, hi = inp.m_dot_ox_min, inp.m_dot_ox_max
    lo_eval = at(lo)
    if lo_eval["valid"]:
        profile = lo_eval["cea_profile"]
    hi_eval = at(hi)
    if hi_eval["valid"]:
        profile = hi_eval["cea_profile"]
    if not lo_eval["valid"] or not hi_eval["valid"]:
        raise RuntimeError(
            f"Could not bracket a valid design inside current limits. low end: {lo_eval['reason']} | "
            f"high end: {hi_eval['reason']}"
        )

    target_f = inp.target_avg_thrust_n
    lo_err = lo_eval["avg_thrust"] - target_f
    hi_err = hi_eval["avg_thrust"] - target_f
    if lo_err == 0:
        return lo_eval, profile, True, [lo_eval]
    if hi_err == 0:
        return hi_eval, profile, True, [hi_eval]
    if lo_err * hi_err > 0:
        best = min((lo_eval, hi_eval), key=lambda e: abs(e["avg_thrust"] - target_f))
        raise RuntimeError(
            "Target thrust is not bracketed inside current m_dot_o bounds. "
            f"At {lo:.3f} kg/s: {lo_eval['avg_thrust']:.2f} N; at {hi:.3f} kg/s: {hi_eval['avg_thrust']:.2f} N. "
            f"Closest valid point is {best['avg_thrust']:.2f} N at m_dot_o={best['m_dot_o']:.6f} kg/s, L={best['L']:.6f} m."
        )

    history: List[Dict] = []
    best_eval, converged = None, False
    for i in range(1, inp.max_iterations + 1):
        mid = 0.5 * (lo + hi)
        mid_eval = at(mid)
        if not mid_eval["valid"]:
            raise RuntimeError(f"Solver entered an invalid design at iteration {i}: {mid_eval['reason']}")
        profile = mid_eval["cea_profile"]
        history.append(mid_eval)
        best_eval = mid_eval
        err = mid_eval["avg_thrust"] - target_f
        if abs(err) < inp.tolerance and abs(mid_eval["avg_of_ratio"] - target_of) < inp.tolerance:
            converged = True
            break
        if lo_err * err <= 0:
            hi, hi_err = mid, err
        else:
            lo, lo_err = mid, err
    return best_eval, profile, converged, history


def nozzle_geometry(final: Dict, inp: HybridInputs, size_throat_for: str) -> Dict:
    """Throat/exit geometry and Pc(t).

    size_throat_for:
      "thrust"     At = F_target / (Pc * mean Cf)       (solver modes)
      "average_pc" At = mean(mdot * c*) / Pc            (fixed_config without a throat)
      "given"      At from inp.throat_diameter_mm
    """
    m_dot_total = final["m_dot_o"] + final["m_dot_f"]
    if size_throat_for == "thrust":
        at = inp.target_avg_thrust_n / (inp.p_cham_pa * float(np.mean(final["cf_profile"])))
        source = "sized for target thrust at nominal Pc"
    elif size_throat_for == "average_pc":
        at = float(np.mean(m_dot_total * final["cstar_profile"]) / inp.p_cham_pa)
        source = "auto-sized from average Pc"
    else:
        at = np.pi * (inp.throat_diameter_mm / 2000.0) ** 2
        source = "user input"
    ae = inp.expansion_ratio * at
    dt, de = 2.0 * np.sqrt(at / np.pi), 2.0 * np.sqrt(ae / np.pi)
    return {
        "at": at, "ae": ae, "dt_mm": dt * 1000.0, "de_mm": de * 1000.0, "throat_source": source,
        "nozzle_length": (de - dt) / (2.0 * np.tan(np.deg2rad(inp.divergent_half_angle_deg))),
        "pc_profile_bar": final["thrust"] / (final["cf_profile"] * at) / 1e5,
        "m_dot_total": m_dot_total,
    }


def sanity_checks(profile, inp: HybridInputs, profile_fn=None, log=print):
    log("\nSanity checks")
    for mdot in (inp.m_dot_ox_min, 0.40, inp.m_dot_ox_max):
        for L in (0.10, 0.30, 0.60):
            chk = evaluate_design(L, mdot, profile, inp, profile_fn, log=log)
            if chk["valid"]:
                log(f"m_dot_o={chk['m_dot_o']:.4f} kg/s, L={chk['L']:.4f} m -> avg thrust={chk['avg_thrust']:.2f} N, "
                    f"avg O/F={chk['avg_of_ratio']:.4f}, O/F range=[{np.min(chk['of_ratio']):.3f}, {np.max(chk['of_ratio']):.3f}]")
                profile = chk["cea_profile"]
            else:
                log(f"m_dot_o={mdot:.4f} kg/s, L={L:.4f} m -> INVALID: {chk['reason']}")
    return profile


@dataclass
class DesignResult:
    mode: str
    inputs: HybridInputs
    final: Dict
    nozzle: Dict
    profile: Dict
    converged: bool = True
    history: List[Dict] = field(default_factory=list)
    target_of: Optional[float] = None
    optimal_metric: Optional[float] = None


def run(mode: str, inp: HybridInputs, profile_fn: ProfileFn, log=print) -> DesignResult:
    """Run one design mode end to end (no plotting)."""
    if mode not in ("optimal_isp", "fixed_of", "fixed_config"):
        raise ValueError("mode must be 'optimal_isp', 'fixed_of' or 'fixed_config'.")

    profile = profile_fn(inp.cea_of_min, inp.cea_of_max)
    log("\nCEA profile successfully generated.")
    log(f"CEA O/F range: {profile['of'].min():.3f} to {profile['of'].max():.3f}")

    if mode == "fixed_config":
        log("\nEvaluating fixed engine configuration")
        log(f"Fuel grain length input: {inp.grain_length_m:.6f} m")
        log(f"Oxidizer mass flow input: {inp.m_dot_ox_kg_s:.6f} kg/s")
        final = evaluate_design(inp.grain_length_m, inp.m_dot_ox_kg_s, profile, inp, profile_fn, log=log)
        if not final["valid"]:
            raise RuntimeError(f"Fixed configuration is invalid: {final['reason']}")
        noz = nozzle_geometry(final, inp, "average_pc" if inp.throat_diameter_mm is None else "given")
        return DesignResult(mode, inp, final, noz, final["cea_profile"])

    metric = None
    if mode == "optimal_isp":
        target_of, metric = find_optimal_of(profile, inp.of_optimization_property,
                                            inp.of_min_allowed, inp.of_max_allowed)
        label = "ambient Isp" if inp.of_optimization_property == "isp_s" else "vacuum Isp"
        log(f"Optimal CEA O/F for max {label}: {target_of:.4f}")
        log(f"Peak ideal CEA {label} at optimal O/F: {metric:.3f} s")
    else:
        if inp.target_avg_of is None:
            raise ValueError("fixed_of mode needs inp.target_avg_of.")
        target_of = inp.target_avg_of

    profile = sanity_checks(profile, inp, profile_fn, log=log)
    log("\nSolving design for target average thrust and O/F")
    final, profile, converged, history = solve_for_targets(target_of, profile, inp, profile_fn, log=log)
    if converged:
        log(f"Target values achieved after {len(history)} iterations.")
    else:
        log(f"Stopped after {len(history)} iterations with thrust error "
            f"{final['avg_thrust'] - inp.target_avg_thrust_n:.6f} N.")
    noz = nozzle_geometry(final, inp, "thrust")
    return DesignResult(mode, inp, final, noz, profile, converged, history, target_of, metric)


# ---------------------------------------------------------------------------
# Reporting
# ---------------------------------------------------------------------------

def n2o_saturation(inp: HybridInputs) -> Tuple[float, float]:
    from CoolProp.CoolProp import PropsSI
    t_k = inp.n2o_temperature_c + 273.15
    return PropsSI("D", "T", t_k, "Q", 0, "NitrousOxide"), PropsSI("P", "T", t_k, "Q", 0, "NitrousOxide")


def print_summary(res: DesignResult, log=print) -> None:
    f, z, inp = res.final, res.nozzle, res.inputs
    t = inp.time_s
    fuel_burned = np.trapezoid(f["m_dot_f"], t)
    ox_burned = f["m_dot_o"] * (t[-1] - t[0])
    rho_ox, p_sat = n2o_saturation(inp)
    pc = z["pc_profile_bar"]

    log("\nFinal Results:")
    log(f"Mode: {res.mode}")
    if res.mode != "fixed_config":
        log(f"Converged: {res.converged}")
        log(f"Target Average O/F Ratio: {res.target_of:.4f}")
    if res.optimal_metric is not None:
        log(f"Ideal CEA Isp at Optimal O/F: {res.optimal_metric:.3f} s")
    log(f"Average Thrust: {f['avg_thrust']:.2f} N")
    log(f"Average O/F Ratio: {f['avg_of_ratio']:.4f}")
    log(f"Fuel Grain Length: {f['L']:.6f} m")
    log(f"Oxidizer Mass Flow Rate: {f['m_dot_o']:.6f} kg/s")
    log(f"Nitrous Saturated Liquid Density at {inp.n2o_temperature_c:.2f} C: {rho_ox:.3f} kg/m^3")
    log(f"Nitrous Saturation Pressure at {inp.n2o_temperature_c:.2f} C: {p_sat / 1e5:.3f} bar")
    log(f"CEA oxidizer: {inp.cea_oxidizer}")
    log(f"Nominal CEA Chamber Pressure: {inp.pc_bar:.3f} bar")
    log(f"Throat Area Source: {z['throat_source']}")
    log(f"Initial / Final / Average Chamber Pressure: {pc[0]:.3f} / {pc[-1]:.3f} / {np.mean(pc):.3f} bar")
    log(f"Initial Port Diameter: {inp.port_diameter_initial_m:.6f} m")
    log(f"Final Port Diameter at burn end: {f['Dp_t'][-1]:.6f} m")
    log(f"Fuel Mass Flow initial / final / average: {f['m_dot_f'][0]:.6f} / {f['m_dot_f'][-1]:.6f} / "
        f"{np.mean(f['m_dot_f']):.6f} kg/s")
    log(f"O/F initial / final: {f['of_ratio'][0]:.4f} / {f['of_ratio'][-1]:.4f}")
    log(f"Thrust initial / final / peak / min: {f['thrust'][0]:.2f} / {f['thrust'][-1]:.2f} / "
        f"{np.max(f['thrust']):.2f} / {np.min(f['thrust']):.2f} N")
    log(f"Average C* effective / ideal: {np.mean(f['cstar_profile']):.3f} / {np.mean(f['cstar_ideal_profile']):.3f} m/s")
    log(f"Average Cf effective / ideal: {np.mean(f['cf_profile']):.5f} / {np.mean(f['cf_ideal_profile']):.5f}")
    log(f"Average Isp effective / ideal: {np.mean(f['isp_profile']):.3f} / {np.mean(f['isp_ideal_profile']):.3f} s")
    log(f"Average Ivac effective / ideal: {np.mean(f['ivac_profile']):.3f} / {np.mean(f['ivac_ideal_profile']):.3f} s")
    log(f"Average Chamber Temperature: {np.mean(f['tc_profile']):.2f} K")
    log(f"Total Fuel / Oxidizer / Propellant Burned: {fuel_burned:.4f} / {ox_burned:.4f} / "
        f"{fuel_burned + ox_burned:.4f} kg")
    log(f"Total Impulse: {np.trapezoid(f['thrust'], t):.2f} N*s")
    log(f"Throat Area: {z['at']:.6e} m^2")
    log(f"Exit Area: {z['ae']:.6e} m^2")
    log(f"Throat Diameter: {z['dt_mm']:.4f} mm")
    log(f"Exit Diameter: {z['de_mm']:.4f} mm")
    log(f"Length between throat and exit: {z['nozzle_length']:.6f} m")
    log(f"Final CEA O/F interpolation range: {np.min(res.profile['of']):.3f} to {np.max(res.profile['of']):.3f}")


def plot_result(res: DesignResult) -> None:
    import matplotlib.pyplot as plt

    f, z, inp = res.final, res.nozzle, res.inputs
    t = inp.time_s
    fig, axes = plt.subplots(3, 3, figsize=(16, 11), constrained_layout=True)
    fig.suptitle("Engine Burn Summary", fontsize=16, fontweight="bold")

    def finish(ax, title, xlabel, ylabel, legend=False):
        ax.set_title(title)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        if legend:
            ax.legend(loc="best")

    ax = axes[0, 0]
    ax.plot(t, f["thrust"], color="tab:blue", linewidth=1.8)
    if res.mode != "fixed_config":
        ax.axhline(inp.target_avg_thrust_n, color="tab:red", linestyle="--", linewidth=1.2, label="Target avg")
    ax.axhline(f["avg_thrust"], color="0.35", linestyle=":", linewidth=1.2, label="Actual avg")
    finish(ax, "Thrust", "Time (s)", "Thrust (N)", True)

    ax = axes[0, 1]
    ax.plot(t, z["pc_profile_bar"], color="tab:red", linewidth=1.8)
    finish(ax, "Chamber Pressure", "Time (s)", "Pc (bar)")

    ax = axes[0, 2]
    ax.plot(t, f["m_dot_f"], color="tab:brown", linewidth=1.8, label="Fuel")
    ax.axhline(f["m_dot_o"], color="tab:cyan", linestyle="--", linewidth=1.5, label="Oxidizer")
    ax.plot(t, z["m_dot_total"], color="tab:gray", linewidth=1.6, label="Total")
    finish(ax, "Mass Flow Rates", "Time (s)", "Mass flow (kg/s)", True)

    ax = axes[1, 0]
    ax.plot(t, f["of_ratio"], color="tab:orange", linewidth=1.8)
    if res.target_of is not None:
        ax.axhline(res.target_of, color="tab:red", linestyle="--", linewidth=1.2, label="Target avg")
    ax.axhline(f["avg_of_ratio"], color="0.35", linestyle=":", linewidth=1.2, label="Actual avg")
    finish(ax, "O/F Ratio", "Time (s)", "O/F", True)

    ax = axes[1, 1]
    ax.plot(t, f["Dp_t"] * 1000.0, color="tab:green", linewidth=1.8)
    finish(ax, "Port Diameter", "Time (s)", "Port diameter (mm)")

    ax = axes[1, 2]
    l1, = ax.plot(t, f["Gox"], color="tab:purple", linewidth=1.8)
    finish(ax, "Internal Ballistics", "Time (s)", "Gox (kg/m^2/s)")
    ax2 = ax.twinx()
    l2, = ax2.plot(t, f["r_dot_t_mm"], color="tab:pink", linewidth=1.8)
    ax2.set_ylabel("Regression rate (mm/s)")
    ax.legend([l1, l2], ["Gox", "Regression"], loc="best")

    ax = axes[2, 0]
    l1, = ax.plot(t, f["cstar_profile"], color="tab:blue", linewidth=1.8)
    l2, = ax.plot(t, f["cstar_ideal_profile"], color="tab:blue", linestyle="--", linewidth=1.4)
    finish(ax, "Characteristic Velocity and Cf", "Time (s)", "C* (m/s)")
    ax2 = ax.twinx()
    l3, = ax2.plot(t, f["cf_profile"], color="tab:green", linewidth=1.6)
    ax2.set_ylabel("Cf")
    ax.legend([l1, l2, l3], ["C* effective", "C* ideal", "Cf effective"], loc="best")

    ax = axes[2, 1]
    ax.plot(t, f["isp_profile"], color="tab:blue", linewidth=1.8, label="Isp effective")
    ax.plot(t, f["isp_ideal_profile"], color="tab:blue", linestyle="--", linewidth=1.4, label="Isp ideal")
    ax.plot(t, f["ivac_profile"], color="tab:cyan", linewidth=1.6, label="Ivac effective")
    ax.plot(t, f["ivac_ideal_profile"], color="tab:cyan", linestyle="--", linewidth=1.3, label="Ivac ideal")
    finish(ax, "Specific Impulse", "Time (s)", "Specific impulse (s)", True)

    ax = axes[2, 2]
    ax.plot(t, f["tc_profile"], color="tab:red", linewidth=1.8)
    finish(ax, "Chamber Temperature", "Time (s)", "Tc (K)")

    if res.history:
        it = np.arange(1, len(res.history) + 1)
        fig2, (a0, a1) = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
        fig2.suptitle("Solver Convergence", fontsize=14, fontweight="bold")
        a0.plot(it, [h["avg_thrust"] for h in res.history], color="tab:blue", linewidth=1.8)
        a0.axhline(inp.target_avg_thrust_n, color="tab:red", linestyle="--", linewidth=1.2, label="Target")
        finish(a0, "Average Thrust", "Iteration", "Average thrust (N)", True)
        l1, = a1.plot(it, [h["L"] for h in res.history], color="tab:green", linewidth=1.8)
        finish(a1, "Solved Variables", "Iteration", "Fuel grain length (m)")
        a2 = a1.twinx()
        l2, = a2.plot(it, [h["m_dot_o"] for h in res.history], color="tab:purple", linewidth=1.8)
        a2.set_ylabel("Oxidizer flow (kg/s)")
        a1.legend([l1, l2], ["L", "m_dot_o"], loc="best")

    plt.show()


def main(mode: str, inp: HybridInputs, script_dir: Path, plot: bool = True) -> DesignResult:
    res = run(mode, inp, cea_profile_fn(inp, script_dir))
    print_summary(res)
    if plot:
        plot_result(res)
    return res


__all__ = [
    "HybridInputs", "DesignResult", "run", "main", "evaluate_design", "solve_for_targets",
    "find_optimal_of", "length_for_target_avg_of", "nozzle_geometry", "port_history",
    "cea_profile_fn", "clean_profile", "print_summary", "plot_result",
]
