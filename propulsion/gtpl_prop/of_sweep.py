"""O/F sweep driver and plot shared by the ``OF Properties`` scripts."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
from typing import Dict, Optional

import numpy as np

from . import cea


def run_of_sweep(
    script_dir: Path,
    *,
    oxidizer: str,
    fuel: str,
    ox_temp_k: Optional[float] = None,
    fuel_temp_k: float = 298.15,
    pc_bar: float = 40.0,
    pe_bar: float = 1.01325,
    of_values=np.arange(0.35, 10.01, 0.35),
) -> Dict[str, np.ndarray]:
    runner = cea.CEARunner.from_env(script_dir)
    results_dir = Path(script_dir) / "CEA_Results" / datetime.now().strftime("run_%Y-%m-%d_%H-%M-%S")
    print(f"Saving CEA files to: {results_dir}")
    return cea.sweep_of(
        runner, pc_bar, pe_bar, of_values, results_dir,
        oxidizer=oxidizer, ox_temp_k=ox_temp_k, fuel=fuel, fuel_temp_k=fuel_temp_k,
    )


def summarize(res: Dict[str, np.ndarray]) -> None:
    cstar = res["cstar"]
    if not np.any(np.isfinite(cstar)):
        print("\nNo valid C* points were computed.")
        return
    i = int(np.nanargmax(cstar))
    print("\nSummary")
    print(f"Peak C*      : {cstar[i]:.2f} m/s at O/F = {res['of'][i]:.2f}")
    print(f"Cf at peak   : {res['cf'][i]:.4f}")
    print(f"Isp at peak  : {res['isp_s'][i]:.2f} s")
    print(f"Ivac at peak : {res['ivac_s'][i]:.2f} s")
    print(f"Tc at peak   : {res['tc'][i]:.2f} K")
    print(f"gamma_c peak : {res['gamma_c'][i]:.4f}")
    print(f"MW_c peak    : {res['mw_c'][i]:.4f}")


def plot_of_sweep(res: Dict[str, np.ndarray], title: str) -> None:
    import matplotlib.pyplot as plt

    of = res["of"]
    fig, axs = plt.subplots(3, 2, figsize=(16, 9))
    fig.suptitle(title, fontsize=16)

    def twin_legend(ax, ax2):
        l1, n1 = ax.get_legend_handles_labels()
        l2, n2 = ax2.get_legend_handles_labels()
        ax.legend(l1 + l2, n1 + n2, loc="best")

    ax = axs[0, 0]
    ax.plot(of, res["cf"], linewidth=2)
    ax.set(title="Cf vs O/F", xlabel="O/F Ratio", ylabel="Exit Thrust Coefficient, Cf")
    ax.grid(True)

    ax = axs[0, 1]
    ax.plot(of, res["isp_s"], linewidth=2, label="Isp")
    ax.plot(of, res["ivac_s"], "--", linewidth=2, label="Ivac")
    ax.set(title="Specific Impulse vs O/F", xlabel="O/F Ratio", ylabel="Specific Impulse (s)")
    ax.legend()
    ax.grid(True)

    ax = axs[1, 0]
    ax.plot(of, res["cstar"], linewidth=2)
    ax.set(title="C* vs O/F", xlabel="O/F Ratio", ylabel="Characteristic Velocity, C* (m/s)")
    ax.grid(True)

    ax = axs[1, 1]
    ax.plot(of, res["tc"], linewidth=2, label="Tc")
    ax.plot(of, res["te"], linewidth=2, label="Te")
    ax.set(title="Temperature vs O/F", xlabel="O/F Ratio", ylabel="Temperature (K)")
    ax.legend()
    ax.grid(True)

    ax = axs[2, 0]
    ax.plot(of, res["gamma_c"], linewidth=2, label="Gamma chamber")
    ax.plot(of, res["gamma_e"], linewidth=2, label="Gamma exit")
    ax.set(title="Gamma and Molecular Weight vs O/F", xlabel="O/F Ratio", ylabel="Gamma")
    ax.grid(True)
    ax2 = ax.twinx()
    ax2.plot(of, res["mw_c"], ":", linewidth=2, label="MW chamber")
    ax2.plot(of, res["mw_e"], "--", linewidth=2, label="MW exit")
    ax2.set_ylabel("Molecular Weight (g/mol)")
    twin_legend(ax, ax2)

    ax = axs[2, 1]
    ax.plot(of, res["mach_e"], linewidth=2, label="Mach exit")
    ax.set(title="Exit Mach and Sonic Velocity vs O/F", xlabel="O/F Ratio", ylabel="Exit Mach Number")
    ax.grid(True)
    ax2 = ax.twinx()
    ax2.plot(of, res["sonic_e"], "--", linewidth=2, label="Sonic velocity exit")
    ax2.set_ylabel("Exit Sonic Velocity (m/s)")
    twin_legend(ax, ax2)

    plt.tight_layout()
    plt.show()
