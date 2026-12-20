"""Injector discharge coefficient from a measured flow test.

Cd = mdot / (A * G). G is the SPI mass flux sqrt(2 rho dP) by default. If the
absolute injector inlet pressure is given, Cd is also reported against the
HEM and Dyer two-phase mass fluxes, which is the fairer comparison for
saturated N2O. Flow models live in gtpl_prop/injector.py.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from CoolProp.CoolProp import PropsSI  # noqa: E402

from gtpl_prop import injector  # noqa: E402

# Inputs
m_dot = 0.42                    # oxidizer mass flow rate [kg/s]
delta_p_bar = 3.2               # pressure drop across injector [bar]
flow_area = 8.43859931e-05      # total injector flow area [m^2]
T_C = 24.0                      # nitrous temperature [C]
inlet_pressure_bar_abs = None   # absolute injector inlet pressure [bar]; None skips HEM/Dyer


def get_saturated_nitrous_density(T_C):
    """Saturated liquid nitrous density [kg/m^3] at T_C."""
    return PropsSI("D", "T", T_C + 273.15, "Q", 0, "NitrousOxide")


def calculate_cd(m_dot, delta_p, flow_area, rho):
    """Cd from m_dot = Cd * A * sqrt(2 * rho * delta_p)."""
    return injector.spi_cd(m_dot, flow_area, rho, delta_p)


def main():
    print("Injector Cd Calculator")
    delta_p = delta_p_bar * 1e5
    rho = get_saturated_nitrous_density(T_C)
    cd = calculate_cd(m_dot, delta_p, flow_area, rho)

    print("\nResults:")
    print(f"Mass flow rate               : {m_dot:.6f} kg/s")
    print(f"Pressure drop                : {delta_p:.3f} Pa ({delta_p_bar:.3f} bar)")
    print(f"Nitrous temperature          : {T_C:.3f} C")
    print(f"Saturated liquid density     : {rho:.3f} kg/m^3")
    print(f"Total injector flow area     : {flow_area:.9e} m^2")
    print(f"Calculated discharge coeff.  : {cd:.6f}  (SPI)")

    if inlet_pressure_bar_abs is not None:
        p1 = inlet_pressure_bar_abs * 1e5
        p2 = p1 - delta_p
        t_k = T_C + 273.15
        for model in ("hem", "dyer"):
            g = injector.mass_flux(model, p1, t_k, p2)
            print(f"Calculated discharge coeff.  : {m_dot / (flow_area * g):.6f}  ({model.upper()})")


if __name__ == "__main__":
    main()
