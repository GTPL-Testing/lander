function h = Bartz(Dt, pc, cstar, mu0, cp0, Pr0, rc, areaRatio, mach, gamma, Tw, T0)
% Gas-side heat transfer coefficient h [W/(m^2*K)] from the Bartz (1957)
% correlation, SI units throughout:
%   Dt     throat diameter [m]          pc     chamber pressure [Pa]
%   cstar  characteristic velocity [m/s]
%   mu0, cp0, Pr0  chamber viscosity [Pa*s], cp [J/(kg*K)], Prandtl number
%   rc     throat radius of curvature [m]
%   areaRatio = A/At, mach, gamma, Tw (hot-wall temperature [K]) along the nozzle
%   T0     chamber stagnation temperature [K]
% h = 0.026/Dt^0.2 * (mu0^0.2*cp0/Pr0^0.6) * (pc/cstar)^0.8 * (Dt/rc)^0.1
%     * (At/A)^0.9 * sigma,  sigma from Bartz with omega = 0.6.
% Python twin: gtpl_prop/nozzle_heat.py, bartz_h.
base = 0.026 ./ Dt.^0.2 .* (mu0.^0.2 .* cp0 ./ Pr0.^0.6) .* (pc ./ cstar).^0.8 .* (Dt ./ rc).^0.1;
stag = 1 + (gamma - 1) ./ 2 .* mach.^2;
sigma = 1 ./ ((0.5 .* Tw ./ T0 .* stag + 0.5).^0.68 .* stag.^0.12);
h = base .* (1 ./ areaRatio).^0.9 .* sigma;
