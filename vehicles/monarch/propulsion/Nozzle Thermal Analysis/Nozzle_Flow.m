function [h, T_aw, i, q, totalHeat] = Nozzle_Flow(params)
% Gas-side heat transfer along the nozzle.
%   [h, T_aw, i, q, totalHeat] = Nozzle_Flow()        default nozzle and CEA run
%   [...] = Nozzle_Flow(params)                       override any field of the
%                                                     defaults below (struct)
% Outputs: h heat transfer coefficient [W/(m^2*K)] (Bartz), T_aw adiabatic
% wall temperature [K], i index of the throat in params.position, q wall heat
% flux [W/m^2] through the wall model, totalHeat integrated heat load [W].
%
% Gas properties (Tc, gamma, cp, viscosity, Prandtl, c*) are read from the
% CEA chamber-properties CSV, not typed in. gamma varies linearly from the
% chamber to the exit value. Wall model: hot-wall temperature Tw solves
% q = h*(T_aw - Tw) = (Tw - wallBackTemperature)*k/t, which Bartz's sigma
% factor needs. Replaces the old Nozzle_Flow.m / Nozzle_Flow_Heatflux.m
% pair, which used Dittus-Boelter with air viscosity and Prandtl number and
% hand-typed gas properties (Tc 2746 K, gamma 1.207).
% Python twin with tests: gtpl_prop/nozzle_heat.py. Keep the two in sync.

p = defaultParams();
if nargin >= 1
    names = fieldnames(params);
    for k = 1:numel(names)
        p.(names{k}) = params.(names{k});
    end
end
if isempty(p.gas)
    p.gas = ReadCEAProperties(p.ceaCsv);
end
gas = p.gas;
position = p.position;

diameter = DiameterCurved(p.convergingAngle, p.divergingAngle, p.curveRadius, p.machPosition, p.machDiameter, position);
areaRatio = AreaRatio(diameter, p.machDiameter);
gamma = Gamma([[position(1); position(end)], [gas.gammaChamber; gas.gammaExit]], position);
supersonic = position > p.machPosition;
machNumber = MachNumber(areaRatio, supersonic, gamma, p.fzeroMargin);
T_aw = T_awRatio(gas.Pr, gamma, machNumber) .* gas.T0;

Dt = p.machDiameter / 1000; % m
if p.curveRadius > 0
    rc = p.curveRadius / 1000;
else
    rc = Dt / 2; % sharp-cornered throat: use the throat radius in (Dt/rc)^0.1
end

Tw = 0.5 * (gas.T0 + p.wallBackTemperature) * ones(size(position));
for iter = 1:30
    h = Bartz(Dt, gas.pc, gas.cstar, gas.mu, gas.cp, gas.Pr, rc, areaRatio, machNumber, gamma, Tw, gas.T0);
    q = (T_aw - p.wallBackTemperature) ./ (1 ./ h + p.wallThickness / p.wallConductivity);
    TwNew = T_aw - q ./ h;
    converged = max(abs(TwNew - Tw)) < 0.01;
    Tw = TwNew;
    if converged
        break
    end
end
i = find(position == p.machPosition);

diameter_m = diameter ./ 1000;
sideLength = sqrt(diff(diameter_m / 2).^2 + diff(position / 1000).^2);
surfaceArea = pi * (diameter_m(1:end-1) / 2 + diameter_m(2:end) / 2) .* sideLength;
totalHeat = sum((q(1:end-1) + q(2:end)) / 2 .* surfaceArea);

if p.plot
    figure
    plot(position, diameter / 2)
    ylabel("radius (mm)"); xlabel("position (mm)"); title("Nozzle shape")
    figure
    plot(position, h)
    xlabel("Position (mm)"); ylabel("h (W/(m^2*K))"); title("Bartz heat transfer coefficient")
    figure
    plot(position, T_aw, position, Tw)
    xlabel("Position (mm)"); ylabel("Temperature (K)"); legend("T_{aw}", "T_{wall, hot}")
    title("Adiabatic and hot-wall temperature")
    figure
    plot(position, q)
    xlabel("Position (mm)"); ylabel("Heat flux (W/m^2)"); title("Wall heat flux")
    fprintf("Throat: h = %.0f W/(m^2*K), q = %.3f MW/m^2, T_aw = %.0f K\n", h(i), q(i) / 1e6, T_aw(i));
    fprintf("Total heat load = %.1f kW over %.5f m^2\n", totalHeat / 1e3, sum(surfaceArea));
end
end

function p = defaultParams()
% Original straight-line nozzle design. Lengths in mm, angles in rad.
p.machPosition = 27.72;          % throat position (mm)
p.machDiameter = 14.56;          % throat diameter (mm)
p.convergingAngle = pi/4;
p.divergingAngle = pi/12;
p.curveRadius = 0;               % throat arc radius (mm), 0 = sharp
p.position = [0, 5, 10, 15, 20, 25, 26, 27, 27.5, 27.72, 28, 29, 30, 35, 40, 45, 50, 55, 60, 64.12];
p.fzeroMargin = 100;             % margin used in MachNumber
% Wall model from the old Nozzle_Flow_Heatflux.m: 15 mm graphite, back face 673 K
p.wallBackTemperature = 673;     % K
p.wallThickness = 15e-3;         % m
p.wallConductivity = 92.67;      % W/(m*K)
p.plot = true;
here = fileparts(mfilename('fullpath'));
p.ceaCsv = fullfile(here, '..', 'Regen & Film Cooling', 'CEA OF7.1 PC40 LOXPW', ...
    'chamber_props_pc_40p00_of_7p100_chamber_properties.csv');
p.gas = [];                      % or a struct like ReadCEAProperties returns
end
