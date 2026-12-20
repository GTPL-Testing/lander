function gas = ReadCEAProperties(csvPath)
% Reads the chamber-properties CSV written next to a CEA run (one row) and
% returns the gas properties Nozzle_Flow needs, in SI units.
T = readtable(csvPath);
gas.T0 = T.t_chamber_K(1);                 % K
gas.pc = T.pc_bar(1) * 1e5;                % Pa
gas.gammaChamber = T.gamma(1);
gas.gammaExit = T.exit_gamma(1);
gas.cp = T.cp_kJ_per_kg_K(1) * 1000;       % J/(kg*K)
gas.mu = T.mu_Pa_s(1);                     % Pa*s
gas.Pr = T.prandtl_number(1);
gas.cstar = T.cstar_m_per_s(1);            % m/s
