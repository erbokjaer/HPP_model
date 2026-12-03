function cases = grid_Pref_Pbess()
%GRID_PREF_PBESS  Dispatch: every combination of the TSO power reference
%   (100, 150, 180 MW; 180 MW = the POC export limit p.grid.Pmax_poc) and
%   the BESS power limit (0, 15, 30 MW; 30 MW = the rating of the BESS
%   unit, bess.Pmax only sets the controller limit). Wind has 0.6 pu
%   available until the step to 0.9 pu at 20 s, PV 0.4 pu; with the ramp
%   limit (36 MW/min) the output needs about a minute after the step, so
%   all cases run 120 s. Replaces oat_Pref (2026-12-03).

    cases = caseGrid("grid.Pref", [100 150 180]*1e6, ...   % [W]
                     "bess.Pmax", [0 15 30]*1e6);          % [W]
    cases.("sim.Tstop") = repmat(120, height(cases), 1);
end
