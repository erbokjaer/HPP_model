function cases = grid_strength()
%GRID_STRENGTH  Strong, medium and weak grid at the POC (short-circuit
%   ratio), each with the same two events after the plant has ramped up:
%   a +30 Mvar TSO Q_ref step at 40 s (p.grid.Qstep, Q control at the POC)
%   and a 150 ms voltage dip of 0.5 pu at 50 s (p.grid.dip). 60 s runs.

    ev = {"grid.Qstep.dQ", 30e6, "grid.dip.t0", 50, "grid.dip.depth", 0.5};
    cases = caseList({
        "SCR10",  ev                        % default: strong grid
        "SCR5",   [ev, {"grid.SCR", 5}]
        "SCR3",   [ev, {"grid.SCR", 3}]     % weak grid
    });
end
