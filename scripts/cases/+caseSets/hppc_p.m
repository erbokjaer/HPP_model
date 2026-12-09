function cases = hppc_p()
%HPPC_P  Closed-loop P control at the POC with the ramp rate constraint
%   (Energinet DK1: 1-20 % of Pn/min, default 20 %/min = 36 MW/min on
%   180 MW): steps in the TSO power reference at t = 40 s (p.grid.Pstep),
%   120 s runs so the ramps can finish. Before t = 20 s the wind plant has
%   0.6 pu available, so P_ref 150 MW cannot be met; after the wind step to
%   0.9 pu the output goes up to it, unramped while the start-up lasts
%   (HPPC ramp limit off until grid.sys.tStartupEnd, default 39 s); in
%   "wind step ramped" the start-up ends at 10 s, so the step is ramped.

    T = {"sim.Tstop", 120};
    cases = caseList({
        "Pref 150 MW",             T
        "step -30 MW",             [T, {"grid.Pstep.dP", -30e6}]
        "step +20 MW",             [T, {"grid.Pstep.dP",  20e6}]
        "step +40 MW (limit)",     [T, {"grid.Pstep.dP",  40e6}]
        "step -30 MW, 10 %/min",   [T, {"grid.Pstep.dP", -30e6, "hppc.rampUp", 0.10, "hppc.rampDn", 0.10}]
        "step -30 MW, no ramp",    [T, {"grid.Pstep.dP", -30e6, "hppc.rampFlag", 0}]
        "wind step ramped",        [T, {"grid.sys.tStartupEnd", 10}]
    });
end
