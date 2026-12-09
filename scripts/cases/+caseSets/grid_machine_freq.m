function cases = grid_machine_freq()
%GRID_MACHINE_FREQ  System frequency with the synchronous-machine grid
%   source (p.grid.source = 2, gridParameters) against the ideal source
%   with the swing equation, Simscape network, 70 s runs:
%   - a loss of generation of 3.5 % of the system at 35 s (ideal: swing
%     equation, sys.swing = 1; machine: its governor), start-up until
%     tStartupEnd = 30 s;
%   - a system load step of 3.5 % at 35 s (machine: the Dynamic Load at
%     its bus, grid.sm.step), otherwise as the loss case: the same power
%     imbalance, but electrical (voltage at the machine bus moves too).
%   With the default 10 GVA system the HPP (180 MW) is about 1.8 % of it;
%   the 40 GVA cases (sys.Ssys; the line keeps the SCR at the POC) make it
%   a small participant (0.45 %). Split from grid_machine on 2026-12-09
%   (one stop time per set); the dip cases stay there.

    loss = {"sim.Tstop", 70, "grid.sys.tStartupEnd", 30, "grid.sys.dist.t0", 35, "grid.sys.dist.dP", 0.035};
    step = {"sim.Tstop", 70, "grid.source", 2, "grid.sys.tStartupEnd", 30, "grid.sm.step.t0", 35, "grid.sm.step.dP", 0.035};
    big = {"grid.sys.Ssys", 40e9};
    cases = caseList({
        "ideal swing, loss 3.5 %"           [loss, {"grid.sys.swing", 1}]
        "machine, loss 3.5 %"               [loss, {"grid.source", 2}]
        "machine, load step 3.5 %"          step
        "ideal swing, loss 3.5 %, 40 GVA"   [loss, {"grid.sys.swing", 1}, big]
        "machine, loss 3.5 %, 40 GVA"       [loss, {"grid.source", 2}, big]
    });
end
