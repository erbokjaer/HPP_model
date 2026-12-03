function cases = grid_machine()
%GRID_MACHINE  The synchronous-machine grid source (p.grid.source = 2,
%   gridParameters) against the ideal source, Simscape network:
%   - a 150 ms dip of 0.5 pu at 1 s (ideal: E reduced; machine: a
%     three-phase R-L fault at the POC side of its line), 4 s runs; the
%     machine cases hand over from the balance to the governor at
%     tOn = 0.8 s, so the machine swings freely in the dip;
%   - a loss of generation of 3.5 % of the system at 35 s (ideal: swing
%     equation, sys.swing = 1; machine: its governor), balance until
%     tOn = 30 s, 70 s runs.
%   With the default 10 GVA system the HPP (180 MW) is about 1.8 % of it;
%   the 40 GVA cases (sys.Ssys; the line keeps the SCR at the POC) make it
%   a small participant (0.45 %).
%   Use with network = "simscape" (phasor or EMT). The EMT start-up checks
%   and the phasor step-size cases (1-50 ms, 1 ms kept) were removed on
%   2026-12-03 once concluded.

    T = {"sim.Tstop", 4};
    dip = {"grid.dip.t0", 1, "grid.dip.depth", 0.5};
    machDip = {"grid.source", 2, "grid.sys.tOn", 0.8};
    loss = {"sim.Tstop", 70, "grid.sys.tOn", 30, "grid.sys.dist.t0", 35, "grid.sys.dist.dP", 0.035};
    big = {"grid.sys.Ssys", 40e9};
    cases = caseList({
        "ideal, dip 0.5"                    [T, dip]
        "machine, dip 0.5"                  [T, dip, machDip]
        "ideal swing, loss 3.5 %"           [loss, {"grid.sys.swing", 1}]
        "machine, loss 3.5 %"               [loss, {"grid.source", 2}]
        "machine, dip 0.5, 40 GVA"          [T, dip, machDip, big]
        "ideal swing, loss 3.5 %, 40 GVA"   [loss, {"grid.sys.swing", 1}, big]
        "machine, loss 3.5 %, 40 GVA"       [loss, {"grid.source", 2}, big]
    });
end
