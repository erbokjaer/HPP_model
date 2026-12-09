function cases = grid_machine()
%GRID_MACHINE  The synchronous-machine grid source (p.grid.source = 2,
%   gridParameters) against the ideal source in a voltage dip, Simscape
%   network: a 150 ms dip of 0.5 pu at 1.3 s (ideal: E reduced; machine: a
%   three-phase R-L fault at the POC side of its line), 4.3 s runs; the
%   machine cases end their start-up at tStartupEnd = 1.1 s (the HPP's
%   ramp-up ends at ~0.8 s), so the machine swings freely in the dip.
%   With the default 10 GVA system the HPP (180 MW) is about 1.8 % of it;
%   the 40 GVA case (sys.Ssys; the line keeps the SCR at the POC) makes it
%   a small participant (0.45 %). The 70 s frequency cases (loss of
%   generation, load step) are in grid_machine_freq (split 2026-12-09, so
%   each set has one stop time).
%   Use with network = "simscape" (phasor or EMT). The EMT start-up checks
%   and the phasor step-size cases (1-50 ms, 1 ms kept) were removed on
%   2026-12-03 once concluded.

    T = {"sim.Tstop", 4.3};
    dip = {"grid.dip.t0", 1.3, "grid.dip.depth", 0.5};
    machDip = {"grid.source", 2, "grid.sys.tStartupEnd", 1.1};
    big = {"grid.sys.Ssys", 40e9};
    cases = caseList({
        "ideal, dip 0.5"                    [T, dip]
        "machine, dip 0.5"                  [T, dip, machDip]
        "machine, dip 0.5, 40 GVA"          [T, dip, machDip, big]
    });
end
