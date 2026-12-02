function cases = grid_machine()
%GRID_MACHINE  The synchronous-machine grid source (p.grid.source = 2,
%   gridParameters) against the ideal source, Simscape network:
%   - a 150 ms dip of 0.5 pu at 1 s (ideal: E reduced; machine: a
%     three-phase R-L fault at the POC side of its line), 4 s runs;
%   - a loss of generation of 3.5 % of the system at 35 s (ideal:
%     swing equation, sys.swing = 1; machine: its governor), AGC / balance
%     until tOn = 30 s, 70 s runs.
%   - the dips in EMT, 10 us trapezoidal (cases 5, 6).
%   The machine dip cases hand over from the balance to the governor at
%   tOn = 0.8 s, so the machine swings freely in the dip.
%   - cases 9-11: the machine dip and both losses with a 40 GVA system
%     (sys.Ssys; the line keeps the SCR at the POC), where the HPP is a
%     small participant (0.5 %) instead of 9 % of the system.
%   Use with network = "simscape" (phasor or EMT).

    T = {"sim.Tstop", 4};
    dip = {"grid.dip.t0", 1, "grid.dip.depth", 0.5};
    loss = {"sim.Tstop", 70, "grid.sys.tOn", 30, "grid.sys.dist.t0", 35, "grid.sys.dist.dP", 0.035};
    cases = caseList({
        "ideal, dip 0.5"            [T, dip]
        "machine, dip 0.5"          [T, dip, {"grid.source", 2, "grid.sys.tOn", 0.8}]
        "ideal swing, loss 3.5 %"   [loss, {"grid.sys.swing", 1}]
        "machine, loss 3.5 %"       [loss, {"grid.source", 2}]
        "machine, dip 0.5, 10 us trap"   [T, dip, {"grid.source", 2, "grid.sys.tOn", 0.8, "net.emtTs", 10e-6, "net.emtSolver", 2}]
        "ideal, dip 0.5, 10 us trap"     [T, dip, {"net.emtTs", 10e-6, "net.emtSolver", 2}]
        "machine, no dip, 10 us trap, 0.3 s (EMT start-up check)"   {"sim.Tstop", 0.3, "grid.source", 2, ...
                                         "grid.sys.tOn", 0.8, "net.emtTs", 10e-6, "net.emtSolver", 2}
        "ideal, no dip, 10 us trap, 0.3 s (EMT start-up check)"   {"sim.Tstop", 0.3, ...
                                         "net.emtTs", 10e-6, "net.emtSolver", 2}
        "machine, dip 0.5, 40 GVA"            [T, dip, {"grid.source", 2, "grid.sys.tOn", 0.8, "grid.sys.Ssys", 40e9}]
        "ideal swing, loss 3.5 %, 40 GVA"     [loss, {"grid.sys.swing", 1, "grid.sys.Ssys", 40e9}]
        "machine, loss 3.5 %, 40 GVA"         [loss, {"grid.source", 2, "grid.sys.Ssys", 40e9}]
        "machine, dip 0.5, phasor 1 ms"     [T, dip, {"grid.source", 2, "grid.sys.tOn", 0.8, "net.phasorTs", 1e-3}]
        "machine, dip 0.5, phasor 5 ms"   [T, dip, {"grid.source", 2, "grid.sys.tOn", 0.8, "net.phasorTs", 5e-3, "sim.Ts", 5e-3}]
        "machine, dip 0.5, phasor 10 ms"   [T, dip, {"grid.source", 2, "grid.sys.tOn", 0.8, "net.phasorTs", 1e-2, "sim.Ts", 1e-2}]
        "machine, dip 0.5, phasor 50 ms"   [T, dip, {"grid.source", 2, "grid.sys.tOn", 0.8, "net.phasorTs", 5e-2, "sim.Ts", 5e-2}]
    });
end
