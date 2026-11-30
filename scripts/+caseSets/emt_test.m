function cases = emt_test()
%EMT_TEST  Short cases for quick EMT tests (Simscape network, EMT mode):
%   4 s runs with the event at 1 s.
%   - a 150 ms voltage dip of 0.5 pu (fault ride-through, as wt_frt);
%   - a +0.5 Hz frequency step (LFSM-O, as freq_step);
%   - the same step with the EMT step size set by the case (net.emtTs:
%     50 us and 10 us), to see how much the results depend on it. Each step
%     size is its own Rapid Accelerator build (a few minutes each time it
%     changes); the other cases use p.net.emtTs from networkParameters;
%   - the same at 50 us and 10 us with the trapezoidal rule as the network's
%     local solver (net.emtSolver = 2) instead of backward Euler, which
%     damps fast oscillations numerically;
%   - the 10 us trapezoidal case without the converter control's
%     measurement filter (conv.Tmeas = 0: the controller samples v, i every
%     1 ms) and with a 10 ms filter (about the delay of the former one-cycle
%     moving average).
%   Use with network = "simscape", simscapeMode = "emt" (main.m): the
%   converters are then the average-value voltage source converter with
%   its LCL filter and current loop (buildTop, vscChoice).

    T = {"sim.Tstop", 4};
    fstep = {"grid.fev.t0", 30, "grid.fev.df", 0.010};
    cases = caseList({
        "dip 0.5",                 [T, {"grid.dip.t0", 1, "grid.dip.depth", 0.5}]
        "+0.5 Hz LFSM-O",          [T, fstep]
        "+0.5 Hz LFSM-O, 50 us",   [T, {"net.emtTs", 50e-6}]
        "+0.5 Hz LFSM-O, 10 us",   [T, {"net.emtTs", 10e-6}]
        "+0.5 Hz LFSM-O, 50 us trap",   [T, {"net.emtTs", 50e-6, "net.emtSolver", 2}]
        "+0.5 Hz LFSM-O, 10 us trap",   [T, {"net.emtTs", 10e-6, "net.emtSolver", 2}]
        "+0.5 Hz LFSM-O, 10 us trap, no meas filter",   [T, {"net.emtTs", 10e-6, "net.emtSolver", 2, "conv.Tmeas", 0}]
        "+0.5 Hz LFSM-O, 10 us trap, meas filter 10 ms",   [T, {"net.emtTs", 10e-6, "net.emtSolver", 2, "conv.Tmeas", 10e-3}]
        "dip 0.5, 10 us trap",     [T, {"grid.dip.t0", 1, "grid.dip.depth", 0.5, "net.emtTs", 10e-6, "net.emtSolver", 2}]
        "dip 0.5, 10 us trap, no meas filter",   [T, {"grid.dip.t0", 1, "grid.dip.depth", 0.5, "net.emtTs", 10e-6, "net.emtSolver", 2, "conv.Tmeas", 0}]
        "dip 0.5, 10 us trap, Kqv 1",   [T, {"grid.dip.t0", 1, "grid.dip.depth", 0.5, "net.emtTs", 10e-6, "net.emtSolver", 2, ...
                                         "wt.iec.ctrl.Kqv", 1, "pv.wecc.ctrl.Kqv", 1, "bess.wecc.ctrl.Kqv", 1}]
        "dip 0.5, 10 us trap, no LVPL / LVACM",   [T, {"grid.dip.t0", 1, "grid.dip.depth", 0.5, "net.emtTs", 10e-6, "net.emtSolver", 2, ...
                                         "pv.wecc.gen.Lvplsw", 0, "bess.wecc.gen.Lvplsw", 0, "pv.wecc.gen.Lvpnt0", 0, ...
                                         "pv.wecc.gen.Lvpnt1", 0.01, "bess.wecc.gen.Lvpnt0", 0, "bess.wecc.gen.Lvpnt1", 0.01}]
    });
end
