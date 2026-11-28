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
%   - the 10 us trapezoidal case with the average-value voltage source
%     converter of Simscape Electrical (conv.type = 2: LCL filter and
%     current loop in the network's converter interface, buildTop
%     vscChoice) instead of the current source.
%   Use with network = "simscape", simscapeMode = "emt" and, for the
%   converter dynamics, converter = "averaged" (main.m).

    T = {"sim.Tstop", 4};
    fstep = {"grid.fev.t0", 30, "grid.fev.df", 0.010};
    cases = caseList({
        "dip 0.5",                 [T, {"grid.dip.t0", 1, "grid.dip.depth", 0.5}]
        "+0.5 Hz LFSM-O",          [T, fstep]
        "+0.5 Hz LFSM-O, 50 us",   [T, {"net.emtTs", 50e-6}]
        "+0.5 Hz LFSM-O, 10 us",   [T, {"net.emtTs", 10e-6}]
        "+0.5 Hz LFSM-O, 50 us trap",   [T, {"net.emtTs", 50e-6, "net.emtSolver", 2}]
        "+0.5 Hz LFSM-O, 10 us trap",   [T, {"net.emtTs", 10e-6, "net.emtSolver", 2}]
        "+0.5 Hz LFSM-O, 10 us trap, VSC",   [T, {"net.emtTs", 10e-6, "net.emtSolver", 2, "conv.type", 2}]
    });
end
