function cases = emt_test()
%EMT_TEST  Short check of the Simscape network in EMT mode: 4 s runs with
%   the event at 1 s, at the default EMT step p.net.emtTs (10 us):
%   - a 150 ms voltage dip of 0.5 pu (fault ride-through, as wt_frt);
%   - a +0.5 Hz frequency step (LFSM-O, as freq_step);
%   each with the network's default local solver (backward Euler) and with
%   the trapezoidal rule (net.emtSolver = 2), which had fewer Q oscillations
%   in the tests of 2026-11-27; the dip once more with the partitioning
%   solver (net.emtSolver = 3, same results as backward Euler, faster).
%   EMT tier (HPP_EMT.slx): the converters are the average-value voltage
%   source converter with its LCL filter and current loop. The step-size, solver and measurement
%   filter comparisons of 2026-11-27 to 12-01 are in docs/design.md (14.11).

    T = {"sim.Tstop", 4};
    dip = {"grid.dip.t0", 1, "grid.dip.depth", 0.5};
    fstep = {"grid.fev.t0", 1, "grid.fev.df", 0.010};
    trap = {"net.emtSolver", 2};
    part = {"net.emtSolver", 3};
    cases = caseList({
        "dip 0.5",                 [T, dip]
        "dip 0.5, trap",           [T, dip, trap]
        "+0.5 Hz LFSM-O",          [T, fstep]
        "+0.5 Hz LFSM-O, trap",    [T, fstep, trap]
        "dip 0.5, partitioning",   [T, dip, part]
    });
    cases.Properties.UserData.tier = "emt";          % the set's tier (caseTier)
end
