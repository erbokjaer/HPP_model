function sig = compileSignature(p)
%COMPILESIGNATURE  The values of p that are fixed when HPP.slx is compiled.
%
%   The tier (p.sim.tier: the top model, topModel), the layout (number of
%   units; each plant's transformer, export and connection bus), the time step, the delay mode with the
%   delays (fixed) or the size of the delay buffers (variable), and the
%   variant choices: network model, Simscape mode (phasor / EMT, with its
%   solver step, simscapeMode) and PLL. All other values are tunable
%   (network data, controllers, grid events). A Fast Restart model or a
%   Rapid Accelerator target is reused only while this stays the same
%   (runCase, rapidTarget); runSweep's checkTunable refuses case sets that
%   change these columns.
%   With the synchronous-machine grid source (Simscape network, grid.source
%   2) also the machine data: the Simscape machine, field, inertia, damper
%   and load blocks take them at compile time (sm.S = sys.Ssys, the
%   standard data, the initial point, sys.H, sys.D, grid.Vpoc). So does the
%   EMT transformers' start flux (grid.E, or sm.V0 with the machine). A target
%   built for other values would ignore the whole p of a run (Simulink:
%   "Unable to tune the variable 'p'"), so a change rebuilds instead.

    [mode, Tsolver] = simscapeMode(p);                % Simscape phasor / EMT, solver step
    sig = struct("tier", string(p.sim.tier), "N", [p.wt.N, p.pv.N, p.bess.N], "Ts", p.sim.Ts, ...
        "delays", delaySignature(p), "network", p.net.solverType, "pll", p.pll.type, ...
        "simscape", [mode, Tsolver, emtSolverCode(p), gridSourceCode(p)], "refMode", string(p.sim.refMode), ...
        "machine", machineData(p), "plants", plantSignature(p), "flux0", flux0(p), ...
        "magnetizing", p.net.magnetizing);
end

function v = flux0(p)
    % the EMT transformers' start flux (buildNetworkModel trBlock: grid
    % source voltage at t = 0, compile-time)
    if gridSourceCode(p) == 2, v = p.grid.sm.V0; else, v = p.grid.E; end
end

function s = plantSignature(p)
    % the plants' connection structure (plantLayout, connect): the nodal
    % network's node indices and the Simscape network's blocks follow it
    [tr, ex, nPi] = plantLayout(p);
    s = [tr, ex, nPi, arrayfun(@(t) p.net.(t).connect, ["wt", "pv", "bess"]), ...
         arrayfun(@(t) p.net.(t).export.Qsh > 0, ["wt", "pv", "bess"])];
end

function m = machineData(p)
    % the machine's compile-time values, [] without the machine
    m = [];
    if p.net.solverType ~= "simscape" || gridSourceCode(p) ~= 2, return, end
    sm = p.grid.sm;
    f = ["S", "Ra", "Xl", "Xd", "Xq", "Xdd", "Xqd", "Xddd", "Xqdd", "Td0d", "Tq0d", "Td0dd", "Tq0dd", ...
         "V0", "P0", "Q0", "Pload", "loadVmin"];
    m = [arrayfun(@(k) sm.(k), f), p.grid.sys.H, p.grid.sys.D, p.grid.Vpoc];
end
