function v = variantVars(p, delayCode)
%VARIANTVARS  The variant control variables of a run and where they live.
%
%   v = variantVars(p, delayCode): struct array (name, value, where):
%     HPP_network  network model (networkCode)      top model workspace
%                                                   (topModel(p))
%     HPP_emtSolver local solver in EMT mode        top model workspace
%                  (emtSolverCode: 1 backward Euler, 2 trapezoidal, 3 partitioning)
%     HPP_delays   delay variant (delayMode)        top model workspace
%     HPP_pll      PLL variant (p.pll.type)         global (every PLL
%                                                   variant subsystem reads it)
%     HPP_Tconv    rate of the assets' converter    global (the asset
%                  control: the network step        models read it)
%                  (netSolverStep)
%     HPP_Ts       p.sim.Ts: the asset              global (referenced
%                  controllers' and PLL / FreqMeter models read it)
%                  step, and the clocks and holds
%                  of the Simscape network
%   and compile-time values of the Simscape network (top model workspace):
%     HPP_Tnet     netSolverStep(p): step of its local solver and the
%                  fixed step of the top model
%     HPP_f0       p.grid.f0 (rated frequency of its sources, transformers
%                  and power sensors)
%     HPP_gridSource grid source of the Simscape network (gridSourceCode:
%                  1 ideal, 2 synchronous machine)
%   These are not taken from p: in Rapid Accelerator, a variable that sets
%   any compile-time parameter is not tunable at all (Simulink ignores its
%   new value), so the network's compile-time parameters must not use p.
%   setVariants puts them on a Simulink.SimulationInput; buildTop stores the
%   defaults in the model workspace; runCase, runSweep and rapidTarget leave
%   the values of the run there (syncModelVars).

    v = struct("name", {"HPP_network", "HPP_emtSolver", "HPP_delays", "HPP_pll", "HPP_Ts", "HPP_Tnet", ...
                        "HPP_f0", "HPP_Tconv", "HPP_gridSource"}, ...
               "value", {networkCode(p.net.solverType), emtSolverCode(p), delayCode, p.pll.type, ...
                         p.sim.Ts, netSolverStep(p), p.grid.f0, netSolverStep(p), gridSourceCode(p)}, ...
               "where", "");
    m = topModel(p);                                  % the tier's top model (its model workspace)
    for k = 1:numel(v)
        if any(v(k).name == ["HPP_pll", "HPP_Ts", "HPP_Tconv"]), v(k).where = "global"; else, v(k).where = m; end
    end
end
