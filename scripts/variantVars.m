function v = variantVars(p, delayCode)
%VARIANTVARS  The variant control variables of a run and where they live.
%
%   v = variantVars(p, delayCode): struct array (name, value, where):
%     HPP_network  network model (networkCode)      HPP model workspace
%     HPP_simscape Simscape mode (simscapeMode:     HPP model workspace
%                  1 phasor, 2 EMT)
%     HPP_emtSolver local solver in EMT mode        HPP model workspace
%                  (emtSolverCode: 1 backward Euler, 2 trapezoidal)
%     HPP_delays   delay variant (delayMode)        HPP model workspace
%     HPP_pll      PLL variant (p.pll.type)         global (every PLL
%                                                   variant subsystem reads it)
%     HPP_Tconv    rate of the assets' converter    global (the asset
%                  control: the network step        models read it)
%                  (netSolverStep)
%     HPP_Ts       p.sim.Ts: the asset              global (referenced
%                  controllers' and PLL / FreqMeter models read it)
%                  step, and the clocks and holds
%                  of the Simscape network
%   and compile-time values of the Simscape network (HPP model workspace):
%     HPP_Tnet     netSolverStep(p): step of its local solver and the
%                  fixed step of HPP.slx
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

    v = struct("name", {"HPP_network", "HPP_simscape", "HPP_emtSolver", "HPP_delays", "HPP_pll", "HPP_Ts", "HPP_Tnet", ...
                        "HPP_f0", "HPP_Tconv", "HPP_gridSource"}, ...
               "value", {networkCode(p.net.solverType), simscapeMode(p), emtSolverCode(p), delayCode, p.pll.type, ...
                         p.sim.Ts, netSolverStep(p), p.grid.f0, netSolverStep(p), gridSourceCode(p)}, ...
               "where", {"HPP", "HPP", "HPP", "HPP", "global", "global", "HPP", "HPP", "global", "HPP"});
end
