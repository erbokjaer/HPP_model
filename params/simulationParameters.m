function sim = simulationParameters()
%SIMULATIONPARAMETERS  Solver and timing settings.
%   The controller sample time (p.ctrl.Ts) must be an integer multiple of
%   sim.Ts. This mirrors PSCAD, where the controller DLL runs at a
%   multiple of the EMT time step.

    sim.Ts    = 1e-3;   % [s]  base (plant) fixed step size
    sim.Tstop = 60;     % [s]  simulation stop time
    sim.logDecimation = 1;   % [-] log every n-th step (1: every step, 1 ms; 10: every 10 ms, less memory)
    % referenced models (assets, controllers, PLL, FreqMeter) in normal and
    % accelerator runs: "normal" (compiled with HPP at each start; best
    % while editing those models) or "accelerator" (cached targets, rebuilt
    % after an edit: ~25 % faster simulation, for long runs and sweeps);
    % setVariants, runCase option RefMode
    sim.refMode = "normal";
end
