function sim = simulationParameters()
%SIMULATIONPARAMETERS  Solver and timing settings.
%   The controller sample time (p.ctrl.Ts) must be an integer multiple of
%   sim.Ts. This mirrors PSCAD, where the controller DLL runs at a
%   multiple of the EMT time step.

    sim.Ts    = 1e-3;   % [s]  base (plant) fixed step size
    sim.Tstop = 60;     % [s]  simulation stop time
    sim.logDecimation = 1;   % [-] log every 10th step (10 ms) to save memory and time
    % referenced models (assets, controllers, PLL, FreqMeter) in normal and
    % accelerator runs: "normal" (compiled with HPP at each start; best
    % while editing those models) or "accelerator" (cached targets, rebuilt
    % after an edit: ~25 % faster simulation, for long runs and sweeps);
    % setVariants, runCase option RefMode
    sim.refMode = "normal";
end
