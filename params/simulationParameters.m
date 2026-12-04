function sim = simulationParameters()
%SIMULATIONPARAMETERS  Solver and timing settings.
%   The controller sample time (p.ctrl.Ts) must be an integer multiple of
%   sim.Ts. This mirrors PSCAD, where the controller DLL runs at a
%   multiple of the EMT time step.

    % model tier (compile-time; each tier is its own top model, topModel):
    %   "rms": HPP_RMS.slx, the assets as the standards define them (WT IEC
    %          61400-27-1 Type 4A generator system, PV/BESS WECC REGC_A;
    %          current along the terminal voltage, no PLL, no converter
    %          control), nodal or Simscape phasor network (net.solverType)
    %   "emt": HPP_EMT.slx, the assets with the converter control (PLL, PI
    %          current loop, modulation) and the average-value VSC with LCL
    %          filter, Simscape EMT network (step net.emtTs)
    % The controllers (HPPC, plant and asset controllers) are the same
    % models in both tiers.
    sim.tier  = "rms";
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
