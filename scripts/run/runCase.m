function out = runCase(setName, caseId, opts)
%RUNCASE  Run a single case in batch mode (no GUI). HPC entry point.
%
%   runCase()                                 nominal case (project default)
%   runCase("handpicked", "noBess")           case by row name
%   runCase("grid_Pref_Pbess", 4)             case by row number
%   runCase("grid_Pref_Pbess", 2, Save=false) don't write a results file
%   runCase(..., Mode="rapid")                Rapid Accelerator, the fastest: the
%                                             model is compiled once into a
%                                             program (rapidTarget, ~25-50 s,
%                                             MinGW) and each run takes ~1.5-2 s
%                                             for 60 s. Parameters are tunable;
%                                             it is rebuilt only when the
%                                             layout, time step, delay mode
%                                             (and with fixed delays the
%                                             delays), network model or a model
%                                             file change. FastRestart does not
%                                             apply.
%                                             Falls back to normal mode with Fast
%                                             Restart (warning with the reason)
%                                             when there is no C compiler, when
%                                             checkModels finds block parameters
%                                             compiled code cannot use, or when
%                                             the build fails (see rapidTarget).
%   runCase(..., Network="nodal")             network model of the RMS tier:
%                                             "nodal" (fast nodal solver) or
%                                             "simscape" (Simscape Electrical,
%                                             phasor mode); default
%                                             p.net.solverType. The EMT tier
%                                             always uses Simscape (EMT).
%   runCase(..., Tier="emt")                  model tier: "rms" (HPP_RMS.slx:
%                                             standard RMS assets, nodal or
%                                             Simscape phasor network) or
%                                             "emt" (HPP_EMT.slx: converter
%                                             control, Simscape EMT network,
%                                             step p.net.emtTs); default the
%                                             set's own tier (UserData.tier,
%                                             else p.sim.tier = "rms"). Results
%                                             of another tier than the set's
%                                             go to results/<set>_<tier>.
%   runCase(..., Delays="variable")           how the communication delays
%                                             are compiled: "fixed" (fastest),
%                                             "variable" (tunable, for delay
%                                             sweeps) or "auto" (variable if
%                                             the case set changes a delay);
%                                             default p.comm.delays ("auto"),
%                                             see commParameters
%   runCase(..., RefMode="accelerator")      referenced models (assets,
%                                             controllers) as cached
%                                             Accelerator targets instead of
%                                             compiled with HPP each start:
%                                             ~25 % faster simulation, a few
%                                             minutes of target build after
%                                             an edit of such a model; default
%                                             p.sim.refMode ("normal")
%   runCase(..., FastRestart=true)            keep the model compiled between
%                                             runs in this MATLAB session: a
%                                             rerun skips the compile (about
%                                             20-25 s). Parameter values are
%                                             tunable (controllers, grid and
%                                             network data, events); it
%                                             recompiles by itself only when
%                                             the layout, time step, delay
%                                             mode (with fixed delays: the
%                                             delays) or network model differ
%                                             from the previous run.
%
%   runCase(..., LogFast=true)                Simscape network: also log the
%                                             measurement of every converter
%                                             (filter voltage v, converter
%                                             current i, network frame) at the
%                                             network step (EMT: p.net.emtTs),
%                                             in out.logsout as c<k>_v_re,
%                                             c<k>_v_im, c<k>_i_re, c<k>_i_im
%                                             (k: wind, PV, BESS units in
%                                             order). For fast modes that the
%                                             p.sim.Ts samples in yout cannot
%                                             show. yout is the same. Normal
%                                             mode (rapid falls back to it);
%                                             no effect with the nodal network.
%                                             Default off: in EMT about 6 MB
%                                             in memory (2.4 MB in a .mat) per
%                                             converter and simulated second.
%
%   runCase(..., Window=[1 Inf])              event window: start 1 s before
%                                             the earliest event of the case
%                                             set from a saved operating point
%                                             and run to the stop time ([pre
%                                             post]: stop post s after the
%                                             event). The operating point is
%                                             made once (a run from 0) and
%                                             cached per build and pre-event
%                                             condition (operatingPoints,
%                                             eventWindow). Event times stay
%                                             absolute; the results start at
%                                             the window start.
%
%   Results go to results/<setName>/case_NNN.mat with out, p and caseInfo.
%   listCaseSets() shows the available case sets.
%
%   From a shell / HPC job:
%       matlab -batch "openProject('HPP_model.prj'); runCase('grid_Pref_Pbess', 3)"

    arguments
        setName {mustBeCaseSetName} = "nominal"
        caseId = []
        opts.Mode (1,1) string {mustBeMember(opts.Mode, ["normal","accelerator","rapid"])} = "normal"
        opts.Save (1,1) logical = true
        opts.Network (1,1) string {mustBeMember(opts.Network, ["", "nodal", "simscape"])} = ""
        opts.FastRestart (1,1) logical = false
        opts.Delays (1,1) string {mustBeMember(opts.Delays, ["", "auto", "fixed", "variable"])} = ""
        opts.Window double {mustBeWindow} = []
        opts.Tier (1,1) string {mustBeMember(opts.Tier, ["", "rms", "emt"])} = ""
        opts.LogFast (1,1) logical = false
        opts.RefMode (1,1) string {mustBeMember(opts.RefMode, ["", "normal", "accelerator"])} = ""
    end
    persistent lastSignature     % compile-time values of the model kept compiled

    setName = string(setName);
    cases = defineCases(setName);
    [k, caseName] = selectCase(cases, caseId, setName);

    % the options set the base and the case's own values override them (as
    % runSweep), e.g. a case with net.emtTs runs that step whatever the
    % options say
    p = HPP_parameters();
    [tier, resName] = caseTier(cases, setName, opts.Tier, p);
    if opts.Network ~= "", p.net.solverType = opts.Network; end
    if opts.RefMode ~= "", p.sim.refMode = opts.RefMode; end
    p = applyCase(p, cases(k, :));
    p.sim.tier = tier;                                   % the option over the set's own tier
    p = deriveParameters(p);
    [p, delayCode] = delayMode(p, cases, opts.Delays);
    checkModelBuild(p);
    syncModelVars(p, delayCode);                         % Simulink shows this run's values
    fprintf("Running %s, case %d%s, %s, %s delays\n", setName, k, nameSuffix(caseName), ...
        networkLabel(p), p.comm.delays);

    % Rapid Accelerator if possible; otherwise (no compiler, checkModels
    % findings, failed build: rapidTarget warns why) normal mode
    % with Fast Restart
    mode = opts.Mode;  useFR = opts.FastRestart;
    logFast = opts.LogFast && string(p.net.solverType) == "simscape";
    if opts.LogFast && ~logFast
        fprintf("LogFast: no effect with the nodal network.\n");
    end
    if logFast && mode == "rapid"
        mode = "normal";
        fprintf("LogFast: normal mode instead of Rapid Accelerator.\n");
    end
    if mode == "rapid"
        st = rapidTarget(p);
        if ~st.ok
            mode = "normal";  useFR = true;
            fprintf("Normal mode (Fast Restart) instead of Rapid Accelerator.\n");
        end
    end

    mdl = topModel(p);
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable("p", p);
    in = in.setModelParameter("SimulationMode", modeName(mode), ...
                              "StopTime", num2str(p.sim.Tstop));
    if mode == "rapid"
        % compiled program, built once per layout / model change (rapidTarget);
        % the network model and other compile-time values are in the target
        in = in.setModelParameter("RapidAcceleratorUpToDateCheck", "off");
    else
        in = setVariants(in, p, delayCode);              % network, delays, PLL
    end

    if useFR && mode == "normal"
        load_system(mdl);
        sig = compileSignature(p);
        if ~isequal(sig, lastSignature)
            fastRestartOff(mdl);                         % compile-time values changed: recompile
        end
        set_param(mdl, "FastRestart", "on");
        lastSignature = sig;
        restore = quietFastRestart(); %#ok<NASGU>
    elseif mode ~= "rapid" && fastRestartOff()
        lastSignature = [];
    end

    if logFast
        [in, fastNames] = logConverters(in, p);
    end

    win = [];
    if ~isempty(opts.Window)
        % event window: start from the operating point before the set's
        % earliest event (made and cached on first use)
        win = eventWindow(cases, HPP_parameters(), opts.Window);
        in = operatingPoints(in, p, win, mode, FastRestart=useFR && mode == "normal");
    end

    title = setName + " case " + k;  if ~isempty(win), title = title + " (window)"; end
    % estimate: this case last time, in the same tier, network and mode
    pr = Progress(title, 0, Key=title + " (" + p.sim.tier + ", " + p.net.solverType + ", " + mode + ")");
    if isempty(win)
        pr.step("simulating " + p.sim.Tstop + " s (" + modeName(mode) + ")");
    else
        pr.step("simulating " + win.tOp + "-" + min(win.tEvent + win.post, p.sim.Tstop) + ...
            " s from the operating point (" + modeName(mode) + ")");
    end
    tA = 0;  tB = p.sim.Tstop;
    if ~isempty(win), tA = win.tOp;  tB = min(win.tEvent + win.post, p.sim.Tstop); end
    live = liveProgress(in.ModelName, TStart=tA, TStop=tB, Mode=mode, Expected=pr.StepEst); %#ok<NASGU>
    lastwarn("");
    out = sim(in);
    clear live
    if mode == "rapid", assertTuned(title); end
    pr.done();
    if logFast
        out.logsout = nameConverterLogs(out.logsout, fastNames);
    end
    startupCheck(out, p, setName + " case " + k + nameSuffix(caseName));   % start-up ended too early?

    if opts.Save
        folder = resultsFolder(resName, true);
        caseInfo = struct("set", setName, "index", k, "name", caseName, ...
                          "row", cases(k, :), "mode", mode, "window", win);
        f = fullfile(folder, sprintf("case_%03d.mat", k));
        save(f, "out", "p", "caseInfo");
        fprintf("Saved %s\n", f);
    end
end

function [in, names] = logConverters(in, p)
    % LogFast: log the four measurement outputs (v_re, v_im, i_re, i_im) of
    % every converter block of the Simscape network at their own rate (the
    % network step). The logging specification replaces the model's own
    % signal logging; HPP logs no signals that way (results: yout), so
    % nothing else is lost. names: block path + port -> c<k>_<signal>
    net = topModel(p) + "/Network/Network model/Simscape";
    nA = p.wt.N + p.pv.N + p.bess.N;
    sig = ["v_re", "v_im", "i_re", "i_im"];
    ls = Simulink.Simulation.LoggingSpecification;
    names = dictionary(string.empty, string.empty);
    for k = 1:nA
        b = net + "/converter " + k;
        for j = 1:4
            ls.addSignalsToLog(Simulink.BlockPath(b), j);
            names(b + "/" + j) = sprintf("c%d_%s", k, sig(j));
        end
    end
    in.LoggingSpecification = ls;
end

function L = nameConverterLogs(L, names)
    % the logged converter signals are unnamed (no signal names on those
    % lines); name them c<k>_<signal>
    for i = 1:L.numElements
        e = L{i};
        key = string(e.BlockPath.getBlock(e.BlockPath.getLength())) + "/" + e.PortIndex;
        if isKey(names, key)
            e.Name = names(key);
            L = L.setElement(i, e);
        end
    end
end

function s = networkLabel(p)
    % "RMS tier, nodal network", "RMS tier, simscape phasor network" or
    % "EMT tier, simscape EMT network"
    s = upper(string(p.sim.tier)) + " tier, ";
    if p.sim.tier == "emt"
        s = s + "simscape EMT network";
    else
        s = s + string(p.net.solverType);
        if p.net.solverType == "simscape", s = s + " phasor"; end
        s = s + " network";
    end
end

function s = nameSuffix(caseName)
    if caseName == ""
        s = "";
    else
        s = " (" + caseName + ")";
    end
end

function mustBeCaseSetName(x)
    if ~((isstring(x) && isscalar(x)) || (ischar(x) && isrow(x)))
        error("runCase:setName", ...
              "The first argument is the case set name, e.g. runCase(""grid_Pref_Pbess"", 3). " + ...
              "See listCaseSets().");
    end
end

function mustBeWindow(w)
    if ~(isempty(w) || (isnumeric(w) && numel(w) == 2 && all(w >= 0)))
        error("runCase:window", "Window is [pre post] in seconds around the event, e.g. [1 Inf].");
    end
end

function m = modeName(mode)
    m = struct("normal","normal","accelerator","accelerator","rapid","rapid-accelerator").(mode);
end
