function out = runSweep(setName, opts)
%RUNSWEEP  Run all cases of a case set, serially or with parsim.
%
%   out = runSweep()                              nominal set, serial
%   out = runSweep("grid_Pref_Pbess")             all cases of a set, serial
%   out = runSweep("grid_Pref_Pbess", UseParallel=true)   parsim, local pool
%   out = runSweep(..., Save=false)               don't write a results file
%   out = runSweep(..., Network="nodal")          network model of the RMS tier:
%                                                 "nodal" (fast) or "simscape"
%                                                 (phasor); default
%                                                 p.net.solverType
%   out = runSweep(..., Mode="rapid")             Rapid Accelerator (fastest):
%                                                 the model is compiled once
%                                                 into a program (rapidTarget)
%                                                 and every case runs it with
%                                                 its own p, about 1.5 s per
%                                                 60 s case (2.2 s with
%                                                 variable delays). Rebuilt
%                                                 only when the layout, time
%                                                 step, delay mode (with fixed
%                                                 delays: the delays), network
%                                                 model or a model file change. Falls back to normal
%                                                 mode (warning with the reason,
%                                                 see rapidTarget) when there is
%                                                 no C compiler, on checkModels
%                                                 findings or a failed build.
%   out = runSweep(..., Tier="emt")               model tier: "rms" (HPP_RMS.slx)
%                                                 or "emt" (HPP_EMT.slx, Simscape
%                                                 EMT network, step
%                                                 p.net.emtTs); default the
%                                                 set's own tier (column
%                                                 UserData.tier, else p.sim.tier).
%                                                 Another tier than the set's
%                                                 saves to results/<set>_<tier>.
%   out = runSweep(..., Cases=[1 3])              only these cases (numbers or
%                                                 names); they replace their
%                                                 entries in the saved results,
%                                                 the other saved cases stay
%   out = runSweep(..., ResultsName="x")          save to results/x/ instead
%                                                 (runCompare: one folder per
%                                                 model of a comparison)
%   out = runSweep(..., FastRestart=true)         normal mode, compile once and
%                                                 reuse for all cases (about
%                                                 8-10 s per case). Every
%                                                 parameter is tunable except
%                                                 the layout (units per plant),
%                                                 the time step, the network
%                                                 model and, with fixed delays,
%                                                 the delays.
%   out = runSweep(..., Delays="fixed")           how the communication delays
%                                                 are compiled: "fixed"
%                                                 (fastest), "variable"
%                                                 (tunable, for delay sweeps)
%                                                 or "auto": variable if the
%                                                 case set changes a delay
%                                                 (comm.* column), otherwise
%                                                 fixed. Default p.comm.delays
%                                                 ("auto"), see commParameters.
%
%   out = runSweep(..., Window=[1 Inf])           event window: every case
%                                                 starts 1 s before the set's
%                                                 earliest event from a saved
%                                                 operating point and runs to
%                                                 its stop time ([pre post]:
%                                                 stop post s after the
%                                                 event). Cases that differ
%                                                 only in the event share one
%                                                 operating point; all are
%                                                 cached per build and
%                                                 pre-event condition
%                                                 (operatingPoints,
%                                                 eventWindow). Event times
%                                                 stay absolute; the results
%                                                 start at the window start.
%
%   out(k) is the output of case k. Results go to results/<setName>/sweep.mat
%   with out, cases and setName. listCaseSets() shows the available sets.
%
%   Serial is the default. With Rapid Accelerator a parallel pool is slower,
%   not faster: each run takes ~1.5 s and parsim's overhead per run is larger
%   (16 cases: 24 s serial, 101 s on 3 workers). A pool only pays off for long
%   runs (Simscape network, long stop times). Close a pool after use:
%   delete(gcp('nocreate')).
%
%   For many cases across many nodes, use the HPC job array instead
%   (hpc/submit.sh <setName>), which calls runCase once per job.

    arguments
        setName (1,1) string = "nominal"
        opts.UseParallel (1,1) logical = false
        opts.Save (1,1) logical = true
        opts.Network (1,1) string {mustBeMember(opts.Network, ["", "nodal", "simscape"])} = ""
        opts.FastRestart (1,1) logical = false
        opts.Mode (1,1) string {mustBeMember(opts.Mode, ["normal", "rapid"])} = "normal"
        opts.Delays (1,1) string {mustBeMember(opts.Delays, ["", "auto", "fixed", "variable"])} = ""
        opts.Window double {mustBeWindow} = []
        opts.Tier (1,1) string {mustBeMember(opts.Tier, ["", "rms", "emt"])} = ""
        opts.ResultsName (1,1) string = ""
        opts.Cases = []
    end
    rapid = opts.Mode == "rapid";
    if rapid && opts.FastRestart
        error("runSweep:mode", "Mode=""rapid"" and FastRestart exclude each other; use one of them.");
    end

    cases = defineCases(setName);
    allCases = cases;
    if ~isempty(opts.Cases)
        ids = opts.Cases;
        if ~iscell(ids), ids = num2cell(ids); end
        cases = cases(cellfun(@(c) selectCase(cases, c, setName), ids), :);
    end
    pBase = HPP_parameters();
    [tier, resName] = caseTier(cases, setName, opts.Tier, pBase);
    if opts.ResultsName ~= "", resName = opts.ResultsName; end
    pBase.sim.tier = tier;
    if opts.Network ~= "", pBase.net.solverType = opts.Network; end
    pBase = deriveParameters(pBase);
    mdl = topModel(pBase);
    [pBase, delayCode] = delayMode(pBase, cases, opts.Delays);    % one mode for the whole set
    fixedDelays = pBase.comm.delays == "fixed";
    fprintf("[%s] %d case(s), %s delays\n", setName, height(cases), pBase.comm.delays);
    if opts.FastRestart || (rapid && opts.UseParallel)
        checkTunable(cases, setName, fixedDelays);
        % any other compile-time value (e.g. the grid machine's data)
        sig0 = compileSignature(pBase);
        for k = 1:height(cases)
            if ~isequal(compileSignature(applyCase(pBase, cases(k, :))), sig0)
                error("runSweep:notTunable", "Case %d of ""%s"" changes a value that is fixed when the " + ...
                    "model is compiled (compileSignature). Run the set without FastRestart / UseParallel.", k, setName);
            end
        end
    end
    checkModelBuild(pBase);
    syncModelVars(pBase, delayCode);                     % Simulink shows this set's values
    win = [];
    if ~isempty(opts.Window)
        win = eventWindow(cases, pBase, opts.Window);
        fprintf("[%s] event window: operating point at %g s (event at %g s)\n", setName, win.tOp, win.tEvent);
    end

    in(height(cases)) = Simulink.SimulationInput(mdl);        % normal mode
    inR = in;                                                  % Rapid Accelerator
    ps = cell(height(cases), 1);
    for k = 1:height(cases)
        p = applyCase(pBase, cases(k, :));
        p.comm.delays = pBase.comm.delays;                     % one delay mode for the set
        ps{k} = p;
        in(k) = Simulink.SimulationInput(mdl);
        in(k) = in(k).setVariable("p", p);
        in(k) = in(k).setModelParameter("StopTime", num2str(p.sim.Tstop));
        % network model and other compile-time values are in the rapid target
        inR(k) = in(k).setModelParameter("SimulationMode", "rapid-accelerator", ...
            "RapidAcceleratorUpToDateCheck", "off");
        in(k) = setVariants(in(k), p, delayCode);              % network, delays, PLL
    end

    if rapid
        % Rapid Accelerator where possible; from the first case where it is
        % not (no compiler, checkModels findings, failed
        % build: rapidTarget warns why), the rest runs in normal mode
        out = Simulink.SimulationOutput.empty;
        k0 = numel(in) + 1;                                    % first case in normal mode
        if opts.UseParallel
            st = rapidTarget(ps{1});                           % one target for all cases (checkTunable)
            if st.ok
                inR = withWindow(inR, ps, win, "rapid", false);
                out = parsim(inR, "ShowProgress", "on", "TransferBaseWorkspaceVariables", "off");
            else
                k0 = 1;
            end
        else
            % per case: rapidTarget rebuilds only if this case changes a
            % compile-time value (layout, time step, delays, network model)
            % estimates per tier, network and mode; the builds (rapidTarget)
            % are left out of them (endStep before the next build)
            key = "Case set " + setName + " (" + tier + ", " + pBase.net.solverType + ", rapid";
            if ~isempty(win), key = key + ", window"; end
            pr = Progress("Case set " + setName, numel(in), Key=key + ")");
            labels = caseLabels(cases);
            for k = 1:numel(in)
                st = rapidTarget(ps{k});
                if ~st.ok, k0 = k; break, end
                pr.step(labels(k));
                inR(k) = withWindow(inR(k), ps(k), win, "rapid", false);
                lastwarn("");
                live = liveProgress(mdl, Mode="rapid", Expected=pr.StepEst); %#ok<NASGU>
                out(k) = sim(inR(k), "ShowSimulationManager", "off");
                clear live
                pr.endStep();
                assertTuned(setName + ": " + labels(k));
            end
            pr.done();
        end
        if k0 <= numel(in)
            rest = k0:numel(in);
            fr = fastRestartPossible(cases(rest, :), fixedDelays);
            how = "";  if fr, how = " with Fast Restart"; end
            fprintf("[%s] cases %d-%d in normal mode%s instead of Rapid Accelerator.\n", setName, k0, numel(in), how);
            if fr, restore = quietFastRestart(); end %#ok<NASGU>
            in(rest) = withWindow(in(rest), ps(rest), win, "normal", fr);
            live = liveProgress(mdl, TStart=tStartOf(win), TStop=ps{rest(1)}.sim.Tstop); %#ok<NASGU>
            out(rest) = sim(in(rest), "ShowProgress", "on", "UseFastRestart", onOff(fr));
            clear live
        end
        checkStartups(out, ps, cases, setName);
        saveSweep(opts.Save, out, cases, resName, win, allCases);
        return
    end

    if opts.FastRestart
        % the compile-time values in p are equal in all cases (checkTunable)
        restore = quietFastRestart(); %#ok<NASGU>
    end
    in = withWindow(in, ps, win, "normal", opts.FastRestart);
    if opts.UseParallel
        % parsim always uses a parallel pool (starts one if needed)
        out = parsim(in, "ShowProgress", "on", "UseFastRestart", onOff(opts.FastRestart), ...
                         "TransferBaseWorkspaceVariables", "off");
    else
        live = liveProgress(mdl, TStart=tStartOf(win), TStop=ps{1}.sim.Tstop); %#ok<NASGU>
        out = sim(in, "ShowProgress", "on", "UseFastRestart", onOff(opts.FastRestart));   % serial
        clear live
    end

    checkStartups(out, ps, cases, setName);
    saveSweep(opts.Save, out, cases, resName, win, allCases);
end

function checkStartups(out, ps, cases, setName)
    % start-up ended too early? one warning line per case (startupCheck)
    lab = caseLabels(cases);
    for k = 1:numel(out)
        try
            startupCheck(out(k), ps{k}, setName + " " + lab(k));
        catch e
            fprintf("[%s] start-up check of case %d skipped: %s\n", setName, k, strtok(e.message, newline));
        end
    end
end

function in = withWindow(in, ps, win, mode, fastRestart)
    % event window: start from the cached operating points (operatingPoints)
    if ~isempty(win)
        in = operatingPoints(in, ps, win, mode, FastRestart=fastRestart);
    end
end

function t = tStartOf(win)
    % start time of the runs: 0, or the operating point of the event window
    t = 0;  if ~isempty(win), t = win.tOp; end
end

function mustBeWindow(w)
    if ~(isempty(w) || (isnumeric(w) && numel(w) == 2 && all(w >= 0)))
        error("runSweep:window", "Window is [pre post] in seconds around the event, e.g. [1 Inf].");
    end
end

function saveSweep(doSave, out, cases, setName, window, allCases)
    if ~doSave, return, end
    f = fullfile(resultsFolder(setName, true), "sweep.mat");
    if height(cases) < height(allCases) && isfile(f)
        % a subset: keep the other saved cases (matched by label), in the
        % set's order; a different window cannot be mixed
        L = load(f, "out", "cases", "window");
        if isequal(L.window, window)
            lab = caseLabels(allCases);
            keep = ~ismember(caseLabels(L.cases), caseLabels(cases)) & ismember(caseLabels(L.cases), lab);
            out = [reshape(L.out(keep), [], 1); reshape(out, [], 1)];
            cases = [L.cases(keep, :); cases];
            [~, o] = sort(arrayfun(@(x) find(lab == x, 1), caseLabels(cases)));
            out = out(o);  cases = cases(o, :);
        end
    end
    save(f, "out", "cases", "setName", "window");   % window: [] for runs from t = 0 (eventWindow)
    fprintf("Saved %s\n", f);
end

function s = onOff(b)
    if b, s = "on"; else, s = "off"; end
end

function ok = fastRestartPossible(cases, fixedDelays)
    % Fast Restart keeps one compiled model: only if no case changes a
    % compile-time value (see checkTunable)
    try
        checkTunable(cases, "", fixedDelays);
        ok = true;
    catch
        ok = false;
    end
end

function checkTunable(cases, setName, fixedDelays)
    % Fast Restart keeps the compiled model: values that are fixed at
    % compile time (compileSignature: layout, time step, size of the delay
    % buffers, delay mode, network model, PLL variant; with fixed delays
    % also the delays) would silently keep their first value. Refuse case
    % sets that change them.
    exact  = ["net.solverType", "net.emtTs", "net.phasorTs", "net.emtSolver", "pll.type", "sim.Ts", ...
              "comm.maxDelay", "comm.delays"];
    suffix = [".nFeeders", ".nPerFeeder", ".N"];
    cols = string(cases.Properties.VariableNames);
    bad = cols(arrayfun(@(c) any(c == exact) || any(endsWith(c, suffix)) || ...
        (fixedDelays && startsWith(c, "comm.")), cols));
    if ~isempty(bad)
        error("runSweep:notTunable", "Case set ""%s"" changes %s, which is fixed when the model is " + ...
            "compiled. Run it without FastRestart (or, for delays, with Delays=""variable"").", setName, strjoin(bad, ", "));
    end
end
