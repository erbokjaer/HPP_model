function R = runBatch(runs, opts)
%RUNBATCH  Run a list of cases in this MATLAB session, one after another.
%
%   R = runBatch(runs) with runs a list of runs, each a cell array of
%   runCase arguments {setName, caseId, Name, Value, ...}, e.g.
%       R = runBatch({{"grid_machine", 1, "Network", "nodal"}
%                     {"grid_machine", 1, "Network", "simscape", "Tier", "rms"}});
%   (a 2-D cell array, one row per run padded with [], works too)
%   Every run goes through runCase (Save as runCase, default true). One
%   session pays the start-up cost once: the first run after loading takes
%   ~30 s to initialize (loading, refreshing the referenced models),
%   later runs ~6-9 s (measured 2026-12-01, results/perf). Runs with the
%   same compile-time settings (compileSignature) back to back also skip
%   the compile with FastRestart (opts.FastRestart, default true; normal
%   mode only). A failing run is reported and the batch goes on.
%   R: struct array with the run's set, case, ok, init / exec / wall time
%   [s], message, and the SimulationOutput (opts.KeepOutputs, default
%   false: memory).
%
%   From a shell / HPC job, one MATLAB process for the whole list:
%       matlab -batch "openProject('HPP_model.prj'); runBatch({...})"
arguments
    runs cell
    opts.FastRestart (1,1) logical = true
    opts.KeepOutputs (1,1) logical = false
end
R = struct("set", {}, "caseId", {}, "ok", {}, "init", {}, "exec", {}, "wall", {}, "message", {}, "out", {});
if all(cellfun(@iscell, runs(:)))
    runs = runs(:);  nRuns = numel(runs);  getRow = @(k) runs{k};
else
    nRuns = height(runs);  getRow = @(k) runs(k, :);
end
for k = 1:nRuns
    row = getRow(k);  row = row(~cellfun(@isempty, row));
    args = row(3:end);
    % Fast Restart unless the row says otherwise (runCase uses it in
    % normal mode only)
    if opts.FastRestart && ~any(strcmpi(string(args(1:2:end)), "FastRestart"))
        args = [args, {"FastRestart", true}]; %#ok<AGROW>
    end
    r = struct("set", string(row{1}), "caseId", row{2}, "ok", false, "init", NaN, "exec", NaN, "wall", NaN, ...
        "message", "", "out", []);
    t0 = tic;
    try
        o = runCase(row{1}, row{2}, args{:});
        ti = o.SimulationMetadata.TimingInfo;
        r.ok = true;  r.init = ti.InitializationElapsedWallTime;  r.exec = ti.ExecutionElapsedWallTime;
        if opts.KeepOutputs, r.out = o; end
    catch e
        r.message = string(e.message);
        fprintf(2, "runBatch: run %d (%s, %s) failed: %s\n", k, r.set, string(r.caseId), e.message);
        resetModel();
    end
    r.wall = toc(t0);
    R(end+1) = r; %#ok<AGROW>
    fprintf("runBatch: run %d of %d (%s, %s): %s, %.0f s\n", k, nRuns, r.set, string(r.caseId), ...
        string(ifelse(r.ok, "ok", "FAILED")), r.wall);
end
end

function resetModel()
    % after a failed run: stop a simulation left running and leave Fast
    % Restart, so the next run starts clean
    for m = ["HPP_RMS", "HPP_EMT"]
        if ~bdIsLoaded(m), continue, end
        try
            if get_param(m, "SimulationStatus") ~= "stopped", set_param(m, "SimulationCommand", "stop"); end
        catch
        end
        try, set_param(m, "FastRestart", "off"); catch, end
    end
end

function v = ifelse(c, a, b)
    if c, v = a; else, v = b; end
end
