function st = rapidTarget(p, opts)
%RAPIDTARGET  Make sure the Rapid Accelerator target of the run's top model is up to date.
%   The top model is that of the tier, topModel(p): HPP_RMS or HPP_EMT; each
%   has its own target (slprj/raccel/<model>).
%
%   st = rapidTarget(p)              build it if needed, for the compile-time
%                                    values in p
%   st = rapidTarget(p, Force=true)  always rebuild
%   st = rapidTarget(p, Strict=true) error on checkModels findings
%   st = rapidTarget(p, Verbose=true) print Simulink's build log too
%
%   A build shows its progress (Progress: the duration of the last build
%   as an estimate; Simulink reports no progress while it compiles).
%
%   Returns a status struct: st.ok (true: run in Rapid Accelerator), st.reason
%   (why not, when st.ok is false) and st.built (true if built in this call).
%   It does not error: when Rapid Accelerator is not possible it warns with
%   the reason, and runCase / runSweep run the case in normal mode instead.
%
%   The Rapid Accelerator target is the top model with its referenced controller
%   and asset models compiled into one program (MinGW). It is built once and
%   then reused: every run passes its own p, and all parameter values are
%   tunable (controllers, grid and network data, events, stop time). It is
%   rebuilt only when something fixed at compile time changes: the layout
%   (units per plant), the time step, the delay mode p.comm.delays (with
%   "fixed" delays also the delays; with "variable" delays comm.maxDelay,
%   the size of the delay buffers), the network model (with the Simscape
%   network: its mode, phasor or EMT, simscapeMode), a model file in
%   models/ (after buildHPP or an edit), or the structure of p (field
%   names, classes and sizes, e.g. after a new parameter: a target only
%   accepts a p of the type it was built with; the referenced models' targets
%   are then rebuilt too, as their arguments ap / par may have changed). Every
%   build starts from an empty target folder (an older target there would keep
%   the old type of p). Every target built is also stored in
%   <cache>/hpp_targets/<fingerprint> (about 10 MB each, the 20 most recently
%   used; those of older model files are deleted): when the same compile-time
%   values come back (e.g. switching between EMT step sizes or network
%   modes), the stored target is put back instead of rebuilt. p.comm.delays = "auto" counts as
%   "fixed" here (runCase / runSweep resolve it per case set, delayMode). The
%   fingerprint of these is saved next to the target
%   (hpp_rapid_fingerprint.mat), so a new MATLAB session reuses an unchanged
%   target without rebuilding.
%
%   Not possible (normal mode instead), with the reason in the warning:
%   - no C compiler selected (mex -setup C);
%   - checkModels finds block expressions that compiled code cannot use;
%   - the build fails.
%   A failure is remembered for the same compile-time values and model files,
%   so a case set warns once.
%
%   Test hook: setenv("HPP_TEST_NO_COMPILER", "1") makes it behave as if no
%   C compiler were installed.

    arguments
        p (1,1) struct
        opts.Force (1,1) logical = false
        opts.Strict (1,1) logical = false
        opts.Verbose (1,1) logical = false
    end
    persistent lastKey lastStatus lastModel
    m = topModel(p);
    if isempty(lastModel) || lastModel ~= m
        lastKey = [];  lastStatus = [];  lastModel = m;   % the other tier's target: its own fingerprint
    end
    if p.comm.delays == "auto"
        p = delayMode(p, table());                        % single run: "auto" means fixed
    end

    % Rapid Accelerator cannot run while the model is in Fast Restart (e.g.
    % after a normal-mode run with FastRestart=true): switch it off first
    fastRestartOff(m);
    [~, dc] = delayMode(p, table());
    syncModelVars(p, dc);                                % Simulink shows the target's values

    key = struct("sig", compileSignature(p), "models", modelStamp(), "ptype", typeSignature(p), ...
        "noCompilerHook", getenv("HPP_TEST_NO_COMPILER"));
    folder = fullfile(Simulink.fileGenControl("get", "CacheFolder"), "slprj", "raccel", m);
    keyFile = fullfile(folder, "hpp_rapid_fingerprint.mat");
    if isempty(lastKey) && isfile(keyFile)
        % new MATLAB session: the fingerprint of the last successful build is
        % saved next to the target, so an unchanged target is reused
        S = load(keyFile, "key");
        lastKey = S.key;  lastStatus = struct("ok", true, "reason", "", "built", false);
    end
    if ~opts.Force && isequal(key, lastKey) && ~isempty(lastStatus) && (~lastStatus.ok || targetIs(keyFile, key))
        % (the fingerprint in the folder decides, not only this session's
        % memory: the folder may hold another target, e.g. after a restore
        % or a build that was interrupted)
        st = lastStatus;  st.built = false;
        return
    end
    % a target built earlier for exactly these compile-time values (another
    % step size, network mode, layout, ...): put it back from the store
    % instead of rebuilding
    if ~opts.Force && restoreTarget(key, folder)
        st = struct("ok", true, "reason", "", "built", false);
        lastKey = key;  lastStatus = st;
        return
    end

    st = struct("ok", false, "reason", "", "built", false);
    if getenv("HPP_TEST_NO_COMPILER") == "1"
        cc = [];                                          % test hook
    else
        cc = mex.getCompilerConfigurations("C", "Selected");
    end
    if isempty(cc)
        st.reason = "no C compiler is selected (run mex -setup C; MinGW-w64 is the supported free one)";
    else
        findings = checkModels(Quiet=true, Strict=false);
        expr = findings(findings.Check == "expression", :);
        if ~isempty(findings)
            checkModels(Strict=opts.Strict);              % prints the report (errors with Strict)
        end
        if ~isempty(expr)
            st.reason = sprintf("checkModels found %d block parameter(s) that compiled code cannot keep tunable " + ...
                "(first: %s)", height(expr), expr.Block(1));
        else
            % the referenced models' targets (assets, controllers) take parts of
            % p as model arguments (ap, par); Simulink's up-to-date check
            % misses a change in their structure ("Fields of structure 'ap.conv'
            % do not match"), so they are rebuilt when the type of p differs
            % from the last successful build (file outside the target folder,
            % which removeOldTarget empties)
            typeFile = fullfile(Simulink.fileGenControl("get", "CacheFolder"), "hpp_rapid_ptype.mat");
            refsStale = ~isfile(typeFile);
            if ~refsStale
                S = load(typeFile, "ptype");  refsStale = ~isequal(S.ptype, key.ptype);
            end
            try
                buildTarget(m, p, opts.Verbose, refsStale);
                st.ok = true;  st.built = true;
                save(keyFile, "key");                     % fingerprint for later sessions
                ptype = key.ptype;  save(typeFile, "ptype");
                storeTarget(key, folder);                 % for the next time these values come back
            catch err
                if err.identifier == "MATLAB:interrupt" || contains(err.message, "interruption (Ctrl-C)")
                    % stopped by the user: not a failure to remember, so
                    % the next run tries the build again
                    lastKey = [];  lastStatus = [];
                    rethrow(err);
                end
                msg = strtrim(string(err.message));  msg = extractBefore(msg + newline, newline);
                st.reason = "the build failed: " + msg;
            end
        end
    end
    if ~st.ok
        warning("rapidTarget:fallback", "Rapid Accelerator is not possible: %s. Running in normal mode instead.", st.reason);
    end
    lastKey = key;  lastStatus = st;
end

function buildTarget(m, p, verbose, refsStale)
    load_system(m);
    fastRestartOff(m);                                   % Fast Restart and Rapid Accelerator exclude each other
    if refsStale
        removeRefTargets(m);                             % rebuilt in this build
    end
    % the build reads p from the base workspace and the variant choices
    % (variantVars) from the model workspace or as globals; put them there
    % for the build and restore afterwards
    hadP = evalin("base", "exist('p', 'var') == 1");
    pOld = [];
    if hadP, pOld = evalin("base", "p"); end
    assignin("base", "p", p);
    restoreP = onCleanup(@() restoreBase(hadP, pOld)); %#ok<NASGU>
    % globals for the build only; the model-workspace values stay (the
    % target's values, shown in Simulink: syncModelVars)
    [~, dc] = delayMode(p, table());
    syncModelVars(p, dc);
    restore = {};
    for v = variantVars(p, dc)
        if v.where == "global"
            had = evalin("base", "exist('" + v.name + "', 'var') == 1");  old = [];
            if had, old = evalin("base", v.name); end
            assignin("base", v.name, v.value);
            restore{end+1} = onCleanup(@() restoreBaseVar(v.name, had, old)); %#ok<AGROW>
        end
    end

    % start from an empty target: a build into a folder with an older target
    % keeps the old type of p (its fields and their classes), and the first
    % run with the new p then fails ("The tuned value of the variable 'p'
    % ... has a different type than the variable's default value"), forced
    % rebuild or not
    removeOldTarget(m);

    % one step: Simulink reports no progress while it compiles; the estimate
    % is last build's duration. Verbose: Simulink's own build log as well
    set_param(m, "AccelVerboseBuild", onOff(verbose));
    pr = Progress("Rapid Accelerator build of " + m, 0);
    pr.step("code generation and C compilation (once per layout / model change)");
    Simulink.BlockDiagram.buildRapidAcceleratorTarget(m);
    pr.done();
end

function restoreBase(hadP, pOld)
    restoreBaseVar("p", hadP, pOld);
end

function restoreBaseVar(name, had, old)
    if had
        assignin("base", name, old);
    else
        evalin("base", "clear " + name);
    end
end

function removeOldTarget(m)
    % the Rapid Accelerator target of the top model m (slprj/raccel/<m>,
    % with the fingerprint) and m's Simulink cache file, which can hold a
    % copy of it
    cache = Simulink.fileGenControl("get", "CacheFolder");
    folder = fullfile(cache, "slprj", "raccel", m);
    trash = fullfile(cache, "hpp_trash");
    emptyTrash(trash);
    if isfolder(folder)
        try
            rmdir(folder, "s");
        catch
            % MATLAB keeps the DLL of a target it has run loaded, and Windows
            % cannot delete a loaded file, but it can move it: move what is
            % left aside (deleted by a later build, once it is released)
            if ~isfolder(trash), mkdir(trash); end
            stamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss_SSS"));
            left = dir(fullfile(folder, "**", "*"));
            left = left(~[left.isdir]);
            for i = 1:numel(left)
                movefile(fullfile(left(i).folder, left(i).name), ...
                    fullfile(trash, stamp + "_" + i + "_" + left(i).name));
            end
            rmdir(folder, "s");
        end
    end
    slxc = fullfile(cache, m + ".slxc");
    if isfile(slxc), delete(slxc); end
end

function emptyTrash(trash)
    % files of old targets moved aside by removeOldTarget; the ones still
    % loaded stay until a later call
    if ~isfolder(trash), return, end
    w = warning("off", "MATLAB:DELETE:Permission");     % delete only warns on a locked file
    restoreWarning = onCleanup(@() warning(w));
    for f = dir(fullfile(trash, "*.*"))'
        if f.isdir, continue, end
        try
            delete(fullfile(f.folder, f.name));
        catch
        end
    end
end

function d = storeFolder(key)
    % <cache>/hpp_targets/<hash of the fingerprint>
    md = java.security.MessageDigest.getInstance("MD5");
    md.update(getByteStreamFromArray(key));
    h = string(lower(reshape(dec2hex(typecast(md.digest(), "uint8"))', 1, [])));
    d = fullfile(Simulink.fileGenControl("get", "CacheFolder"), "hpp_targets", h);
end

function storeTarget(key, folder)
    % copy of the target just built (about 10 MB); then prune the store
    d = storeFolder(key);
    try
        if isfolder(d), rmdir(d, "s"); end
        copyfile(folder, d);
        markUsed(d);
        pruneStore(fileparts(d), key.models);
    catch err
        warning("rapidTarget:store", "Could not store the Rapid Accelerator target: %s", err.message);
    end
end

function ok = restoreTarget(key, folder)
    % the stored target with this fingerprint into slprj/raccel/HPP
    ok = false;
    d = storeFolder(key);
    f = fullfile(d, "hpp_rapid_fingerprint.mat");
    if ~isfile(f), return, end
    try
        S = load(f, "key");
        if ~isequal(S.key, key), return, end              % hash collision: build instead
        [~, m] = fileparts(folder);  removeOldTarget(m);
        copyfile(d, folder);
        if ~targetIs(fullfile(folder, "hpp_rapid_fingerprint.mat"), key)
            error("rapidTarget:restore", "the copied target does not carry the expected fingerprint");
        end
        markUsed(d);
        fprintf("Rapid Accelerator target of HPP reused (built before for these compile-time values).\n");
        ok = true;
    catch err
        warning("rapidTarget:restore", "Could not reuse the stored target (%s); building instead.", err.message);
    end
end

function tf = targetIs(keyFile, key)
    % true if the target folder holds the target built for this fingerprint
    tf = false;
    if ~isfile(keyFile), return, end
    S = load(keyFile, "key");
    tf = isequal(S.key, key);
end

function markUsed(d)
    writelines(string(datetime("now")), fullfile(d, "last_used.txt"));
end

function pruneStore(root, models)
    % targets built from older model files never match again: delete them;
    % of the rest keep the maxStored most recently used
    maxStored = 20;
    e = dir(root);  e = e([e.isdir] & ~startsWith(string({e.name}), "."));
    used = zeros(numel(e), 1);  keep = false(numel(e), 1);
    for i = 1:numel(e)
        d = fullfile(root, e(i).name);
        f = fullfile(d, "hpp_rapid_fingerprint.mat");
        u = dir(fullfile(d, "last_used.txt"));
        if isfile(f) && ~isempty(u)
            S = load(f, "key");
            keep(i) = isequal(S.key.models, models);
            used(i) = u.datenum;
        end
    end
    [~, order] = sort(used, "descend");
    rank(order) = 1:numel(order);
    for i = find(~keep(:)' | rank > maxStored)
        rmdir(fullfile(root, e(i).name), "s");
    end
end

function removeRefTargets(m)
    % the simulation targets of all models the top model m references (slprj/sim/<model>)
    % and their Simulink cache files, so the build rebuilds them (Simulink's
    % recommended way; UpdateModelReferenceTargets = "Force" is deprecated).
    % The <model>_msf.mexw64 files stay: the build overwrites them.
    cache = Simulink.fileGenControl("get", "CacheFolder");
    refs = string(find_mdlrefs(m, "MatchFilter", @Simulink.match.allVariants, "ReturnTopModelAsLastElement", false));
    for r = refs(:)'
        d = fullfile(cache, "slprj", "sim", r);
        if isfolder(d), rmdir(d, "s"); end
        f = fullfile(cache, r + ".slxc");
        if isfile(f), delete(f); end
    end
end

function s = typeSignature(x)
    % field names, classes and sizes of p, recursively: a Rapid Accelerator
    % target only accepts a p of the type it was built with, so a change in
    % p's structure (a new or removed field, string / char) needs a rebuild
    % even when compileSignature is unchanged
    if isstruct(x)
        f = string(fieldnames(x))';
        s = "struct" + mat2str(size(x)) + "{";
        if isscalar(x)
            for n = f, s = s + n + ":" + typeSignature(x.(n)) + ";"; end
        else
            s = s + strjoin(f, ",");
        end
        s = s + "}";
    else
        s = string(class(x)) + mat2str(size(x));
    end
end

function s = modelStamp()
    % newest modification time of the model files (top, controllers, assets)
    root = currentProject().RootFolder;
    d = dir(fullfile(root, "models", "**", "*.slx"));
    s = max([d.datenum]);
end

function s = onOff(b)
    if b, s = "on"; else, s = "off"; end
end
