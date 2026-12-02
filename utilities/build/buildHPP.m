function buildHPP(opts)
%BUILDHPP  (Re)build the hierarchical HPP model from the parameters.
%
%   buildHPP()                    rebuild the top model HPP.slx for the
%                                 asset counts N in HPP_parameters(), if
%                                 anything it is built from changed
%   buildHPP(All=true)            also create controller and asset models
%                                 that do not exist yet, from the templates;
%                                 existing ones are never touched
%   buildHPP(All=true, Overwrite=true, Only="HPPC")  regenerate the named
%                                 models from their templates: OVERWRITES
%                                 them, including all hand edits (controller
%                                 names or "<type>_asset"; without Only: all)
%   buildHPP(..., Rebuild=true)   build even when nothing changed
%   buildHPP(..., Strict=true)    stop if checkModels finds a problem in the
%                                 controller / asset models (default: warn)
%   Progress: one line per model in the Command Window, with an estimate
%   of the time left.
%
%   Unchanged models are not rebuilt (buildFingerprint): each generated
%   model has a fingerprint of its builder code, the layout files it reads
%   and (HPP.slx) the default parameters, in models/build_fingerprints.json.
%   HPP.slx is rebuilt only when its own sources changed, not when a
%   controller or asset model changed (HPP.slx refers to them by name and
%   ports, modelInterfaces); Overwrite regenerates only the named models
%   whose builder changed. A skipped build leaves the files as they are, so
%   the Rapid Accelerator target and the referenced models' targets stay
%   valid. After a build the fingerprint is recorded (finding the builder's
%   files takes ~3-15 s per model).
%   Force=true (older option) only works together with Overwrite=true.
%
%   Ownership: HPP.slx is always generated (its structure depends on N), so
%   never edit it by hand. The controller and asset models (models/ctrl,
%   models/assets) are the source: develop them in the Simulink editor. The
%   templates in this file only create models that are missing. Keep the
%   port names and order (modelInterfaces.m; HPP.slx connects by port), and
%   in block parameters that use par / ap only + - * / and field access
%   (compute anything else in params/controllerParameters.m). checkModels
%   checks both and runs at the start of buildHPP and of Rapid Accelerator
%   builds.
%
%   Structure (see docs/design.md):
%     models/HPP.slx                 top model: HPPC, plant controllers,
%                                    N asset instances per type, POC, delays
%     models/ctrl/<name>.slx         7 controllers, each a future DLL:
%                                    HPPC, WPPC, SPPC, BESSC, WT_ctrl,
%                                    PV_ctrl, BESS_ctrl
%     models/assets/<type>_asset.slx asset plant models; each contains one
%                                    asset controller instance
%
%   Each controller: inports -> a block diagram of its control structure
%   (areas per function; MATLAB Function blocks only for logic such as
%   dispatch and current limits) -> outports, all double, per unit on its
%   own base; tunable parameters are the model argument "par"; sample time
%   "Ts". Defaults for both come from HPP_parameters() via the model
%   workspace. Layouts: docs/layout_rules.md (templates in models/layout,
%   captureLayout / applyLayout, or coded in this file).
%
%   Changing N (p.wt.N, p.pv.N, p.bess.N) requires rerunning buildHPP.
%
%   The Network block holds both network models as variants (nodal solver
%   and Simscape Electrical); the active one is chosen per run, see runCase
%   (Network option) and p.net.solverType.
%
% Files (utilities/build): buildHPP.m is the entry point (options, order);
% each builder it calls is a file of its own with its local helpers
% (buildTop, buildPllModel, buildFreqMeterModel, buildHppcCtrl,
% buildPlantCtrlRepc, buildWTCtrlType4A, buildReecCtrl, buildAsset);
% helpers shared by several builders are in utilities/build/private; the
% layout tools (captureLayout, applyLayout, signalEdges, countCrossings)
% and modelInterfaces are next to them.
    arguments
        opts.All (1,1) logical = false
        opts.Force (1,1) logical = false       % older option: needs Overwrite=true
        opts.Overwrite (1,1) logical = false   % regenerate existing controller / asset models
        opts.Only (1,:) string = strings(1, 0) % with All: create / regenerate only these models
        opts.Strict (1,1) logical = false      % error on checkModels findings
        opts.Rebuild (1,1) logical = false     % build even when the fingerprint says unchanged
    end
    if opts.Force && ~opts.Overwrite
        error("buildHPP:overwrite", "Force=true would regenerate the controller and asset models from the " + ...
            "templates and overwrite all hand edits. The models are the source now; to really overwrite, " + ...
            "say so: buildHPP(All=true, Overwrite=true, Only=[...]).");
    end
    if opts.Overwrite && ~opts.All
        error("buildHPP:overwriteAll", "Overwrite=true applies to the controller and asset models; use it " + ...
            "with All=true, e.g. buildHPP(All=true, Overwrite=true, Only=""HPPC"").");
    end

    root = currentProject().RootFolder;
    dirs.ctrl   = fullfile(root, "models", "ctrl");
    dirs.assets = fullfile(root, "models", "assets");
    dirs.top    = fullfile(root, "models");
    for d = [dirs.ctrl, dirs.assets]
        if ~isfolder(d), mkdir(d); end
    end

    p = HPP_parameters();
    % rebuilding a model that exists on the path warns about "shadowing"
    ws0 = warning("off", "Simulink:Engine:MdlFileShadowing");
    restoreWarn = onCleanup(@() warning(ws0));

    % what to build, in order: PLL and FreqMeter first (referenced by the
    % asset controllers and the plant / HPP subsystems), controllers before
    % assets (assets reference the asset controllers), the top model last;
    % created if missing, then maintained in Simulink (Overwrite: rebuilt)
    jobs = strings(1, 0);       % a row: a for loop over an empty 0x1 column runs once
    if opts.All
        names = ["PLL", "FreqMeter", "HPPC", "WPPC", "SPPC", "BESSC", "WT_ctrl", "PV_ctrl", "BESS_ctrl", ...
                 "WT_asset", "PV_asset", "BESS_asset"];
        for nm = names
            if ~isempty(opts.Only) && ~any(opts.Only == nm), continue, end
            if endsWith(nm, "_asset"), f = fullfile(dirs.assets, nm + ".slx"); else, f = fullfile(dirs.ctrl, nm + ".slx"); end
            missing = ~isfile(f) || (nm == "PLL" && ~isfile(fullfile(dirs.ctrl, "PLL_asset.slx")));   % buildPllModel: both
            if missing
                jobs(end+1) = nm; %#ok<AGROW>
            elseif opts.Overwrite
                [same, why] = buildFingerprint("check", nm);
                if same && ~opts.Rebuild
                    fprintf("Kept %s.slx: its builder is unchanged since it was generated (Rebuild=true " + ...
                        "regenerates it, discarding hand edits)\n", nm);
                else
                    if ~opts.Rebuild, fprintf("%s: rebuilt (%s)\n", nm, why); end
                    jobs(end+1) = nm; %#ok<AGROW>
                end
            else
                fprintf("Kept existing %s.slx\n", nm);
            end
        end
    end
    % the generated files, only when their own sources changed (or missing):
    % HPP_Network.slx (the Network, a Subsystem Reference in HPP.slx), then
    % HPP.slx; each is rebuilt without the other
    gen = ["HPP_Network", "HPP"];
    genBuild = false(1, 2);
    for g = 1:2
        genBuild(g) = true;
        if isfile(fullfile(dirs.top, gen(g) + ".slx")) && ~opts.Rebuild
            [same, why] = buildFingerprint("check", gen(g));
            if same
                genBuild(g) = false;
                fprintf("%s.slx is up to date (Rebuild=true builds it anyway).\n", gen(g));
            else
                fprintf("%s.slx: rebuilt (%s)\n", gen(g), why);
            end
        end
    end
    nJobs = numel(jobs) + nnz(genBuild);
    if nJobs == 0, return, end

    % hand edits in the controller / asset models (expressions, ports,
    % fields); ~25 s, so only when something is built
    findings = checkModels(Quiet=true);
    if ~isempty(findings)
        checkModels(Strict=opts.Strict);                % prints the report (and errors with Strict)
        warning("buildHPP:checkModels", "checkModels found %d problem(s) in the controller / asset models " + ...
            "(listed above). Rapid Accelerator will fall back to normal mode until they are fixed.", height(findings));
    end
    % the number of models in the title: the estimate is kept per title
    pr = Progress(sprintf("Building %d HPP model(s)", nJobs), nJobs);
    for nm = jobs
        pr.step(nm);
        switch nm
            case "PLL",       buildPllModel(dirs.ctrl);
            case "FreqMeter", buildFreqMeterModel(dirs.ctrl);
            case "HPPC",      buildHppcCtrl(dirs.ctrl);          % closed-loop P, frequency response
            case "WT_ctrl",   buildWTCtrlType4A(dirs.ctrl);      % IEC 61400-27-1 Type 4A
            case {"WPPC", "SPPC", "BESSC"}
                buildPlantCtrlRepc(nm, dirs.ctrl);               % WECC REPC_A plant controllers
            case {"PV_ctrl", "BESS_ctrl"}
                buildReecCtrl(extractBefore(nm, "_"), dirs.ctrl);   % WECC REEC_B / REEC_C
            otherwise
                buildAsset(extractBefore(nm, "_asset"), dirs.assets);
        end
        buildFingerprint("record", nm);
    end
    if genBuild(1)
        pr.step("HPP_Network (network)");
        closeIfLoaded("HPP");                           % it holds the Network file open
        buildNetworkModel(p, dirs.top);
        buildFingerprint("record", "HPP_Network");
    end
    if genBuild(2)
        pr.step("HPP (top model)");
        buildTop(p, dirs.top);
        buildFingerprint("record", "HPP");
    end
    pr.done();
end
