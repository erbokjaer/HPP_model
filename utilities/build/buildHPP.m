function buildHPP(opts)
%BUILDHPP  (Re)build the hierarchical HPP model from the parameters.
%
%   buildHPP()                    rebuild the top models HPP_RMS.slx and
%                                 HPP_EMT.slx (and their networks) for the
%                                 asset counts N in HPP_parameters(), if
%                                 anything they are built from changed
%   buildHPP(Tiers="rms")         only the RMS (or "emt") top model
%   buildHPP(All=true)            also create controller and asset models
%                                 that do not exist yet, from the templates;
%                                 existing ones are never touched
%   buildHPP(All=true, Overwrite=true, Only="HPPC")  regenerate the named
%                                 models from their templates: OVERWRITES
%                                 them, including all hand edits (controller
%                                 names or "<type>_asset_<TIER>"; without
%                                 Only: all)
%   buildHPP(..., Rebuild=true)   build even when nothing changed
%   buildHPP(..., Strict=true)    stop if checkModels finds a problem in the
%                                 controller / asset models (default: warn)
%   Progress: one line per model in the Command Window, with an estimate
%   of the time left.
%
%   Unchanged models are not rebuilt (buildFingerprint): each generated
%   model has a fingerprint of its builder code, the layout files it reads
%   and (the top models) the default parameters, in models/build_fingerprints.json.
%   The top models are rebuilt only when their own sources changed, not when a
%   controller or asset model changed (they refer to them by name and
%   ports, modelInterfaces); Overwrite regenerates only the named models
%   whose builder changed. A skipped build leaves the files as they are, so
%   the Rapid Accelerator target and the referenced models' targets stay
%   valid. After a build the fingerprint is recorded (finding the builder's
%   files takes ~3-15 s per model).
%   Force=true (older option) only works together with Overwrite=true.
%
%   Ownership: the top models are always generated (structure depends on N), so
%   never edit them by hand. The controller and asset models (models/ctrl,
%   models/assets) are the source: develop them in the Simulink editor. The
%   templates in this file only create models that are missing. Keep the
%   port names and order (modelInterfaces.m; the top models connect by port), and
%   in block parameters that use par / ap only + - * / and field access
%   (compute anything else in params/controllerParameters.m). checkModels
%   checks both and runs at the start of buildHPP and of Rapid Accelerator
%   builds.
%
%   Structure (see docs/design.md):
%     models/HPP_<TIER>.slx          top models (RMS, EMT): HPPC, plant
%                                    controllers, N asset instances per
%                                    type, delays; the same controllers
%     models/network/HPP_Network_<TIER>.slx  their networks (RMS: nodal
%                                    or Simscape phasor; EMT: Simscape EMT)
%     models/ctrl/<name>.slx         7 controllers, each a future DLL:
%                                    HPPC, WPPC, SPPC, BESSC, WT_ctrl,
%                                    PV_ctrl, BESS_ctrl
%     models/assets/<type>_asset_<TIER>.slx  asset plant models; each
%                                    contains one asset controller instance
%                                    (RMS: injection along V; EMT: converter
%                                    control)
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
%   The RMS tier's Network block holds both network models as variants
%   (nodal solver and Simscape phasor); the active one is chosen per run,
%   see runCase (Network option) and p.net.solverType. The tier is
%   p.sim.tier (runCase / runSweep option Tier).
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
        opts.Tiers (1,:) string {mustBeMember(opts.Tiers, ["rms", "emt"])} = ["rms", "emt"]   % top models to build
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
    dirs.network = fullfile(root, "models", "network");
    for d = [dirs.ctrl, dirs.assets, dirs.network]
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
                 "WT_asset_RMS", "PV_asset_RMS", "BESS_asset_RMS", "WT_asset_EMT", "PV_asset_EMT", "BESS_asset_EMT"];
        for nm = names
            if ~isempty(opts.Only) && ~any(opts.Only == nm), continue, end
            if contains(nm, "_asset_"), f = fullfile(dirs.assets, nm + ".slx"); else, f = fullfile(dirs.ctrl, nm + ".slx"); end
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
    % per tier HPP_Network_<TIER>.slx (the Network, a Subsystem Reference
    % in the top model), then HPP_<TIER>.slx; each is rebuilt without the
    % other
    tiers = unique(opts.Tiers, "stable");
    gen = reshape(["HPP_Network_"; "HPP_"] + upper(tiers), 1, []);
    genBuild = false(1, numel(gen));
    for g = 1:numel(gen)
        genBuild(g) = true;
        if startsWith(gen(g), "HPP_Network_"), d = dirs.network; else, d = dirs.top; end
        if isfile(fullfile(d, gen(g) + ".slx")) && ~opts.Rebuild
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
                buildAsset(extractBefore(nm, "_asset"), dirs.assets, lower(extractAfter(nm, "_asset_")));
        end
        buildFingerprint("record", nm);
    end
    for g = find(genBuild)
        tier = lower(extractAfter(gen(g), strlength(gen(g)) - 3));
        if startsWith(gen(g), "HPP_Network_")
            pr.step(gen(g) + " (network)");
            closeIfLoaded(topModel(tier));              % it holds the Network file open
            buildNetworkModel(p, dirs.network, tier);
        else
            pr.step(gen(g) + " (top model)");
            buildTop(p, dirs.top, tier);
        end
        buildFingerprint("record", gen(g));
    end
    pr.done();
end
