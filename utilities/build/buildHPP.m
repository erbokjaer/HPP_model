function buildHPP(opts)
%BUILDHPP  (Re)build the hierarchical HPP model from the parameters.
%
%   buildHPP()                    rebuild the top models HPP_RMS.slx and
%                                 HPP_EMT.slx (and their networks) for the
%                                 asset counts N in HPP_parameters(), if
%                                 anything they are built from changed; also
%                                 the controller and asset models whose
%                                 builder changed, unless edited by hand
%                                 (then kept, with a warning; see Ownership)
%   buildHPP(Tiers="rms")         only the RMS (or "emt") top model
%   buildHPP(Only="HPPC")         only these controller / asset models
%                                 (controller names or "<type>_asset_<TIER>")
%   buildHPP(Overwrite=true, Only="HPPC")  regenerate them even if edited
%                                 by hand: the edits are DISCARDED (the
%                                 edited file is kept in models/.generated)
%   buildHPP(..., Rebuild=true)   build even when nothing changed (the
%                                 controller / asset models only with All=true
%                                 or Only)
%   buildHPP(All=true)            older option: no longer needed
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
%   ports, modelInterfaces). A skipped build leaves the files as they are, so
%   the Rapid Accelerator target and the referenced models' targets stay
%   valid. After a build the fingerprint is recorded (finding the builder's
%   files takes ~3-15 s per model).
%   Force=true (older option) only works together with Overwrite=true.
%
%   Ownership: the top models are always generated (structure depends on N), so
%   never edit them by hand. The controller and asset models (models/ctrl,
%   models/assets) are generated too: their builders are the source. When a
%   builder changes, the model is regenerated, unless it was edited since
%   it was generated (file hash in the fingerprint): then it is kept and a
%   warning lists the hand edits (modelDiff: blocks, parameters,
%   connections, code, moved blocks) with a link to the Simulink comparison
%   against the model as generated (models/.generated, git-ignored). Capture
%   the edits into the builder (layout: captureLayout), or discard them with
%   Overwrite=true. Keep the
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
        opts.Overwrite (1,1) logical = false   % regenerate controller / asset models even if edited by hand
        opts.Only (1,:) string = strings(1, 0) % only these controller / asset models
        opts.Strict (1,1) logical = false      % error on checkModels findings
        opts.Rebuild (1,1) logical = false     % build even when the fingerprint says unchanged
        opts.Tiers (1,:) string {mustBeMember(opts.Tiers, ["rms", "emt"])} = ["rms", "emt"]   % top models to build
    end
    if opts.Force && ~opts.Overwrite
        error("buildHPP:overwrite", "Force=true would regenerate the controller and asset models from the " + ...
            "builders and overwrite all hand edits. To really overwrite edited models, " + ...
            "say so: buildHPP(Overwrite=true, Only=[...]).");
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
    % the controller / asset models: created if missing, regenerated when
    % their builder changed and they were not edited by hand (Overwrite:
    % also when edited)
    jobs = strings(1, 0);       % a row: a for loop over an empty 0x1 column runs once
    names = ["PLL", "FreqMeter", "HPPC", "WPPC", "SPPC", "BESSC", "WT_ctrl", "PV_ctrl", "BESS_ctrl", ...
             "WT_asset_RMS", "PV_asset_RMS", "BESS_asset_RMS", "WT_asset_EMT", "PV_asset_EMT", "BESS_asset_EMT"];
    named = opts.All || ~isempty(opts.Only);       % Rebuild applies to them only when asked for
    for nm = names
        if ~isempty(opts.Only) && ~any(opts.Only == nm), continue, end
        if contains(nm, "_asset_"), f = fullfile(dirs.assets, nm + ".slx"); else, f = fullfile(dirs.ctrl, nm + ".slx"); end
        if ~isfile(f) || (nm == "PLL" && ~isfile(fullfile(dirs.ctrl, "PLL_asset.slx")))   % buildPllModel: both
            jobs(end+1) = nm; %#ok<AGROW>
            continue
        end
        [same, why] = buildFingerprint("check", nm);
        if same && ~(opts.Rebuild && named)
            if opts.Overwrite && ~isempty(opts.Only)
                fprintf("Kept %s.slx: its builder is unchanged since it was generated (Rebuild=true " + ...
                    "regenerates it)\n", nm);
            end
            continue
        end
        if same, why = "Rebuild=true"; end
        [edited, copy] = buildFingerprint("edited", nm);
        summary = "no copy of the generated model to compare with";
        if edited && copy ~= ""
            [summary, nDiff] = modelDiff(copy, f);
            edited = nDiff > 0;                         % re-saved without changes: not edited
        end
        if ~edited
            fprintf("%s.slx: regenerated (%s)\n", nm, why);
            jobs(end+1) = nm; %#ok<AGROW>
            continue
        end
        details = sprintf("\n    - %s", summary);
        if copy ~= ""
            details = details + sprintf("\n    <a href=""matlab:visdiff('%s', '%s')"">Compare</a> " + ...
                "(as generated vs now)", copy, f);
        end
        if opts.Overwrite
            backup = fullfile(root, "models", ".generated", nm + "_discarded_" + ...
                string(datetime("now", "Format", "yyyyMMdd_HHmmss")) + ".slx");
            copyfile(f, backup);
            warning("buildHPP:overwriting", "Overwriting %s.slx (%s); hand edits discarded:%s\n    " + ...
                "The edited file is kept in %s", nm, why, details, backup);
            jobs(end+1) = nm; %#ok<AGROW>
        else
            warning("buildHPP:edited", "Kept %s.slx: its builder changed (%s), but the model was edited " + ...
                "since it was generated:%s\n    Capture the edits into the builder (%s), or discard " + ...
                "them: buildHPP(Overwrite=true, Only=""%s"")", nm, why, details, ...
                builderName(nm), nm);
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

function b = builderName(nm)
    switch nm
        case "PLL",       b = "buildPllModel";
        case "FreqMeter", b = "buildFreqMeterModel";
        case "HPPC",      b = "buildHppcCtrl";
        case "WT_ctrl",   b = "buildWTCtrlType4A";
        case {"WPPC", "SPPC", "BESSC"}, b = "buildPlantCtrlRepc";
        case {"PV_ctrl", "BESS_ctrl"},  b = "buildReecCtrl";
        otherwise,        b = "buildAsset";
    end
end
