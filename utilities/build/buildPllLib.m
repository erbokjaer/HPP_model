function buildPllLib()
%BUILDPLLLIB  The built-in PLL of the asset converter control, usable in
%   referenced models with Rapid Accelerator.
%   buildPllLib() writes models/lib/HPP_pll_lib.slx, a library with one
%   block "PLL": the Sinusoidal Measurement (PLL, Three-Phase) of Simscape
%   Electrical (ee_sl_lib), with its library links broken and its eight
%   internal Variant Subsystems replaced by the choices active for the
%   discrete form without input filter and normalisation (the converter
%   control's settings): a Variant Subsystem with "update diagram"
%   activation in a referenced model only builds for Rapid Accelerator
%   with the choices saved in it ("Computed interface information must
%   match saved interface information"). Same algorithm and outputs as the
%   library block (checked by buildPllLib's caller, converterControl
%   tests). The block keeps its mask (F0, Ts, Kp_LF, Ki_LF, ...).
%   Rerun after a MATLAB update.
    root = currentProject().RootFolder;
    folder = fullfile(root, "models", "lib");
    if ~isfolder(folder), mkdir(folder); end
    lib = "HPP_pll_lib";
    closeIfLoaded(lib);
    % 1. a compiled scratch model to learn the active choices
    m = "tmpBuildPllLib";
    closeIfLoaded(m);
    new_system(m);
    src = "ee_sl_lib/Measurements/Sinusoidal Measurement (PLL, Three-Phase)";
    add_block(src, m + "/PLL", "F0", "50", "Ts", "1e-5", "InputFilter", "off", "InputNormalization", "off");
    add_block("simulink/Sources/Constant", m + "/in", "Value", "[1;0;0]", "SampleTime", "1e-5");
    add_line(m, "in/1", "PLL/1");
    for k = 1:3
        add_block("simulink/Sinks/Terminator", m + "/t" + k);  add_line(m, "PLL/" + k, "t" + k + "/1");
    end
    set_param(m, "SolverType", "Fixed-step", "Solver", "FixedStepDiscrete", "FixedStep", "1e-5");
    set_param(m, "SimulationCommand", "update");
    v = string(find_system(m + "/PLL", "LookUnderMasks", "all", "FollowLinks", "on", ...
        "MatchFilter", @Simulink.match.activeVariants, "BlockType", "SubSystem", "Variant", "on"));
    active = strings(size(v));
    for k = 1:numel(v)
        active(k) = string(get_param(v(k), "CompiledActiveChoiceBlock"));
        active(k) = extractAfter(active(k), v(k) + "/");     % the choice's name
    end
    rel = extractAfter(v, m + "/PLL/");
    % 2. in a work model: a copy, links broken, variants replaced (deepest
    % first); then into the library (copying inside a library would link)
    close_system(m, 0);
    w = "tmpBuildPllLibWork";
    closeIfLoaded(w);
    new_system(w);
    add_block(src, w + "/PLL", "F0", "50", "Ts", "1e-5", "InputFilter", "off", "InputNormalization", "off", ...
        "Position", [100 100 220 180]);
    breakLinks(w + "/PLL");
    [~, order] = sort(count(rel, "/"), "descend");
    for k = order(:)'
        vb = w + "/PLL/" + rel(k);
        if getSimulinkBlockHandle(vb) == -1, continue, end     % inside a choice that went
        flattenVariant(vb, active(k));
    end
    left = find_system(w + "/PLL", "LookUnderMasks", "all", "MatchFilter", @Simulink.match.allVariants, ...
        "BlockType", "SubSystem", "Variant", "on");
    assert(isempty(left), "buildPllLib: Variant Subsystems left in the PLL");
    plainMaskInit(w + "/PLL");
    new_system(lib, "Library");
    add_block(w + "/PLL", lib + "/PLL", "Position", [100 100 220 180]);
    close_system(w, 0);
    % the mask's input filter and normalisation options were promoted from
    % the variant blocks that are gone (fixed off)
    mo = Simulink.Mask.get(lib + "/PLL");
    mo.removeParameter("InputFilter");  mo.removeParameter("InputNormalization");
    set_param(lib + "/PLL", "Description", "Sinusoidal Measurement (PLL, Three-Phase) of Simscape Electrical, " + ...
        "without its Variant Subsystems (discrete, no input filter, no normalisation): buildPllLib.");
    f = fullfile(folder, lib + ".slx");
    save_system(lib, f);
    close_system(lib);
    pr = currentProject;
    if isempty(findFile(pr, folder)), addFolderIncludingChildFiles(pr, folder); end
    if ~any(string({pr.ProjectPath.File}) == folder), addPath(pr, folder); end
    registerInProject(f);
    fprintf("Wrote %s\n", f);
end

function plainMaskInit(b)
    % mask initialization without the calls that refresh or choose
    % variants at compile time (ee.mask.refreshVariants inside
    % initializeIntegrator / initializeIntegratorWrappedState, the active
    % choice of the low-pass filter's initialization): in a referenced
    % model they change the model while it compiles. The same results as
    % those functions for the discrete form (timeDomain, the limits).
    x = string(find_system(b, "LookUnderMasks", "all"));
    for k = 1:numel(x)
        mo = Simulink.Mask.get(x(k));
        if isempty(mo) || isempty(mo.Initialization), continue, end
        t = string(mo.Initialization);
        t = regexprep(t, "\[timeDomain,antiwindupUpperLimit,antiwindupLowerLimit,windupUpperLimit,windupLowerLimit\]\s*=\s*" + ...
            "ee\.mask\.initializeIntegrator\(gcb,LimitType,B,A,Ts\);", ...
            "timeDomain = 'Discrete';" + newline + ...
            "if LimitType == 1, antiwindupUpperLimit = B; antiwindupLowerLimit = A; windupUpperLimit = inf; windupLowerLimit = -inf;" + newline + ...
            "else, antiwindupUpperLimit = inf; antiwindupLowerLimit = -inf; windupUpperLimit = B; windupLowerLimit = A; end");
        t = regexprep(t, "timeDomain\s*=\s*ee\.mask\.initializeIntegratorWrappedState\([^)]*\);", "timeDomain = 'Discrete';");
        t = regexprep(t, "ee\.mask\.callbackPopupInitialization\(gcb\);", "");
        mo.Initialization = char(t);
        assert(~contains(t, ["refreshVariants", "initializeIntegrator", "callbackPopup"]), ...
            "buildPllLib: variant code left in the mask of %s", x(k));
    end
end

function breakLinks(b)
    % break the link of b and of every linked block inside, top down
    set_param(b, "LinkStatus", "none");
    while true
        L = find_system(b, "LookUnderMasks", "all", "FollowLinks", "on", "MatchFilter", @Simulink.match.allVariants, ...
            "LinkStatus", "resolved");
        L = string(L(~strcmp(L, b)));
        if isempty(L), break, end
        [~, i] = min(count(L, "/"));
        set_param(L(i), "LinkStatus", "none");
    end
end

function flattenVariant(vb, choice)
    % replace the Variant Subsystem vb by its choice block, same name, place
    % and connections
    parent = string(get_param(vb, "Parent"));  name = string(get_param(vb, "Name"));
    pos = get_param(vb, "Position");
    pc = get_param(vb, "PortConnectivity");  ph = get_param(vb, "PortHandles");
    nIn = numel(ph.Inport);  nOut = numel(ph.Outport);
    srcs = cell(1, nIn);  dsts = cell(1, nOut);
    for k = 1:nIn
        srcs{k} = [pc(k).SrcBlock, pc(k).SrcPort];
    end
    for k = 1:nOut
        q = pc(nIn + k);  dsts{k} = [q.DstBlock(:), q.DstPort(:)];
    end
    lh = get_param(vb, "LineHandles");
    h = [lh.Inport, lh.Outport];  h = h(h > 0);
    if ~isempty(h), delete_line(h); end
    tmp = parent + "/" + name + " (flat)";
    add_block(vb + "/" + choice, tmp, "Position", pos);
    try, set_param(tmp, "VariantControl", ""); catch, end
    % the variant block's mask (its parameters are used inside the choice)
    m0 = Simulink.Mask.get(vb);
    if ~isempty(m0)
        if ~isempty(Simulink.Mask.get(tmp)), Simulink.Mask.get(tmp).delete; end
        mn = Simulink.Mask.create(tmp);
        mn.copy(m0);
        % its initialization addresses blocks inside the choice: now one level up
        mn.Initialization = strrep(mn.Initialization, char(choice) + "/", "");
        % (the reset configuration of the integrator inside the choice is
        % already in the copied blocks; the call addresses the old path)
        mn.Initialization = regexprep(mn.Initialization, "ee\.mask\.initializeIntegratorReset\([^)]*\);", "");
        for p = m0.Parameters
            if p.Type ~= "promote"
                try, set_param(tmp, p.Name, get_param(vb, p.Name)); catch, end
            end
        end
    end
    delete_block(vb);
    set_param(tmp, "Name", name);
    nb = parent + "/" + name;  nph = get_param(nb, "PortHandles");
    for k = 1:nIn
        s = srcs{k};
        if isempty(s) || s(1) <= 0, continue, end
        sph = get_param(s(1), "PortHandles");
        add_line(parent, sph.Outport(s(2) + 1), nph.Inport(k));
    end
    for k = 1:nOut
        d = dsts{k};
        for r = 1:size(d, 1)
            dph = get_param(d(r, 1), "PortHandles");
            add_line(parent, nph.Outport(k), dph.Inport(d(r, 2) + 1));
        end
    end
end
