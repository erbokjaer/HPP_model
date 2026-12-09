function buildNetworkModel(p, folder, tier)
%BUILDNETWORKMODEL  Build models/network/HPP_Network_<TIER>.slx, the Network of
%   HPP_<TIER>.slx as a subsystem file (Subsystem Reference, block
%   "Network"): the network model with the grid source. The grid frequency
%   model (imposed or swing equation, the grid source's angle) belongs to
%   the ideal grid source: in the nodal network next to the solver, in the
%   Simscape network inside the grid source's Ideal choice (the machine
%   has its own speed).
%     RMS: Variant Subsystem nodal / Simscape phasor (HPP_network); the
%          Simscape converter is a current source of the asset's current
%          (i_mag, i_ang) through L2
%     EMT: Simscape EMT only; the converter is the average-value VSC with
%          LCL filter driven by the asset's modulation m_abc
%   In: 1-3 current injections per plant; out: 1 network bus, 2 POC bus,
%   3 system frequency f [pu].
%   A file of its own so it is rebuilt only when its own sources change
%   (buildHPP, buildFingerprint), not with every top-model build. It is
%   compiled as part of the top model (not a referenced model): its blocks
%   use that model's workspace (HPP_Tnet, HPP_f0, HPP_network, ...) and p,
%   and the block paths stay HPP_<TIER>/Network/... It cannot be simulated
%   on its own.
    tier = string(tier);
    m = "HPP_Network_" + upper(tier);
    closeIfLoaded(m);
    new_system(m, "Subsystem");
    buildNetworkBlock(m, p, tier);
    % saved without the preview thumbnail (as HPP.slx, buildTop)
    thumb = get_param(0, "SaveSLXThumbnail");
    set_param(0, "SaveSLXThumbnail", "off");
    restoreThumb = onCleanup(@() set_param(0, "SaveSLXThumbnail", thumb));
    f = fullfile(folder, m + ".slx");
    save_system(m, f);
    clear restoreThumb
    registerInProject(f);
end

function buildNetwork(sys)
    % Masked subsystem: positive-sequence phasor network (collector
    % system, transformers, grid), solved as V = Z*I every step in one
    % MATLAB Function block. Mask parameter "net" = p.net.solver
    % (networkSolverData). In: current injections per plant (buses,
    % system pu). Out: 1 network bus to the plants (V_re, V_im of all
    % asset terminals one step old, P_plant / Q_plant [W / var] per plant
    % into the busbar, V_bus [pu], grid frequency f [pu]); 2 POC bus
    % (P_poc [W], Q_poc [var], V_poc [pu]), power into the grid.
    % Layout as the controllers (rowChain): injections and grid source |
    % network solution | output buses, signals passed with Goto/From.
    newSubsystem(sys);
    cm.ref  = ["I_re_wpp", "I_im_wpp", "I_re_spp", "I_im_spp", "I_re_bess", "I_im_bess", "I_re", "I_im", "E"];
    cm.meas = ["V_re", "V_im", "v_re", "v_im", "i_re", "i_im", "V_bus", "V_poc", "P_plant", "Q_plant", ...
               "P_poc", "Q_poc", "P_plant_pu", "Q_plant_pu", "P_poc_pu", "Q_poc_pu", ...
               "V_bus_re", "V_bus_im", "V_poc_re", "V_poc_im", "theta", "f_sys"];

    % ---- current injections (system pu) and grid source voltage ----
    tags = ["wpp", "spp", "bess"];
    for i = 1:3
        add_block("simulink/Sources/In1", sys + "/I " + tags(i), "Port", num2str(i), "Position", [0 0 30 14]);
        add_block("simulink/Signal Routing/Bus Selector", sys + "/I sel " + tags(i), ...
            "Position", [0 0 6 60], "ShowName", "off");
    end
    add_block("simulink/Signal Routing/Mux", sys + "/I_re all", "Inputs", "3", "Position", [0 0 6 90]);
    add_block("simulink/Signal Routing/Mux", sys + "/I_im all", "Inputs", "3", "Position", [0 0 6 90]);
    add_block("simulink/Sources/Constant", sys + "/E0", "Value", "net.E", "Position", [0 0 50 24]);
    add_block("simulink/Sources/Step", sys + "/dip start", "Time", "p.grid.dip.t0", ...
        "Before", "0", "After", "p.grid.dip.depth", "SampleTime", "0", "Position", [0 0 30 30]);
    add_block("simulink/Sources/Step", sys + "/dip end", "Time", "p.grid.dip.t0 + p.grid.dip.dur", ...
        "Before", "0", "After", "p.grid.dip.depth", "SampleTime", "0", "Position", [0 0 30 30]);
    nb(sys, "sum", "E grid", "Inputs", "+-+");
    set_param(sys + "/E grid", "Position", [0 0 30 170]);
    rows = cell(0, 1);
    for i = 1:3
        rows{end+1, 1} = [stg("I " + tags(i), 0), stg("I sel " + tags(i), 1, {}, {2, "I_im_" + tags(i)}), ...
                          stg(">I_re_" + tags(i))]; %#ok<AGROW>
    end
    rows = [rows
        {[stg("@I_re_wpp", 0), stg("I_re all", 1, {2, "@I_re_spp"; 3, "@I_re_bess"}), stg(">I_re")]}
        {[stg("@I_im_wpp", 0), stg("I_im all", 1, {2, "@I_im_spp"; 3, "@I_im_bess"}), stg(">I_im")]}
        {[stg("E0", 0), stg("E grid", 1, {2, "dip start"; 3, "dip end"}), stg(">E")]}];
    % bus selectors need their elements before rowChain sizes the rows
    for i = 1:3
        set_param(sys + "/I sel " + tags(i), "OutputSignals", "I_re,I_im");
    end
    [~, hIn, rIn] = ctrlSection(sys, "Current injections and grid source (dip)", rows, 40, 20, cm, areaColor("interface"));

    % ---- network solution ----
    outs = ["V_re", "V_im", "P_plant", "Q_plant", "V_bus", "P_poc", "Q_poc", "V_poc", ...
            "V_bus_re", "V_bus_im", "V_poc_re", "V_poc_im"];
    body = [
        "% numeric network data come in as (tunable) inputs; net holds the structure"
        "Z  = complex(Zre, Zim);"
        "nA = numel(I_re);"
        "n  = size(Z, 1);"
        "Zg = complex(Zg_ri(1), Zg_ri(2));"
        "I = complex(zeros(n, 1), zeros(n, 1));"
        "I(1:nA) = complex(I_re(:), I_im(:));"
        "Ec = E * exp(1i * theta);                 % grid source, rotated by the grid angle (Grid frequency)"
        "I(net.poc) = I(net.poc) + Ec / Zg;        % grid Norton source at the POC (E: grid voltage, incl. dips)"
        "V = Z * I;"
        "V_re = real(V(1:nA));"
        "V_im = imag(V(1:nA));"
        "% power each plant delivers into its connection bus (HPP busbar or"
        "% POC; its measurement point): flows of its plant branches at that"
        "% end, incl. the shunts there (charging, the export's reactor)"
        "Vb = V(net.bus);"
        "Vt = V(net.brTo);"
        "Ibr = (V(net.brFrom) - Vt) ./ complex(brZre, brZim) - complex(brG, brB) .* Vt;"
        "Sbr = Vt .* conj(Ibr);"
        "P_plant = zeros(3, 1);  Q_plant = zeros(3, 1);"
        "for j = 1:numel(Sbr)"
        "    P_plant(net.brPlant(j)) = P_plant(net.brPlant(j)) + real(Sbr(j));"
        "    Q_plant(net.brPlant(j)) = Q_plant(net.brPlant(j)) + imag(Sbr(j));"
        "end"
        "V_bus = abs(Vb);"
        "Vp = V(net.poc);"
        "Spoc = Vp * conj((Vp - Ec) / Zg);         % power into the grid"
        "P_poc = real(Spoc);  Q_poc = imag(Spoc);  V_poc = abs(Vp);"
        "% busbar and POC voltage phasors for the frequency measurement (PLLs)"
        "V_bus_re = real(Vb);  V_bus_im = imag(Vb);"
        "V_poc_re = real(Vp);  V_poc_im = imag(Vp);"];
    ins = ["I_re", "I_im", "E", "Zre", "Zim", "Zg_ri", "brZre", "brZim", "brB", "brG", "theta"];
    addMatlabFunction(sys + "/solve", "solve", ins, outs, body, "net", [0 0 160 360]);
    % the grid frequency and the grid source's angle (imposed or swing
    % equation, driven by P_poc one step old)
    buildGridFrequency(sys + "/Grid frequency");
    set_param(sys + "/Grid frequency", "Position", [0 0 160 90]);
    % the structure (node indices) stays fixed at compile time; the numbers
    % (impedances, charging, grid) are tunable constants, so grid strength,
    % cable and transformer data change without recompiling
    d = sfroot().find("-isa", "Stateflow.EMChart", "Path", char(sys + "/solve")).find("-isa", "Stateflow.Data", "Name", "net");
    d.Tunable = false;
    vals = ["net.Zre", "net.Zim", "[net.Zg_re, net.Zg_im]", "net.brZre", "net.brZim", "net.brB", "net.brG"];
    for j = 1:7
        kc(sys, ins(3 + j), vals(j));
    end
    outTags = ["V_re", "V_im", "P_plant_pu", "Q_plant_pu", "V_bus", "P_poc_pu", "Q_poc_pu", "V_poc", ...
               "V_bus_re", "V_bus_im", "V_poc_re", "V_poc_im"];
    outsS = [num2cell((2:12)'), num2cell(outTags(2:12)')];
    sidesS = [{2, "@I_im"; 3, "@E"}; num2cell((4:10)'), num2cell(ins(4:10)'); {11, "@theta"}];
    rowsS = {[stg("@I_re", 0), stg("solve", 1, sidesS, outsS), stg(">" + outTags(1))]
             [stg("@P_poc", 0), stg("Grid frequency", 1, {}, {2, "theta"}), stg(">f_sys")]};
    [~, hS, rS] = ctrlSection(sys, "Network solution, V = Z (I_inj + I_grid), grid frequency", rowsS, rIn + 90, 20, cm, areaColor("asset"));

    % ---- output buses: terminal voltages one step old (generator "PLL";
    %      avoids an algebraic loop), powers from system pu to W / var ----
    add_block("simulink/Discrete/Memory", sys + "/v_re prev", "InitialCondition", "ones(net.nA,1)", "Position", [0 0 30 30]);
    add_block("simulink/Discrete/Memory", sys + "/v_im prev", "InitialCondition", "zeros(net.nA,1)", "Position", [0 0 30 30]);
    % the measurement for the assets' converter control, as from the
    % Simscape network's converter models: v = the terminal voltage (above),
    % i = the injected current, one step old
    for x = ["i_re", "i_im"]
        add_block("simulink/Discrete/Memory", sys + "/" + x + " prev", "InitialCondition", "zeros(net.nA,1)", "Position", [0 0 30 30]);
    end
    for s = ["P_plant", "Q_plant", "P_poc", "Q_poc"]
        nb(sys, "gain", s + " to SI", "Gain", "net.Sb");
    end
    add_block("simulink/Signal Routing/Bus Creator", sys + "/network bus", "Inputs", "10", "Position", [0 0 6 500]);
    add_block("simulink/Signal Routing/Bus Creator", sys + "/POC bus", "Inputs", "5", "Position", [0 0 6 250]);
    add_block("simulink/Sinks/Out1", sys + "/network", "Port", "1", "Position", [0 0 30 14]);
    add_block("simulink/Sinks/Out1", sys + "/POC meas", "Port", "2", "Position", [0 0 30 14]);
    add_block("simulink/Sinks/Out1", sys + "/f sys", "Port", "3", "Position", [0 0 30 14]);
    rowsO = {
        [stg("@f_sys", 0), stg("f sys")]
        [stg("@V_im", 0), stg("v_im prev"), stg(">v_im")]
        [stg("@P_plant_pu", 0), stg("P_plant to SI"), stg(">P_plant")]
        [stg("@Q_plant_pu", 0), stg("Q_plant to SI"), stg(">Q_plant")]
        [stg("@I_re", 0), stg("i_re prev"), stg(">i_re")]
        [stg("@I_im", 0), stg("i_im prev"), stg(">i_im")]
        [stg("@V_re", 0), stg("v_re prev"), stg("network bus", 1, {2, "@v_im"; 3, "@P_plant"; 4, "@Q_plant"; ...
         5, "@V_bus"; 6, "@f_sys"; 7, "@V_bus_re"; 8, "@V_bus_im"; 9, "@i_re"; 10, "@i_im"}), stg("network")]
        [stg("@P_poc_pu", 0), stg("P_poc to SI"), stg(">P_poc")]
        [stg("@Q_poc_pu", 0), stg("Q_poc to SI"), stg(">Q_poc")]
        [stg("@P_poc", 0), stg("POC bus", 1, {2, "@Q_poc"; 3, "@V_poc"; 4, "@V_poc_re"; 5, "@V_poc_im"}), stg("POC meas")]};
    [~, hO] = ctrlSection(sys, "Output buses (V one step old, powers in W and var)", rowsO, rS + 90, 20, cm, areaColor("interface"));
    % bus element names come from the names of the lines into the creators
    nameInputs(sys + "/network bus", netBusElements());
    nameInputs(sys + "/POC bus", ["P_poc", "Q_poc", "V_poc", "V_poc_re", "V_poc_im"]);
    alignColumns(hIn, hS, hO);

    mk = Simulink.Mask.create(sys);
    mk.addParameter("Name", "net", "Prompt", "Network solver data", "Value", "p.net.solver", ...
        "Evaluate", "on", "Tunable", "on");   % tunable: the numeric network data (constants) change without recompiling
    mk.Description = "Positive-sequence phasor network (collector system, transformers, grid). " + ...
        "Solves V = Z*I each step. Data from networkSolverData(p).";
end

function buildNetworkVariants(sys, p)
    % RMS tier: Variant Subsystem "Network" with the two network models as choices:
    %   Nodal    (HPP_network == 1): nodal solver Z = inv(Y), fast
    %   Simscape (HPP_network == 2): Simscape Electrical, phasor mode
    % Both have the same ports. The variant control variable HPP_network is
    % set per run by runCase (networkCode(p.net.solverType)); the default for
    % runs from the editor is in the model workspace. Activation at update
    % diagram: the inactive choice is not compiled.
    add_block("simulink/Ports & Subsystems/Variant Subsystem", sys);
    for b = string(find_system(sys, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "Type", "Block"))'
        if b ~= sys, delete_block(b); end
    end
    L = find_system(sys, "SearchDepth", 1, "FindAll", "on", "Type", "line");
    if ~isempty(L), delete_line(L); end
    buildNetwork(sys + "/Nodal");
    buildNetworkSimscape(sys + "/Simscape", p, "rms");
    set_param(sys + "/Nodal", "VariantControl", "HPP_network == 1", "Position", [200 50 400 250]);
    set_param(sys + "/Simscape", "VariantControl", "HPP_network == 2", "Position", [200 300 400 500]);
    tags = ["wpp", "spp", "bess"];
    for i = 1:3
        add_block("simulink/Sources/In1", sys + "/I " + tags(i), "Port", num2str(i), "Position", [40 40*i 70 40*i+14]);
    end
    add_block("simulink/Sinks/Out1", sys + "/network", "Port", "1", "Position", [520 60 550 74]);
    add_block("simulink/Sinks/Out1", sys + "/POC meas", "Port", "2", "Position", [520 120 550 134]);
    add_block("simulink/Sinks/Out1", sys + "/f sys", "Port", "3", "Position", [520 180 550 194]);
    set_param(sys, "VariantActivationTime", "update diagram", "Description", ...
        "Network model (RMS tier), chosen per run: Nodal (HPP_network = 1, fast nodal solver) or Simscape " + ...
        "(HPP_network = 2, Simscape Electrical, phasor mode). See runCase, option Network.");
end

% ---------------------------------------------------------------------

function buildNetworkBlock(sys, p, tier)
    % Network: the network model (RMS: Variant Subsystem nodal / Simscape
    % phasor; EMT: Simscape EMT) with the grid source; the grid frequency
    % model is inside it, with the ideal grid source (nodal: next to the
    % solver; Simscape: in the grid source's Ideal choice).
    % In: 1-3 current injections per plant.
    % Out: 1 network bus (f = system frequency, for the plant meters),
    % 2 POC bus, 3 system frequency f [pu] (from the network model: the
    % grid machine's speed with the synchronous-machine grid source).
    % sys: the root of the subsystem file HPP_Network_<TIER> (buildNetworkModel)
    tags = ["wpp", "spp", "bess"];
    if tier == "emt"
        buildNetworkSimscape(sys + "/Network model", p, "emt");
    else
        buildNetworkVariants(sys + "/Network model", p);
    end
    % layout: network model in the middle; inports level with its inputs,
    % outports level with its outputs
    H = 200;  setPos(sys + "/Network model", [420 40 640 40 + H]);
    yi = @(k) portY(sys + "/Network model", "in", k);
    yo = @(k) portY(sys + "/Network model", "out", k);
    for i = 1:3
        add_block("simulink/Sources/In1", sys + "/I " + tags(i), "Port", num2str(i), ...
            "Position", [200, yi(i) - 7, 230, yi(i) + 7]);
    end
    add_block("simulink/Sinks/Out1", sys + "/network", "Port", "1", "Position", [760, yo(1) - 7, 790, yo(1) + 7]);
    add_block("simulink/Sinks/Out1", sys + "/POC meas", "Port", "2", "Position", [760, yo(2) - 7, 790, yo(2) + 7]);
    add_block("simulink/Sinks/Out1", sys + "/f sys", "Port", "3", "Position", [760, yo(3) - 7, 790, yo(3) + 7]);
    for i = 1:3
        ln(sys, "I " + tags(i) + "/1", sprintf("Network model/%d", i), "I " + tags(i));
    end
    ln(sys, "Network model/1", "network/1", "network");
    ln(sys, "Network model/2", "POC meas/1", "POC meas");
    % f sys: the system frequency (the ideal grid source's Grid frequency,
    % or the grid machine's speed in the Simscape network)
    ln(sys, "Network model/3", "f sys/1", "f");
    if tier == "emt", nm = "Simscape EMT"; else, nm = "nodal or Simscape phasor, chosen per run by HPP_network"; end
    set_param(sys, "Description", upper(tier) + " tier. Network model (" + nm + ") with the grid source " + ...
        "and its grid frequency (imposed or swing equation).");
end

% ---------------------------------------------------------------------

function buildGridFrequency(sys, swing)
    % Grid frequency f [pu] and grid source angle theta [rad] (stage 6), as a
    % loop diagram: imposed (p.grid.fev step + p.grid.fprof profile) or a
    % swing equation of an aggregated system behind the grid impedance
    % (p.grid.sys.swing = 1), driven by a disturbance and the change of
    % P_poc. theta rotates the grid source in the network (frame at f0).
    % Masked atomic subsystem (sample time p.sim.Ts): parameter g = p.grid
    % (tunable). In: P_poc [W] (used one step old). Out: 1 f, 2 theta.
    % The profile holds its last value after its last point (before: 0).
    % swing = false (EMT tier): imposed frequency only, no input; out 1 f,
    % 2 theta (the swing equation is an aggregate RMS model; with inertia
    % in EMT use the synchronous-machine grid source)
    if nargin < 2, swing = true; end
    if ~swing
        gridFrequencyImposed(sys);
        return
    end
    newSubsystem(sys);
    y = 120;
    add_block("simulink/Sources/In1", sys + "/P_poc", "Port", "1");  portAt(sys, "P_poc", [60 y]);
    pb(sys, "udelay", "P_poc[k-1]", [120 y], "InitialCondition", "0");
    add_block("simulink/Sources/Digital Clock", sys + "/t", "SampleTime", "p.sim.Ts", "Position", [20 y+200 60 y+230]);
    gfActivation(box(sys, "active", "t", "active", [200 y+170 300 y+200], "swing equation on (swing = 1) and t >= tStartupEnd"));
    gfChange(box(sys, "HPP change", ["P_poc", "active"], "dPh", [220 y-25 340 y+25], ...
        "dPh = (P_poc - P_hold) / Ssys; P_hold follows P_poc until tStartupEnd (system balanced at tStartupEnd)"));
    gfDisturbance(box(sys, "disturbance", "t", "dPd", [220 y+60 340 y+90], "dP_dist = dist.dP for t >= dist.t0"));
    gfSwing(box(sys, "swing equation", ["dPh", "dPd", "active"], "w", [420 y-20 560 y+90], ...
        "2H dw/dt = Pm + dPh - dP_dist - D w; governor and turbine (Pm); forward Euler from tStartupEnd"));
    pb(sys, "bias", "1 + w", [610 y], "Bias", "1");
    markStartup(sys + "/active", "swing equation on (swing = 1) and t >= tStartupEnd; before tStartupEnd the system frequency is held.");
    markStartup(sys + "/HPP change", "dPh = (P_poc - P_hold) / Ssys; P_hold follows P_poc until tStartupEnd, so the " + ...
        "HPP's ramp-up does not move the frequency (the system is balanced at tStartupEnd).");
    startupNote(sys, [200 y+230], "Swing equation from p.grid.sys.tStartupEnd; the HPP's power is balanced until then.");
    gfImposed(box(sys, "imposed", "t", "f_imp", [420 y+150 560 y+190], "1 + fev.df (t >= fev.t0) + profile(t)"));
    pk(sys, "swing", "g.sys.swing", [610 y+80]);
    pb(sys, "switch", "swing?", [700 y+20], "Criteria", "u2 > Threshold", "Threshold", "0.5");
    gfAngle(box(sys, "grid source angle", ["f", "t"], "theta", [800 y+80 940 y+140], ...
        "th = wrap(th[k-1] + 2 pi f0 (f - 1) Ts); theta = wrap(th + dphi (t >= pjump.t0))"));
    add_block("simulink/Sinks/Out1", sys + "/f", "Port", "1");      portAt(sys, "f", [1000 y+20]);
    add_block("simulink/Sinks/Out1", sys + "/theta", "Port", "2");  portAt(sys, "theta", [1000 y+110]);
    ln(sys, "P_poc/1", "P_poc[k-1]/1");
    ln(sys, "P_poc[k-1]/1", "HPP change/1", "P_poc");
    ln(sys, "t/1", "active/1", "t");  ln(sys, "active/1", "HPP change/2", "active");  ln(sys, "active/1", "swing equation/3");
    ln(sys, "t/1", "disturbance/1");  ln(sys, "t/1", "imposed/1");  ln(sys, "t/1", "grid source angle/2");
    ln(sys, "HPP change/1", "swing equation/1", "dPh");  ln(sys, "disturbance/1", "swing equation/2", "dPd");
    ln(sys, "swing equation/1", "1 + w/1", "w");
    ln(sys, "1 + w/1", "swing?/1");  ln(sys, "swing/1", "swing?/2");  ln(sys, "imposed/1", "swing?/3", "f_imp");
    ln(sys, "swing?/1", "f/1", "f");  ln(sys, "swing?/1", "grid source angle/1");
    ln(sys, "grid source angle/1", "theta/1", "theta");
    set_param(sys, "TreatAsAtomicUnit", "on", "SystemSampleTime", "p.sim.Ts");
    mk = Simulink.Mask.create(sys);
    mk.addParameter("Name", "g", "Prompt", "Grid data", "Value", "p.grid", "Evaluate", "on", "Tunable", "on");
    mk.Description = "Grid frequency [pu] and angle [rad]: imposed (p.grid.fev, p.grid.fprof) or " + ...
        "swing equation (p.grid.sys.swing = 1). See params/gridParameters.m.";
    mk.Display = "disp('grid frequency')";
    set_param(sys, "BackgroundColor", areaColor("interface"));
    gridFrequencyLayouts(sys);
end

function gridFrequencyImposed(sys)
    % the grid frequency of the EMT tier: imposed (p.grid.fev step +
    % p.grid.fprof profile) and the grid source angle; masked atomic
    % subsystem at p.sim.Ts as buildGridFrequency. Out: 1 f, 2 theta.
    newSubsystem(sys);
    y = 120;
    add_block("simulink/Sources/Digital Clock", sys + "/t", "SampleTime", "p.sim.Ts", "Position", [20 y+100 60 y+130]);
    gfImposed(box(sys, "imposed", "t", "f_imp", [160 y-20 300 y+20], "1 + fev.df (t >= fev.t0) + profile(t)"));
    gfAngle(box(sys, "grid source angle", ["f", "t"], "theta", [420 y+60 560 y+120], ...
        "th = wrap(th[k-1] + 2 pi f0 (f - 1) Ts); theta = wrap(th + dphi (t >= pjump.t0))"));
    add_block("simulink/Sinks/Out1", sys + "/f", "Port", "1");      portAt(sys, "f", [640 y]);
    add_block("simulink/Sinks/Out1", sys + "/theta", "Port", "2");  portAt(sys, "theta", [640 y+90]);
    ln(sys, "t/1", "imposed/1", "t");  ln(sys, "t/1", "grid source angle/2");
    ln(sys, "imposed/1", "f/1", "f");  ln(sys, "imposed/1", "grid source angle/1");
    ln(sys, "grid source angle/1", "theta/1", "theta");
    set_param(sys, "TreatAsAtomicUnit", "on", "SystemSampleTime", "p.sim.Ts");
    mk = Simulink.Mask.create(sys);
    mk.addParameter("Name", "g", "Prompt", "Grid data", "Value", "p.grid", "Evaluate", "on", "Tunable", "on");
    mk.Description = "Grid frequency [pu] and angle [rad], imposed (p.grid.fev, p.grid.fprof, p.grid.pjump); " + ...
        "EMT tier: no swing equation (use the synchronous-machine grid source for inertia).";
    mk.Display = "disp('grid frequency (imposed)')";
    set_param(sys, "BackgroundColor", areaColor("interface"));
    d = fullfile(currentProject().RootFolder, "models", "layout", "grid_frequency");
    for lv = ["imposed", "grid source angle"]
        f = fullfile(d, lv + ".json");
        if isfile(f), applyLayout(sys + "/" + lv, f); end
    end
end

function gridFrequencyLayouts(sys)
    % the user's hand layouts (captureLayout, 2026-12-01):
    % models/layout/grid_frequency/<level>.json ("main" for sys itself);
    % state.json for the three state blocks of the swing equation (w, xg,
    % Pm: the same structure)
    d = fullfile(currentProject().RootFolder, "models", "layout", "grid_frequency");
    for f = string({dir(fullfile(d, "*.json")).name})
        lv = extractBefore(f, ".json");
        if lv == "main"
            S = sys;
        elseif lv == "state"
            S = sys + "/swing equation/" + ["w state", "xg state", "Pm state"];
        else
            S = sys + "/" + replace(lv, " - ", "/");
        end
        for x = S
            if getSimulinkBlockHandle(x) == -1, continue, end
            r = applyLayout(x, fullfile(d, f));
            if ~isempty(r.missing) || ~isempty(r.unplaced)
                fprintf("  Grid frequency %s layout: not here: %s; placed by its neighbours: %s\n", lv, ...
                    strjoin(r.missing, ", "), strjoin(r.unplaced, ", "));
            end
        end
    end
end

function gfActivation(s)
    portAt(s, "t", [20 50]);  portAt(s, "active", [400 70]);
    pk(s, "tStartupEnd", "g.sys.tStartupEnd", [60 100]);  pk(s, "swing", "g.sys.swing", [60 160]);  pk(s, "0.5", "0.5", [130 190]);
    pb(s, "rel", "t >= tStartupEnd", [140 60], "Operator", ">=");
    pb(s, "rel", "swing > 0.5", [200 170], "Operator", ">");
    pb(s, "or", "and", [300 70], "Operator", "AND");
    ln(s, "t/1", "t >= tStartupEnd/1");  ln(s, "tStartupEnd/1", "t >= tStartupEnd/2");
    ln(s, "swing/1", "swing > 0.5/1");  ln(s, "0.5/1", "swing > 0.5/2");
    ln(s, "t >= tStartupEnd/1", "and/1");  ln(s, "swing > 0.5/1", "and/2");  ln(s, "and/1", "active/1");
end

function gfChange(s)
    % P_hold = P_hold[k-1] while active, else P_poc (start P_poc); dPh = (P_poc - P_hold) / Ssys
    portAt(s, "P_poc", [20 60]);  portAt(s, "active", [20 160]);  portAt(s, "dPh", [480 60]);
    pb(s, "switch", "hold?", [180 130], "Criteria", "u2 ~= 0");
    pb(s, "delay", "P_hold[k-1]", [180 230], "DelayLength", "1", "InitialConditionSource", "Input port");  flip(s, "P_hold[k-1]");
    pb(s, "sum", "P_poc - P_hold", [290 60], "Inputs", "+-");
    pk(s, "Ssys", "g.sys.Ssys", [300 120]);
    pb(s, "div", "÷ Ssys", [380 70]);
    ln(s, "P_hold[k-1]/1", "hold?/1");  ln(s, "active/1", "hold?/2");  ln(s, "P_poc/1", "hold?/3");
    ln(s, "hold?/1", "P_hold[k-1]/1", "P_hold");  ln(s, "P_poc/1", "P_hold[k-1]/2");
    ln(s, "P_poc/1", "P_poc - P_hold/1");  ln(s, "hold?/1", "P_poc - P_hold/2");
    ln(s, "P_poc - P_hold/1", "÷ Ssys/1");  ln(s, "Ssys/1", "÷ Ssys/2");  ln(s, "÷ Ssys/1", "dPh/1");
end

function gfDisturbance(s)
    portAt(s, "t", [20 50]);  portAt(s, "dPd", [340 50]);
    pk(s, "dist t0", "g.sys.dist.t0", [40 100]);
    pb(s, "rel", "t >= t0", [110 60], "Operator", ">=");
    pb(s, "dtc", "on", [170 50], "OutDataTypeStr", "double");
    pb(s, "gain", "dP", [250 50], "Gain", "g.sys.dist.dP");
    ln(s, "t/1", "t >= t0/1");  ln(s, "dist t0/1", "t >= t0/2");  ln(s, "t >= t0/1", "on/1");  ln(s, "on/1", "dP/1");  ln(s, "dP/1", "dPd/1");
end

function gfSwing(s)
    % dw = (Pm + dPh - dPd - D w) / (2 H); dxg = (-w / R - xg) / Tg;
    % dPm = (xg - Pm) / Tt; states by forward Euler while active (previous
    % values on the right-hand sides, as the former code).
    % Layout: w row on top (left to right), D feedback below it, governor
    % row right to left, turbine row left to right back to the sum.
    yw = 80;  yd = 190;  yg = 300;  yt = 420;  ya = 520;
    portAt(s, "dPh", [20 yw-15]);  portAt(s, "dPd", [20 yw+5]);  portAt(s, "active", [20 ya]);  portAt(s, "w", [800 yw]);
    % (dPh - dPd) + Pm - D w as three round sums (the user's layout)
    for x = ["Sum", "Sum1", "Sum2"]
        add_block("simulink/Math Operations/Sum", s + "/" + x, "IconShape", "round", "Position", [0 0 20 20]);
    end
    set_param(s + "/Sum", "Inputs", "|+-");  set_param(s + "/Sum1", "Inputs", "|++");  set_param(s + "/Sum2", "Inputs", "|+-");
    pb(s, "div", "÷ 2H", [230 yw+10]);  pk(s, "2 H", "2 * g.sys.H", [200 yw+70]);
    gfState(box(s, "w state", ["dx", "active"], ["x", "x_prev"], [330 yw-15 440 yw+45], "w = w[k-1] + Ts dw while active"));
    pb(s, "gain", "D", [320 yd], "Gain", "g.sys.D");  flip(s, "D");
    % governor (right to left): dxg = (-w/R - xg) / Tg
    pb(s, "gain", "-1", [640 yg], "Gain", "-1");  flip(s, "-1");
    pb(s, "div", "÷ R", [560 yg+10]);  flip(s, "÷ R");  pk(s, "R", "g.sys.R", [600 yg+60]);
    pb(s, "sum", "- xg", [480 yg+10], "Inputs", "+-");  flip(s, "- xg");
    pb(s, "div", "÷ Tg", [400 yg+10]);  flip(s, "÷ Tg");  pk(s, "Tg", "g.sys.Tg", [440 yg+60]);
    gfState(box(s, "xg state", ["dx", "active"], ["x", "x_prev"], [230 yg-15 340 yg+45], "governor state, forward Euler"));
    flip(s, "xg state");
    % turbine (left to right): dPm = (xg - Pm) / Tt
    pb(s, "sum", "xg - Pm", [120 yt], "Inputs", "+-");
    pb(s, "div", "÷ Tt", [200 yt+10]);  pk(s, "Tt", "g.sys.Tt", [150 yt+60]);
    gfState(box(s, "Pm state", ["dx", "active"], ["x", "x_prev"], [290 yt-15 400 yt+45], "turbine output, forward Euler"));
    ln(s, "dPh/1", "Sum/1");  ln(s, "dPd/1", "Sum/2");
    ln(s, "Sum/1", "Sum1/1");  ln(s, "Pm state/2", "Sum1/2", "Pm[k-1]");
    ln(s, "Sum1/1", "Sum2/1");  ln(s, "D/1", "Sum2/2");
    ln(s, "Sum2/1", "÷ 2H/1");  ln(s, "2 H/1", "÷ 2H/2");
    ln(s, "÷ 2H/1", "w state/1", "dw");
    ln(s, "w state/1", "w/1", "w");  ln(s, "w state/2", "D/1", "w[k-1]");
    ln(s, "w state/2", "-1/1");  ln(s, "-1/1", "÷ R/1");  ln(s, "R/1", "÷ R/2");
    ln(s, "÷ R/1", "- xg/1");  ln(s, "xg state/2", "- xg/2", "xg[k-1]");
    ln(s, "- xg/1", "÷ Tg/1");  ln(s, "Tg/1", "÷ Tg/2");  ln(s, "÷ Tg/1", "xg state/1", "dxg");
    ln(s, "xg state/2", "xg - Pm/1");  ln(s, "Pm state/2", "xg - Pm/2");
    ln(s, "xg - Pm/1", "÷ Tt/1");  ln(s, "Tt/1", "÷ Tt/2");  ln(s, "÷ Tt/1", "Pm state/1", "dPm");
    % active (enable of the three states) via Goto / From: not part of a loop
    grey = "[0.855 0.855 0.855]";
    ga = addGoto(s, "active", grey);  set_param(s + "/" + ga, "Position", [70 ya-11 130 ya+11]);
    ln(s, "active/1", ga + "/1");
    for st = ["w state", "xg state", "Pm state"]
        fa = addFrom(s, "active", grey);
        ph = get_param(s + "/" + st, "PortHandles");  pp = get_param(ph.Inport(2), "Position");
        if get_param(s + "/" + st, "Orientation") == "left"
            set_param(s + "/" + fa, "Position", [pp(1) + 30, pp(2) - 11, pp(1) + 90, pp(2) + 11], "Orientation", "left");
        else
            set_param(s + "/" + fa, "Position", [pp(1) - 90, pp(2) - 11, pp(1) - 30, pp(2) + 11]);
        end
        ln(s, fa + "/1", st + "/2");
    end
end

function gfState(s)
    % x = x[k-1] + Ts dx while active, else x[k-1] (start 0)
    portAt(s, "dx", [20 50]);  portAt(s, "active", [20 120]);  portAt(s, "x", [420 60]);  portAt(s, "x_prev", [420 200]);
    pb(s, "gain", "Ts", [80 50], "Gain", "p.sim.Ts");
    pb(s, "sum", "x[k-1] + Ts dx", [170 60], "Inputs", "++");
    pb(s, "switch", "active?", [270 80], "Criteria", "u2 ~= 0");
    pb(s, "udelay", "x[k-1]", [230 190], "InitialCondition", "0");  flip(s, "x[k-1]");
    ln(s, "dx/1", "Ts/1");  ln(s, "x[k-1]/1", "x[k-1] + Ts dx/1");  ln(s, "Ts/1", "x[k-1] + Ts dx/2");
    ln(s, "x[k-1] + Ts dx/1", "active?/1");  ln(s, "active/1", "active?/2");  ln(s, "x[k-1]/1", "active?/3");
    ln(s, "active?/1", "x/1", "x");  ln(s, "active?/1", "x[k-1]/1");  ln(s, "x[k-1]/1", "x_prev/1", "x[k-1]");
end

function gfImposed(s)
    portAt(s, "t", [20 50]);  portAt(s, "f_imp", [480 60]);
    pk(s, "fev t0", "g.fev.t0", [40 100]);
    pb(s, "rel", "t >= t0", [110 60], "Operator", ">=");
    pb(s, "dtc", "on", [170 50], "OutDataTypeStr", "double");
    pb(s, "gain", "df", [230 50], "Gain", "g.fev.df");
    pb(s, "bias", "1 +", [300 50], "Bias", "1");
    pb(s, "lut", "profile", [250 130], "BreakpointsForDimension1", "g.fprof.t", "Table", "g.fprof.df", "ExtrapMethod", "Clip");
    pb(s, "sum", "+ profile", [390 60], "Inputs", "++");
    ln(s, "t/1", "t >= t0/1");  ln(s, "fev t0/1", "t >= t0/2");  ln(s, "t >= t0/1", "on/1");  ln(s, "on/1", "df/1");
    ln(s, "df/1", "1 +/1");  ln(s, "1 +/1", "+ profile/1");  ln(s, "t/1", "profile/1");  ln(s, "profile/1", "+ profile/2");
    ln(s, "+ profile/1", "f_imp/1");
end

function gfAngle(s)
    % th = wrap(th[k-1] + 2 pi f0 (f - 1) Ts); theta = wrap(th + dphi (t >= t0))
    portAt(s, "f", [20 50]);  portAt(s, "t", [20 200]);  portAt(s, "theta", [900 210]);
    pb(s, "bias", "f - 1", [70 50], "Bias", "-1");
    pb(s, "gain", "2 pi f0", [140 50], "Gain", sprintf("%.17g * g.f0", 2*pi));
    pb(s, "gain", "Ts", [220 50], "Gain", "p.sim.Ts");
    pb(s, "sum", "th[k-1] +", [300 60], "Inputs", "++");
    pb(s, "bias", "+ pi", [360 60], "Bias", "pi");  pk(s, "2 pi", "2*pi", [380 120]);
    pb(s, "math", "mod 2 pi", [440 70], "Operator", "mod");
    pb(s, "bias", "- pi", [520 60], "Bias", "-pi");
    pb(s, "udelay", "th[k-1]", [360 150], "InitialCondition", "0");  flip(s, "th[k-1]");
    pk(s, "jump t0", "g.pjump.t0", [40 250]);
    pb(s, "rel", "t >= t0", [110 210], "Operator", ">=");
    pb(s, "dtc", "on", [170 200], "OutDataTypeStr", "double");
    pb(s, "gain", "dphi", [240 200], "Gain", "g.pjump.dphi");
    pb(s, "sum", "th + jump", [620 210], "Inputs", "++");
    pb(s, "bias", "+ pi 2", [680 210], "Bias", "pi");  pk(s, "2 pi 2", "2*pi", [700 270]);
    pb(s, "math", "mod 2 pi 2", [760 220], "Operator", "mod");
    pb(s, "bias", "- pi 2", [830 210], "Bias", "-pi");
    ln(s, "f/1", "f - 1/1");  ln(s, "f - 1/1", "2 pi f0/1");  ln(s, "2 pi f0/1", "Ts/1");
    ln(s, "th[k-1]/1", "th[k-1] +/1");  ln(s, "Ts/1", "th[k-1] +/2");
    ln(s, "th[k-1] +/1", "+ pi/1");  ln(s, "+ pi/1", "mod 2 pi/1");  ln(s, "2 pi/1", "mod 2 pi/2");
    ln(s, "mod 2 pi/1", "- pi/1");  ln(s, "- pi/1", "th[k-1]/1", "th");
    ln(s, "t/1", "t >= t0/1");  ln(s, "jump t0/1", "t >= t0/2");  ln(s, "t >= t0/1", "on/1");  ln(s, "on/1", "dphi/1");
    ln(s, "- pi/1", "th + jump/1");  ln(s, "dphi/1", "th + jump/2");
    ln(s, "th + jump/1", "+ pi 2/1");  ln(s, "+ pi 2/1", "mod 2 pi 2/1");  ln(s, "2 pi 2/1", "mod 2 pi 2/2");
    ln(s, "mod 2 pi 2/1", "- pi 2/1");  ln(s, "- pi 2/1", "theta/1");
end

function buildNetworkSimscape(sys, p, tier)
    % tier "rms": phasor mode, converters as current sources (i_mag, i_ang);
    % "emt": time mode, average-value VSCs (m_abc)
    newSubsystem(sys);
    isEMT = tier == "emt";
    if isEMT, cin = "m_abc"; else, cin = ["i_mag", "i_ang"]; end   % converter inputs
    ctag = replace(cin, "_", "");                                  % mabc, imag, iang
    load_system("ee_lib");
    lib = eeLibrary();
    types = ["wt", "pv", "bess"];  tags = ["wpp", "spp", "bess"];
    titles = plantTitles(p);
    [hasTrAll, hasExpAll] = plantLayout(p);
    N = arrayfun(@(t) p.(t).N, types);  nA = sum(N);
    H = @(b) get_param(sys + "/" + b, "PortHandles");
    PL = @(a, b) add_line(sys, a, b);                     % physical line, straight when aligned
    f0 = "p.grid.f0";
    cm.ref  = ["t", "E_mag", reshape(ctag' + "_" + tags, 1, []), "Ire_" + tags, "Iim_" + tags];
    cm.meas = ["P_" + tags, "Q_" + tags, ...
               "vre_" + (1:nA), "vim_" + (1:nA), "ire_" + (1:nA), "iim_" + (1:nA), "v_re", "v_im", "i_re", "i_im", ...
               "P_plant", "Q_plant", "V_bus", "P_poc", "Q_poc", "V_poc", ...
               "V_bus_re", "V_bus_im", "V_poc_re", "V_poc_im", "f_net"];
    hMid = [];

    % ================= inputs: the converters' commands =================
    % EMT: the modulation m_abc. RMS: the current I_re, I_im [system pu] of
    % every asset (as for the nodal network), as magnitude and angle
    % (network frame) for the current sources
    rows = {};
    for t = 1:3
        add_block("simulink/Sources/In1", sys + "/I " + tags(t), "Port", num2str(t), "Position", [0 0 30 14]);
        if isEMT
            add_block("simulink/Signal Routing/Bus Selector", sys + "/I sel " + tags(t), "OutputSignals", ...
                "m_abc", "ShowName", "off", "Position", [0 0 6 30]);
            rows{end+1, 1} = [stg("I " + tags(t), 0), stg("I sel " + tags(t)), stg(">mabc_" + tags(t))]; %#ok<AGROW>
        else
            add_block("simulink/Signal Routing/Bus Selector", sys + "/I sel " + tags(t), "OutputSignals", ...
                "I_re,I_im", "ShowName", "off", "Position", [0 0 6 60]);
            addMatlabFunction(sys + "/polar " + tags(t), "polar", ["I_re", "I_im"], ["i_mag", "i_ang"], ...
                ["i_mag = hypot(I_re, I_im);"; "i_ang = atan2(I_im, I_re);"], "", [0 0 90 70]);
            set_param(sys + "/polar " + tags(t), "Description", "The current of the assets as magnitude " + ...
                "[system pu] and angle [rad, network frame] for the converters' current sources.");
            rows{end+1, 1} = [stg("I " + tags(t), 0), stg("I sel " + tags(t), 1, {}, {2, "Iim_" + tags(t)}), ...
                stg(">Ire_" + tags(t))]; %#ok<AGROW>
            rows{end+1, 1} = [stg("@Ire_" + tags(t), 0), stg("polar " + tags(t), 1, {2, "@Iim_" + tags(t)}, ...
                {2, "iang_" + tags(t)}), stg(">imag_" + tags(t))]; %#ok<AGROW>
        end
    end
    if isEMT, ttl = "Converter commands (modulation)"; else, ttl = "Converter commands (current)"; end
    [~, hIn, rIn] = ctrlSection(sys, ttl, rows, 40, 20, cm, areaColor("interface"));

    % ================= plants: one row per converter =================
    xC = rIn + 120;  y = 20;  k = 0;  rMax = 0;
    for t = 1:3
        q = p.(types(t));  tt = types(t);  pn = "p.net." + tt;
        hasTr = hasTrAll(t);  hasExp = hasExpAll(t);
        if p.net.(tt).connect == 2, busLabel = "HV_bus"; else, busLabel = "HPP_bus"; end
        cab = pn + ".cable";
        Ib = "p.grid.Pbase/(sqrt(3)*" + pn + ".Vcol)";
        Zu = "(" + pn + ".unit.uk*" + pn + ".Vcol^2/(" + pn + ".unit.S*p." + tt + ".nAgg))";
        blks = strings(0);  y = y + 40;  yPlant = [];
        for f = 1:q.nFeeders
            for i = 1:q.nPerFeeder
                k = k + 1;  s = sprintf("%d", k);
                convBlock(sys, "converter " + s, Ib, pn + ".Vcol", "p." + tt + ".nAgg*p." + tt + ".Pn", [0 0 140 120], lib, tier);
                % its commands: this asset's part of the plant's vectors
                li = k - sum(N(1:t-1));  n = N(t);
                msel = cin + " " + s;
                mfrom = ctag + "_" + tags(t);
                if isEMT
                    idx = string(mat2str(3*(li-1) + (1:3)));  wid = 3*n;
                else
                    idx = [string(li), string(li)];  wid = [n, n];
                end
                for j = 1:numel(cin)
                    add_block("simulink/Signal Routing/Selector", sys + "/" + msel(j), "IndexOptions", "Index vector (dialog)", ...
                        "Indices", idx(j), "InputPortWidth", num2str(wid(j)), "Position", [0 0 40 30]);
                end
                [b, ~, bl] = rowChain(sys, xC, y, [stg("@" + mfrom(1), 0), stg(msel(1)), stg("converter " + s, 1, {}, ...
                    {2, "vim_" + s; 3, "ire_" + s; 4, "iim_" + s}), stg(">vre_" + s)], cm);
                blks = [blks, bl]; %#ok<AGROW>
                for j = 2:numel(cin)
                    rowInto(sys, "converter " + s + "/" + j, [addFrom(sys, mfrom(j), tagColor(cm, mfrom(j))), msel(j)], "", 30);
                    blks = [blks, msel(j)]; %#ok<AGROW>
                end
                % physical row: converter ~ -- unit transformer (series R-L) -- feeder segment -- node label
                cp = get_param(H("converter " + s).RConn(1), "Position");
                add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), sys + "/unit transformer " + s, "component_structure", ...
                    "ee.enum.rlc.structure.SeriesRL", "R_conf", "runtime", "L_conf", "runtime", "R", Zu + "/sqrt(1+" + pn + ".unit.XR^2)", ...
                    "L", Zu + "*" + pn + ".unit.XR/sqrt(1+" + pn + ".unit.XR^2)/(2*pi*" + f0 + ")", "Position", [0 0 60 40]);
                set_param(sys + "/unit transformer " + s, "Description", "unit transformer (" + pn + ".unit: " + ...
                    "uk, X/R, rating x nAgg) as its series R-L, referred to the collector voltage (ideal ratio)");
                alignPhys(sys + "/unit transformer " + s, cp(1) + 170, cp(2));
                if i == 1, len = cab + ".len1"; else, len = cab + ".len"; end
                piBlock(sys, "feeder " + s, cab, len, f0, [0 0 80 50], lib);
                zp = get_param(H("unit transformer " + s).RConn(1), "Position");
                alignPhys(sys + "/feeder " + s, zp(1) + 80, zp(2));
                PL(H("converter " + s).RConn(1), H("unit transformer " + s).LConn(1));
                PL(H("unit transformer " + s).RConn(1), H("feeder " + s).LConn(1));
                % far end of this segment = tap of unit k; near end = previous tap or the collector
                tl = "";
                if i < q.nPerFeeder
                    tl = tapLabel(sys, "tap_" + s, H("feeder " + s).LConn(1));
                end
                if i == 1
                    near = tags(t) + "_collector";
                else
                    near = "tap_" + (k-1);
                end
                lb = nodeLabel(sys, near, H("feeder " + s).RConn(1), "right");
                blks = [blks, "unit transformer " + s, "feeder " + s, lb]; %#ok<AGROW>
                if tl ~= "", blks(end+1) = tl; end %#ok<AGROW>
                yPlant(end+1) = zp(2); %#ok<AGROW>
                low = b;
                for x_ = ["unit transformer " + s, "feeder " + s, tl]
                    if x_ ~= "", pp_ = get_param(sys + "/" + x_, "Position"); low = max(low, pp_(4)); end
                end
                y = low + 50;
            end
        end
        % plant column: collector label (-- plant transformer) -- meter -- HPP bus label
        fp = get_param(H("feeder " + (k - q.N + 1)).RConn(1), "Position");
        xP = fp(1) + 200;  yP = round(mean(yPlant));
        meterBlock(sys, tags(t) + " meter", [0 0 90 80], lib);
        if hasTr
            trBlock(sys, tags(t) + " transformer", pn + ".plant", pn + ".Vcol", pn + ".plant.V2", [0 0 90 70], lib, isEMT, p.net.magnetizing);
            alignPhys(sys + "/" + tags(t) + " transformer", xP + 60, yP);
            lc = nodeLabel(sys, tags(t) + "_collector", H(tags(t) + " transformer").LConn(1), "left");
            last = tags(t) + " transformer";
            blks = [blks, last, lc]; %#ok<AGROW>
            if hasExp
                % export line / cable in nPi pi sections, then the shunt
                % reactor at its connection end (plant side of the meter)
                e = pn + ".export";
                for j = 1:p.net.(tt).export.nPi
                    nm = tags(t) + " export " + j;
                    piBlock(sys, nm, e, e + ".len/" + e + ".nPi", f0, [0 0 80 50], lib);
                    lp = get_param(H(last).RConn(1), "Position");
                    alignPhys(sys + "/" + nm, lp(1) + 40, lp(2));
                    PL(H(last).RConn(1), H(nm).LConn(1));
                    last = nm;  blks(end+1) = nm; %#ok<AGROW>
                end
                set_param(sys + "/" + tags(t) + " export 1", "Description", "Export line / cable (" + e + ...
                    "), pi sections; together " + e + ".len km");
                if p.net.(tt).export.Qsh > 0
                    Xsh = "(" + pn + ".plant.V2^2/" + e + ".Qsh)";        % [ohm] per phase (wye)
                    nm = tags(t) + " shunt reactor";
                    add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), sys + "/" + nm, "component_structure", ...
                        "ee.enum.rlc.structure.SeriesRL", "R_conf", "runtime", "L_conf", "runtime", ...
                        "R", Xsh + "/" + e + ".XRsh", "L", Xsh + "/(2*pi*" + f0 + ")", ...
                        "Description", "shunt reactor of the export (" + e + ".Qsh at nominal voltage, X/R " + e + ".XRsh)");
                    set_param(sys + "/" + nm, "BlockRotation", "90", "NamePlacement", "alternate");
                    lp = get_param(H(last).RConn(1), "Position");
                    set_param(sys + "/" + nm, "Position", [lp(1) + 20, lp(2) + 40, lp(1) + 60, lp(2) + 90]);
                    add_block(lib("Connectors & References/Grounded Neutral (Three-Phase)"), sys + "/" + nm + " gn");
                    set_param(sys + "/" + nm + " gn", "BlockRotation", "270", "BlockMirror", "on");
                    set_param(sys + "/" + nm + " gn", "Position", [lp(1) + 25, lp(2) + 120, lp(1) + 55, lp(2) + 135]);
                    PL(H(last).RConn(1), H(nm).LConn(1));
                    PL(H(nm).RConn(1), H(nm + " gn").LConn(1));
                    blks = [blks, nm, nm + " gn"]; %#ok<AGROW>
                end
            end
            tp = get_param(H(last).RConn(1), "Position");
            alignPhys(sys + "/" + tags(t) + " meter", tp(1) + 90, tp(2));
            PL(H(last).RConn(1), H(tags(t) + " meter").LConn(1));
        else
            alignPhys(sys + "/" + tags(t) + " meter", xP + 60, yP);
            lc = nodeLabel(sys, tags(t) + "_collector", H(tags(t) + " meter").LConn(1), "left");
            blks(end+1) = lc; %#ok<AGROW>
        end
        lb = nodeLabel(sys, busLabel, H(tags(t) + " meter").RConn(1), "right");
        mp = get_param(sys + "/" + tags(t) + " meter", "Position");
        pq = ["P_", "Q_"] + tags(t);
        for j = 1:2
            g = addGoto(sys, pq(j), tagColor(cm, pq(j)));
            gp = get_param(sys + "/" + g, "Position");
            yo = portY(sys + "/" + tags(t) + " meter", "out", j);
            set_param(sys + "/" + g, "Position", [mp(3) + 120, yo - 11, mp(3) + 120 + gp(3) - gp(1), yo + 11]);
            add_line(sys, tags(t) + " meter/" + j, g + "/1", "autorouting", "on");
            blks(end+1) = g; %#ok<AGROW>
        end
        blks = [blks, tags(t) + " meter", lb]; %#ok<AGROW>
        h = areaAround(sys, titles(t), blks, areaColor("asset"));
        hMid(end+1) = h; %#ok<AGROW>
        r = get_param(h, "Position");  rMax = max(rMax, r(3));
        y = r(4) + 20;
    end

    % ================= grid column =================
    % (1) grid voltage magnitude with dips (p.grid.dip), line rms
    xH = rMax + 80;
    add_block("simulink/Sources/Constant", sys + "/E0", "Value", "p.grid.E", "Position", [0 0 50 24], "ShowName", "off");
    add_block("simulink/Sources/Step", sys + "/dip start", "Time", "p.grid.dip.t0", "Before", "0", ...
        "After", "p.grid.dip.depth", "SampleTime", "0", "Position", [0 0 30 30]);
    add_block("simulink/Sources/Step", sys + "/dip end", "Time", "p.grid.dip.t0 + p.grid.dip.dur", "Before", "0", ...
        "After", "p.grid.dip.depth", "SampleTime", "0", "Position", [0 0 30 30]);
    nb(sys, "sum", "E grid", "Inputs", "+-+");  set_param(sys + "/E grid", "Position", [0 0 30 110]);
    nb(sys, "gain", "to V", "Gain", "p.grid.Vpoc");
    rows = {[stg("E0", 0), stg("E grid", 1, {2, "dip start"; 3, "dip end"}), stg("to V"), stg(">E_mag")]};
    [yG, hDip] = ctrlSection(sys, "Grid voltage E with dips (line rms)", rows, xH + 40, 20, cm, areaColor("interface"));

    % (2) HPP bus -- HPP transformer -- POC meter -- Zg -- E
    yH = yG + 120;  blks = strings(0);
    trBlock(sys, "HPP transformer", "p.net.main", "p.net.Vhpp", "p.grid.Vpoc", [0 0 100 80], lib, isEMT, p.net.magnetizing);
    alignPhys(sys + "/HPP transformer", xH + 120, yH);
    blks(end+1) = nodeLabel(sys, "HPP_bus", H("HPP transformer").LConn(1), "left");
    meterBlock(sys, "POC meter", [0 0 90 80], lib);
    tp = get_param(H("HPP transformer").RConn(1), "Position");
    alignPhys(sys + "/POC meter", tp(1) + 60, tp(2));
    PL(H("HPP transformer").RConn(1), H("POC meter").LConn(1));
    if any(arrayfun(@(t) p.net.(t).connect == 2, types))
        % the HV busbar (POC side of the meter): plants that connect there
        blks(end+1) = tapLabel(sys, "HV_bus", H("HPP transformer").RConn(1));
    end
    % the grid: E behind Zg, or a synchronous machine with exciter and
    % governor behind a line (gridSourceVariant, HPP_gridSource)
    gridSourceVariant(sys + "/grid", lib, tier);
    mp = get_param(H("POC meter").RConn(1), "Position");
    alignPhys(sys + "/grid", mp(1) + 260, mp(2));
    PL(H("POC meter").RConn(1), H("grid").LConn(1));
    gi = ["E_mag", "P_poc"];
    for j = 1:2
        f = addFrom(sys, gi(j), tagColor(cm, gi(j)));
        q = get_param(get_param(sys + "/grid", "PortHandles").Inport(j), "Position");
        fpp = get_param(sys + "/" + f, "Position");  w = fpp(3) - fpp(1);
        set_param(sys + "/" + f, "Position", round([q(1) - 30 - w, q(2) - 11, q(1) - 30, q(2) + 11]));
        add_line(sys, f + "/1", "grid/" + j);
        blks(end+1) = f; %#ok<AGROW>
    end
    g = addGoto(sys, "f_net", tagColor(cm, "f_net"));
    q = get_param(get_param(sys + "/grid", "PortHandles").Outport(1), "Position");
    gp = get_param(sys + "/" + g, "Position");
    set_param(sys + "/" + g, "Position", round([q(1) + 30, q(2) - 11, q(1) + 30 + gp(3) - gp(1), q(2) + 11]));
    add_line(sys, "grid/1", g + "/1");
    blks(end+1) = g;
    pq = ["P_poc", "Q_poc"];
    for j = 1:2
        g = addGoto(sys, pq(j), tagColor(cm, pq(j)));
        gp = get_param(sys + "/" + g, "Position");  mpos = get_param(sys + "/POC meter", "Position");
        yo = portY(sys + "/POC meter", "out", j);
        set_param(sys + "/" + g, "Position", [mpos(3) + 30, yo - 11, mpos(3) + 30 + gp(3) - gp(1), yo + 11]);
        add_line(sys, "POC meter/" + j, g + "/1");
        blks(end+1) = g; %#ok<AGROW>
    end
    blks = [blks, tapLabel(sys, "POC", H("POC meter").RConn(1)), "HPP transformer", "POC meter", "grid"];
    hGrid = areaAround(sys, "HPP transformer 33-132 kV, POC meter and grid (E behind Zg, or a synchronous machine)", ...
        blks, areaColor("interface"));

    % (3) HPP bus and POC voltages, solver configuration
    gpos = get_param(hGrid, "Position");  yV = gpos(4) + 70;  blks = strings(0);
    vn = ["HPP bus voltage", "POC voltage"];  vb = ["p.net.Vhpp", "p.grid.Vpoc"];
    lab = ["HPP_bus", "POC"];  vt = ["V_bus", "V_poc"];
    for j = 1:2
        y0 = yV + 80*(j-1);
        vMeterBlock(sys, vn(j), vb(j), [xH + 160, y0, xH + 250, y0 + 40], lib);
        blks(end+1) = nodeLabel(sys, lab(j), H(vn(j)).LConn(1), "left"); %#ok<AGROW>
        g = addGoto(sys, vt(j), tagColor(cm, vt(j)));  gp = get_param(sys + "/" + g, "Position");
        yo = portY(sys + "/" + vn(j), "out", 1);
        set_param(sys + "/" + g, "Position", [xH + 290, yo - 11, xH + 290 + gp(3) - gp(1), yo + 11]);
        add_line(sys, vn(j) + "/1", g + "/1");
        blks = [blks, vn(j), g]; %#ok<AGROW>
        for r = 2:3                                   % phasor (re, im) for the frequency measurement
            sfx = ["", "_re", "_im"];
            gr = addGoto(sys, vt(j) + sfx(r), tagColor(cm, vt(j) + sfx(r)));
            yr = portY(sys + "/" + vn(j), "out", r);
            set_param(sys + "/" + gr, "Position", [xH + 290, yr - 11, xH + 290 + gp(3) - gp(1), yr + 11]);
            add_line(sys, vn(j) + "/" + r, gr + "/1");
            blks = [blks, gr]; %#ok<AGROW>
        end
    end
    solverVariant(sys + "/solver", [xH + 160, yV + 170, xH + 220, yV + 200], tier);
    blks = [blks, "solver", nodeLabel(sys, "HPP_bus", H("solver").RConn(1), "right")];
    hV = areaAround(sys, "Bus and POC voltages, solver configuration", blks, areaColor("interface"));

    % ================= outputs =================
    gpos = get_param(hGrid, "Position");  xo = gpos(3) + 300;
    add_block("simulink/Signal Routing/Mux", sys + "/P_plant all", "Inputs", "3", "Position", [0 0 6 90]);
    add_block("simulink/Signal Routing/Mux", sys + "/Q_plant all", "Inputs", "3", "Position", [0 0 6 90]);
    add_block("simulink/Signal Routing/Bus Creator", sys + "/network bus", "Inputs", "10", "Position", [0 0 6 500]);
    add_block("simulink/Signal Routing/Bus Creator", sys + "/POC bus", "Inputs", "5", "Position", [0 0 6 250]);
    add_block("simulink/Sinks/Out1", sys + "/network", "Port", "1", "Position", [0 0 30 14]);
    add_block("simulink/Sinks/Out1", sys + "/POC meas", "Port", "2", "Position", [0 0 30 14]);
    add_block("simulink/Sinks/Out1", sys + "/f sys", "Port", "3", "Position", [0 0 30 14]);
    % the measurement for the assets' converter control (network step, one
    % step old in the converter models)
    mm = ["vre", "vim", "ire", "iim"];  mo = ["v_re", "v_im", "i_re", "i_im"];
    rowsM = cell(4, 1);
    for j = 1:4
        add_block("simulink/Signal Routing/Mux", sys + "/" + mo(j) + " all", "Inputs", num2str(nA), "Position", [0 0 6 30*nA]);
        rowsM{j} = [stg("@" + mm(j) + "_1", 0), stg(mo(j) + " all", 1, [num2cell((2:nA)'), num2cell("@" + mm(j) + "_" + (2:nA)')]), ...
                    stg(">" + mo(j))];
    end
    rows = [rowsM; {
        [stg("@P_wpp", 0), stg("P_plant all", 1, {2, "@P_spp"; 3, "@P_bess"}), stg(">P_plant")]
        [stg("@Q_wpp", 0), stg("Q_plant all", 1, {2, "@Q_spp"; 3, "@Q_bess"}), stg(">Q_plant")]
        [stg("@v_re", 0), stg("network bus", 1, {2, "@v_im"; 3, "@P_plant"; 4, "@Q_plant"; 5, "@V_bus"; 6, "@f_net"; ...
         7, "@V_bus_re"; 8, "@V_bus_im"; 9, "@i_re"; 10, "@i_im"}), stg("network")]
        [stg("@f_net", 0), stg("f sys")]
        [stg("@P_poc", 0), stg("POC bus", 1, {2, "@Q_poc"; 3, "@V_poc"; 4, "@V_poc_re"; 5, "@V_poc_im"}), stg("POC meas")]}];
    [~, hOut] = ctrlSection(sys, "Output buses (v, i one step old, powers in W and var)", rows, xo, 20, cm, areaColor("interface"));
    nameInputs(sys + "/network bus", netBusElements());
    nameInputs(sys + "/POC bus", ["P_poc", "Q_poc", "V_poc", "V_poc_re", "V_poc_im"]);
    alignColumns(hIn, {hMid, [hDip, hGrid, hV]}, hOut);
    if isEMT, md = "EMT (time) mode, average-value VSCs"; else, md = "phasor (frequency-and-time) mode, converters as current sources"; end
    set_param(sys, "Description", "Network as a Simscape Electrical model in " + md + ...
        " (buildNetworkSimscape). Same ports as the nodal network. Electrical nodes are joined by " + ...
        "Connection Labels (collector, tap, HPP bus, POC); signals by local Goto/From.");
    hideStructuralNames(sys);
end

function gridSourceVariant(vs, lib, tier)
    % The grid behind the POC meter, a Variant Subsystem chosen per run by
    % HPP_gridSource (gridSourceCode, p.grid.source):
    %   Ideal   (1): E behind Zg; E [V line rms, with dips] from the input,
    %                its angle and f from the Grid frequency block inside
    %                (imposed or swing equation on P_poc)
    %   Machine (2): an aggregated synchronous machine with exciter and
    %                governor behind a line (gridMachineChoice); f = its speed
    % In: 1 E_mag [V], 2 P_poc [W]; out 1 f [pu] at p.sim.Ts; physical port
    % ~ on the left.
    add_block("simulink/Ports & Subsystems/Variant Subsystem", vs, "Position", [0 0 120 120]);
    for b = string(find_system(vs, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "Type", "Block"))'
        if b ~= vs, delete_block(b); end
    end
    L = find_system(vs, "SearchDepth", 1, "FindAll", "on", "Type", "line");
    if ~isempty(L), delete_line(L); end
    gridPorts(vs);
    c = vs + "/Ideal";
    add_block("built-in/Subsystem", c, "Position", [200 40 320 140]);
    gridPorts(c);
    h = @(x) get_param(c + "/" + x, "PortHandles");
    Zg = "(p.grid.Vpoc^2/(p.grid.SCR*p.grid.Pmax_poc))";
    add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), c + "/grid Zg", "component_structure", ...
        "ee.enum.rlc.structure.SeriesRL", "R_conf", "runtime", "L_conf", "runtime", "R", Zg + "/sqrt(1+p.grid.XR^2)", ...
        "L", Zg + "*p.grid.XR/sqrt(1+p.grid.XR^2)/(2*pi*p.grid.f0)", "Position", [120 230 180 270]);
    add_block(lib("Sources/Controlled Voltage Source (Three-Phase)"), c + "/grid E", "input_option", ...
        "ee.enum.inputType.singleFreqAC", "FRated", "HPP_f0", "Orientation", "left", "Position", [260 210 340 290]);
    add_block(sprintf("ee_lib/Connectors &\nReferences/Electrical Reference"), c + "/gE", "Position", [380 300 400 320]);
    add_line(c, h("~").RConn(1), h("grid Zg").LConn(1));
    add_line(c, h("grid Zg").RConn(1), h("grid E").RConn(1));
    add_line(c, h("grid E").LConn(3), h("gE").LConn(1), "autorouting", "on");
    % E: magnitude from the input (dips); angle and f from the grid
    % frequency model (imposed or swing equation on P_poc), flipped so its
    % angle output meets the angle converter
    nm = ["E in", "E ph"];  un = ["V", "rad"];
    for j = 1:2
        pp = get_param(h("grid E").LConn(j), "Position");
        add_block("nesl_utility/Simulink-PS Converter", c + "/" + nm(j), "Unit", un(j), "Orientation", "left", ...
            "Position", [pp(1) + 40, pp(2) - 10, pp(1) + 60, pp(2) + 10]);
        add_line(c, h(nm(j)).RConn(1), h("grid E").LConn(j));
    end
    pp = get_param(h("grid E").LConn(1), "Position");
    set_param(c + "/E_mag", "Position", [pp(1) + 120, pp(2) - 7, pp(1) + 150, pp(2) + 7], "Orientation", "left");
    add_line(c, "E_mag/1", "E in/1");
    pp = get_param(h("grid E").LConn(2), "Position");
    % (EMT tier: imposed frequency only, P_poc unused)
    isEMT = tier == "emt";
    buildGridFrequency(c + "/Grid frequency", ~isEMT);
    set_param(c + "/Grid frequency", "Orientation", "left", ...
        "Position", [pp(1) + 120, pp(2) - 67.5, pp(1) + 280, pp(2) + 22.5]);
    if isEMT
        set_param(c + "/P_poc", "Position", [40 90 70 104]);
        add_block("simulink/Sinks/Terminator", c + "/P_poc unused", "Position", [100 87 115 107]);
        add_line(c, "P_poc/1", "P_poc unused/1");
    else
        yq = portY(c + "/Grid frequency", "in", 1);
        set_param(c + "/P_poc", "Position", [pp(1) + 330, yq - 7, pp(1) + 360, yq + 7], "Orientation", "left");
        add_line(c, "P_poc/1", "Grid frequency/1");
    end
    add_line(c, "Grid frequency/2", "E ph/1");
    set_param(c + "/f", "Position", [40 50 70 64], "Orientation", "left");
    add_line(c, "Grid frequency/1", "f/1", "autorouting", "smart");
    set_param(c, "VariantControl", "HPP_gridSource == 1", "Description", ...
        "Ideal grid: E (magnitude E_mag with dips; angle and f from Grid frequency: imposed or swing equation " + ...
        "on P_poc) behind Zg (SCR, X/R).");
    c = vs + "/Machine";
    add_block("built-in/Subsystem", c, "Position", [200 200 320 300]);
    gridPorts(c);
    gridMachineChoice(c, lib, tier);
    set_param(c, "VariantControl", "HPP_gridSource == 2");
    set_param(vs, "VariantActivationTime", "update diagram", "Description", ...
        "Grid source, chosen per run by HPP_gridSource (p.grid.source): Ideal (E behind Zg) or Machine " + ...
        "(synchronous machine with ST1C exciter and droop governor behind a line; f = its speed).");
end

function gridPorts(c)
    % the ports of the grid source and its choices
    add_block("simulink/Sources/In1", c + "/E_mag", "Port", "1", "Position", [20 20 50 34]);
    add_block("simulink/Sources/In1", c + "/P_poc", "Port", "2", "Position", [20 60 50 74]);
    add_block("simulink/Sinks/Out1", c + "/f", "Port", "1", "Position", [400 20 430 34]);
    add_block("nesl_utility/Connection Port", c + "/~", "Side", "Left", "Position", [20 240 50 260]);
end

function gridMachineChoice(c, lib, tier)
    % The grid as an aggregated synchronous machine (p.grid.sm, p.grid.sys;
    % gridParameters, deriveParameters/gridMachine), from Simscape library
    % blocks in the layout of the MathWorks grid-forming example (HPP_GFM):
    %   machine: Synchronous Machine Round Rotor (standard data, Ssys, Vpoc)
    %   AVR and Exciter: SM ST1C and the field circuit (pu); terminal
    %     voltage from Synchronous Machine Measurement; |v| and Ifd one step
    %     (p.sim.Ts) old (breaks the algebraic loop through the network)
    %   Governor and Prime Mover: Governor Type 1 (IEEE G1) as the droop
    %     governor (K = 1/R, servo T3 = Tg) and turbine (T4 = Tt), from
    %     Pref = P0; Machine Mechanical Power (H, Pm in pu
    %     of Ssys); Pm = Pmech + D (1 - w) - dist.dP from dist.t0
    %   start-up logic (orange "start-up" blocks): Pm = Te until sys.tStartupEnd, then offset frozen,
    %     measurements held at their initial values until sm.tMeasHold
    %   machine bus: system load (Dynamic Load, load PQ: P, Q with a load
    %     step); pi line (sm.line) to the POC (~)
    %   fault: the dip at the POC, three single-phase faults, each cleared
    %     at its current zero in EMT (faultGroup)
    % f = rotor speed [pu] at p.sim.Ts. The inputs E_mag, P_poc are unused.
    h = @(x) get_param(c + "/" + x, "PortHandles");
    sm = "p.grid.sm";
    for x = ["E_mag", "P_poc"]
        add_block("simulink/Sinks/Terminator", c + "/" + x + " unused");
        q = get_param(c + "/" + x, "Position");
        set_param(c + "/" + x + " unused", "Position", [q(3) + 30, q(2), q(3) + 45, q(4)]);
        add_line(c, x + "/1", x + " unused/1");
    end
    % ---- machine with its controls (left) ----
    L = "ee_lib/Electromechanical/Synchronous/";
    add_block(L + sprintf("Synchronous Machine\nRound Rotor"), c + "/machine", "Position", [600 160 720 280], ...
        "SRated", sm + ".S", "VRated", "p.grid.Vpoc", "FRated", "HPP_f0", "nPolePairs", "1", ...
        "param_option", "ee.enum.sm.parameterization.standard", "Vmag0", "p.grid.Vpoc*" + sm + ".V0", "Vang0", "0", ...
        "Pt0", sm + ".P0*" + sm + ".S", "Qt0", sm + ".Q0*" + sm + ".S");
    md = ["Ra", "Xl", "Xd", "Xq", "Xdd", "Xqd", "Xddd", "Xqdd", "Td0d", "Tq0d", "Td0dd", "Tq0dd"];
    for k = md, set_param(c + "/machine", k, sm + "." + k); end
    gmExciter(c + "/AVR and Exciter", [360 140 500 220], lib);
    gmGovernor(c + "/Governor and Prime Mover", [360 300 500 380], lib);
    startupNote(c, [300 40], "Start-up logic inside AVR and Exciter and Governor and Prime Mover; the HPPC's frequency meter (PLL) has its own.");
    add_block(sprintf("ee_lib/Connectors &\nReferences/Electrical Reference"), c + "/n gnd", "Position", [760 300 780 320]);
    mt = h("machine");                 % LConn fd+ fd- R C; RConn pu ~ n
    ex = h("AVR and Exciter");  gv = h("Governor and Prime Mover");
    add_line(c, ex.RConn(1), mt.LConn(1));  add_line(c, ex.RConn(2), mt.LConn(2));       % fd+, fd-
    add_line(c, gv.RConn(1), mt.LConn(3), "autorouting", "on");                          % R
    add_line(c, gv.RConn(2), mt.LConn(4), "autorouting", "on");                          % C
    add_line(c, mt.RConn(1), ex.LConn(1), "autorouting", "on");                          % pu
    add_line(c, mt.RConn(1), gv.LConn(1), "autorouting", "on");
    add_line(c, mt.RConn(3), h("n gnd").LConn(1), "autorouting", "on");
    % f out: rotor speed at p.sim.Ts
    add_block("simulink/Signal Attributes/Rate Transition", c + "/f to Ts", "OutPortSampleTime", "HPP_Ts", ...
        "Position", [560 345 590 375]);
    add_line(c, "Governor and Prime Mover/1", "f to Ts/1");
    set_param(c + "/f", "Position", [640 353 670 367]);
    add_line(c, "f to Ts/1", "f/1");
    % ---- machine bus: system load; pi line to the POC; fault at the POC ----
    gmLoad(c, lib, [920 400]);
    piBlock(c, "line", sm + ".line", sm + ".line.len", "HPP_f0", [1000 190 1090 250], lib);
    set_param(c + "/line", "Description", "Line machine bus -> POC, one pi section: series R-L = Zsc - jXs " + ...
        "(SCR at the POC kept), C/2 to ground at each end (p.grid.sm.line, xkm, ckm).");
    set_param(c + "/~", "Position", [1240 210 1270 230], "Orientation", "left");
    faultGroup(c + "/fault", [1150 320 1230 380], lib, tier);
    add_line(c, mt.RConn(2), h("line").LConn(1), "autorouting", "on");
    add_line(c, h("load").LConn(1), h("line").LConn(1), "autorouting", "on");
    add_line(c, h("line").RConn(1), h("~").RConn(1), "autorouting", "on");
    add_line(c, h("fault").LConn(1), h("line").RConn(1), "autorouting", "on");
    set_param(c, "Description", "Grid as an aggregated synchronous machine (round rotor, p.grid.sm, inertia p.grid.sys.H " + ...
        "on Ssys), Simscape library blocks: ST1C exciter, IEEE G1 governor and turbine from the operating point, " + ...
        "Machine Mechanical Power; a Dynamic Load at its bus (P, Q with a load step) and a pi line to the POC " + ...
        "(SCR unchanged); the dip is a three-phase R-L fault (three single-phase Fault blocks, each cleared at its " + ...
        "current zero in EMT) at the POC. f = its speed.");
    gridMachineLayouts(c);
end

function gmExciter(b, pos, lib)
    % AVR and Exciter (as in HPP_GFM): physical ports pu (left; the
    % machine's measurement port), fd+, fd- (right). Terminal voltage
    % (Synchronous Machine Measurement, output 14) and Ifd, each at
    % p.sim.Ts and one step old -> SM ST1C (V_REF = p.grid.sm.Vref) -> Efd
    % -> Synchronous Machine Field Circuit (pu) -> fd+, fd-.
    sm = "p.grid.sm";
    add_block("built-in/Subsystem", b, "Position", pos);
    h = @(x) get_param(b + "/" + x, "PortHandles");
    add_block("nesl_utility/Connection Port", b + "/pu", "Side", "Left", "Port", "1", "Position", [20 63 50 77]);
    add_block("nesl_utility/Connection Port", b + "/fd+", "Side", "Right", "Port", "2", "Orientation", "left", ...
        "Position", [900 143 930 157]);
    add_block("nesl_utility/Connection Port", b + "/fd-", "Side", "Right", "Port", "3", "Orientation", "left", ...
        "Position", [900 203 930 217]);
    add_block(lib("Electromechanical/Synchronous/Synchronous Machine Measurement"), b + "/V_T meas", ...
        "output_idx", "14", "Position", [80 60 120 80]);
    add_line(b, h("pu").RConn(1), h("V_T meas").LConn(1));
    add_block("nesl_utility/PS-Simulink Converter", b + "/V_T", "Position", [150 63 165 77]);
    add_line(b, h("V_T meas").RConn(1), h("V_T").LConn(1));
    add_block("ee_sl_lib/SM Control/SM ST1C", b + "/ST1C", "Position", [400 30 520 310], "E_FD0", sm + ".Efd0", "Ts", "HPP_Ts");
    add_block(sprintf("ee_lib/Electromechanical/Synchronous/Synchronous Machine\nField Circuit"), b + "/field", ...
        "Position", [700 130 790 230], "unit_option", "ee.enum.unit.pu", "SRated", sm + ".S", "FRated", "HPP_f0", ...
        "parameterization_option", "ee.enum.sm.parameterization.standard");
    for k = ["Xl", "Xd", "Xdd", "Xddd", "Td0d", "Td0dd"], set_param(b + "/field", k, sm + "." + k); end
    add_block("nesl_utility/PS-Simulink Converter", b + "/Ifd", "Orientation", "left", "Position", [630 205 645 220]);
    add_line(b, h("field").LConn(2), h("Ifd").LConn(1));
    % V_T, Ifd: to p.sim.Ts, start-up hold (the Simscape measurements read
    % 0 at t = 0, which drove ST1C to its ceiling), one step old
    src = ["V_T", "Ifd"];  rp = [3 10];  y = [70 290];  v0 = [sm + ".V0", sm + ".Efd0"];
    for k = 1:2
        add_block("simulink/Signal Attributes/Rate Transition", b + "/" + src(k) + " to Ts", "OutPortSampleTime", "HPP_Ts", ...
            "Position", [180, y(k) - 12, 205, y(k) + 12]);
        startupHold(b + "/start-up " + src(k), [225, y(k) - 15, 275, y(k) + 15], v0(k), sm + ".tMeasHold", "HPP_Ts");
        add_block("simulink/Discrete/Unit Delay", b + "/" + src(k) + " old", "SampleTime", "HPP_Ts", ...
            "InitialCondition", v0(k), "Position", [295, y(k) - 15, 325, y(k) + 15]);
        add_line(b, src(k) + "/1", src(k) + " to Ts/1", "autorouting", "smart");
        add_line(b, src(k) + " to Ts/1", "start-up " + src(k) + "/1");
        add_line(b, "start-up " + src(k) + "/1", src(k) + " old/1");
        add_line(b, src(k) + " old/1", "ST1C/" + rp(k), "autorouting", "smart");
    end
    exIn = ["V_REF", "V_S", "I_T", "V_OEL", "V_UEL", "V_SCLsum", "V_SCLoel", "V_SCLuel"];  exPort = [1 2 4 5 6 7 8 9];
    for k = 1:numel(exIn)
        v = "0";  if exIn(k) == "V_REF", v = sm + ".Vref"; end
        q = get_param(get_param(b + "/ST1C", "PortHandles").Inport(exPort(k)), "Position");
        add_block("simulink/Sources/Constant", b + "/" + exIn(k), "Value", v, "ShowName", "off", ...
            "Position", [q(1) - 70, q(2) - 8, q(1) - 30, q(2) + 8]);
        add_line(b, exIn(k) + "/1", "ST1C/" + exPort(k));
    end
    add_block("nesl_utility/Simulink-PS Converter", b + "/Efd", "Position", [620 145 635 160]);
    add_line(b, "ST1C/1", "Efd/1", "autorouting", "smart");
    add_line(b, h("Efd").RConn(1), h("field").LConn(1));
    add_line(b, h("field").RConn(1), h("fd+").RConn(1));
    add_line(b, h("field").RConn(2), h("fd-").RConn(1));
    startupNote(b, [180 -60], "V_T and Ifd held at V0, Efd0 until p.grid.sm.tMeasHold.");
    set_param(b, "Description", "AVR and Exciter: SM ST1C (IEEE 421.5), V_REF = p.grid.sm.Vref; terminal voltage " + ...
        "(Synchronous Machine Measurement) and Ifd one step old, held at V0, Efd0 until sm.tMeasHold (start-up); " + ...
        "field circuit (pu) to fd+, fd-.");
end

function gmGovernor(b, pos, lib)
    % Governor and Prime Mover (as in HPP_GFM): physical ports pu (left;
    % the machine's measurement port), R, C (right; rotor and case); out 1
    % rotor speed w [pu]. Governor Type 1 (IEEE G1) as droop governor and
    % turbine: K = 1/R, no lead-lag (T1 = T2 = 0), servo T3 = Tg, one stage
    % T4 = Tt (K1 = 1, no reheat), no deadband or limits; Pref = P0 and
    % output P0 at the start; turbine power = its output + the start-up
    % offset. Pm = Pmech + D (1 - w[k-1]) (load damping:
    % Machine Mechanical Power's own damper acts on the absolute speed; w one
    % network step old against the algebraic loop through Simscape) -
    % dist.dP from dist.t0 -> start-up balance -> Machine Mechanical Power
    % (H on Ssys, Pm in pu) -> R, C.
    % Start-up balance (startupBalance): until sys.tStartupEnd the shaft power is
    % the machine's electrical torque Te (pu, one network step old), so the
    % rotor does not accelerate while the HPP and the network settle; at
    % tStartupEnd the difference Te - Pm is frozen and added on from then on, so
    % the governor takes over from a balanced system at 50 Hz (as P_hold of
    % the ideal source's swing equation).
    sm = "p.grid.sm";  sys = "p.grid.sys";
    add_block("built-in/Subsystem", b, "Position", pos);
    h = @(x) get_param(b + "/" + x, "PortHandles");
    add_block("nesl_utility/Connection Port", b + "/pu", "Side", "Left", "Port", "1", "Position", [20 63 50 77]);
    add_block("nesl_utility/Connection Port", b + "/R", "Side", "Right", "Port", "2", "Orientation", "left", ...
        "Position", [1060 143 1090 157]);
    add_block("nesl_utility/Connection Port", b + "/C", "Side", "Right", "Port", "3", "Orientation", "left", ...
        "Position", [1060 203 1090 217]);
    add_block("simulink/Sinks/Out1", b + "/w", "Port", "1", "Position", [300 323 330 337]);
    add_block(lib("Electromechanical/Synchronous/Synchronous Machine Measurement"), b + "/w meas", ...
        "output_idx", "4", "Position", [80 60 120 80]);
    add_line(b, h("pu").RConn(1), h("w meas").LConn(1));
    add_block("nesl_utility/PS-Simulink Converter", b + "/speed", "Position", [150 63 165 77]);
    add_line(b, h("w meas").RConn(1), h("speed").LConn(1));
    add_line(b, "speed/1", "w/1", "autorouting", "smart");
    add_block("simulink/Sources/Constant", b + "/Pref", "Value", sm + ".P0", "Position", [180 120 230 140]);
    add_block("ee_sl_lib/Turbine-Governors/Governor Type 1", b + "/G1", "Position", [300 50 420 150], ...
        "pu_speed_reference", "1", "pu_torque0", sm + ".P0", "Ts", "-1", "K", "1/" + sys + ".R", ...
        "T_1", "0", "T_2", "0", "T_3", sys + ".Tg", "U_o", "100", "U_c", "-100", "P_max", "100", "P_min", "-100", ...
        "T_4", sys + ".Tt", "K_1", "1", "K_2", "0", "T_5", "1", "K_3", "0", "K_4", "0", "T_6", "1", "K_5", "0", ...
        "K_6", "0", "T_7", "1", "K_7", "0", "K_8", "0", "db1", "0");
    add_line(b, "speed/1", "G1/1", "autorouting", "smart");
    add_line(b, "Pref/1", "G1/2", "autorouting", "smart");
    add_block("simulink/Math Operations/Sum", b + "/Pmech", "Inputs", "|++", "IconShape", "round", "ShowName", "off", ...
        "Position", [470 80 490 100]);
    add_line(b, "G1/1", "Pmech/1", "autorouting", "smart");  add_line(b, "G1/2", "Pmech/2", "autorouting", "smart");
    % load damping D (1 - w)
    add_block("simulink/Sources/Constant", b + "/one", "Value", "1", "Position", [180 230 210 250]);
    add_block("simulink/Math Operations/Sum", b + "/1 - w", "Inputs", "|+-", "IconShape", "round", "ShowName", "off", ...
        "Position", [250 230 270 250]);
    % (speed one network step old: Pm -> Simscape -> speed is direct
    % feedthrough, an algebraic loop otherwise)
    add_block("simulink/Discrete/Unit Delay", b + "/w[k-1]", "SampleTime", "HPP_Tnet", "InitialCondition", "1", ...
        "Position", [180 270 210 300]);
    add_line(b, "speed/1", "w[k-1]/1", "autorouting", "smart");
    add_line(b, "one/1", "1 - w/1");  add_line(b, "w[k-1]/1", "1 - w/2", "autorouting", "smart");
    add_block("simulink/Math Operations/Gain", b + "/D", "Gain", sys + ".D", "Position", [310 225 350 255]);
    add_line(b, "1 - w/1", "D/1");
    add_block("simulink/Sources/Step", b + "/disturbance", "Time", sys + ".dist.t0", "Before", "0", ...
        "After", sys + ".dist.dP", "SampleTime", "HPP_Ts", "Position", [460 260 490 290]);
    add_block("simulink/Math Operations/Sum", b + "/Pm", "Inputs", "|++-", "IconShape", "round", "ShowName", "off", ...
        "Position", [540 140 560 160]);
    add_line(b, "Pmech/1", "Pm/1", "autorouting", "smart");  add_line(b, "D/1", "Pm/2", "autorouting", "smart");
    add_line(b, "disturbance/1", "Pm/3", "autorouting", "smart");
    % start-up balance: electrical torque Te from the machine's measurement
    % port (not the terminal power: the shaft also covers the stator losses)
    add_block(lib("Electromechanical/Synchronous/Synchronous Machine Measurement"), b + "/Te meas", ...
        "output_idx", "3", "Position", [80 390 120 410]);
    add_line(b, h("pu").RConn(1), h("Te meas").LConn(1), "autorouting", "smart");
    add_block("nesl_utility/PS-Simulink Converter", b + "/Te", "Position", [150 393 165 407]);
    add_line(b, h("Te meas").RConn(1), h("Te").LConn(1));
    startupBalance(b + "/start-up balance", [610 125 700 205]);
    add_line(b, "Pm/1", "start-up balance/1", "autorouting", "smart");
    add_line(b, "Te/1", "start-up balance/2", "autorouting", "smart");
    % turbine power = G1 output + start-up offset: G1 is linear here (no
    % deadband, limits +-100 pu), so this is exactly a turbine started at
    % the balanced power of tStartupEnd (not so if its limits or deadband are used)
    add_block("simulink/Math Operations/Sum", b + "/turbine power", "Inputs", "++", "Position", [760 290 790 320]);
    add_line(b, "Pmech/1", "turbine power/1", "autorouting", "smart");
    add_line(b, "start-up balance/2", "turbine power/2", "autorouting", "smart");
    add_block("simulink/Sinks/Terminator", b + "/turbine power out", "ShowName", "off", "Position", [830 295 850 315]);
    add_line(b, "turbine power/1", "turbine power out/1");
    add_block("nesl_utility/Simulink-PS Converter", b + "/Pm in", "Position", [740 143 755 158]);
    add_line(b, "start-up balance/1", "Pm in/1", "autorouting", "smart");
    add_block(lib("Electromechanical/Mechanical/Machine Mechanical Power"), b + "/mechanics", ...
        "Position", [800 120 900 240], "SRated", sm + ".S", "FRated", "HPP_f0", "nPolePairs", "1", ...
        "inputUnit", "ee.enum.unit.pu", "inertia_option", "2", "H", sys + ".H", "damper_option", "2", "pu_D", "0", ...
        "initialization_option", "2", "fMechanical0", "HPP_f0", "fElectrical0", "HPP_f0");
    add_line(b, h("Pm in").RConn(1), h("mechanics").LConn(1));
    add_line(b, h("mechanics").RConn(1), h("R").RConn(1));
    add_line(b, h("mechanics").RConn(2), h("C").RConn(1));
    % (no Mechanical Rotational Reference on C: with one, the
    % frequency-and-time initial conditions do not converge, smProbeFT
    % 2026-12-08; the block holds its own reference, as in HPP_GFM)
    startupNote(b, [560 30], "Shaft power = electrical torque until p.grid.sys.tStartupEnd, then the offset is frozen.");
    set_param(b, "Description", "Governor and Prime Mover: Governor Type 1 (IEEE G1: K = 1/R, servo T3 = Tg, " + ...
        "turbine T4 = Tt) from Pref = P0; turbine power = G1 + start-up offset; Pm = Pmech + D (1 - w) - disturbance -> " + ...
        "start-up balance (Pm = Te until sys.tStartupEnd, then the offset frozen) -> Machine Mechanical Power " + ...
        "(H on Ssys); out w = rotor speed [pu].");
end

% --- start-up logic of the grid machine (2026-12-09) ------------------------
% Blocks that only act at the start of a run, so that the grid machine
% starts in steady state. Named "start-up ...", orange.

function startupHold(b, pos, v0, tEnd, Ts)
    % start-up hold: y = v0 until tEnd, then y = u (at sample time Ts).
    % For Simscape measurements, which read 0 at t = 0.
    add_block("built-in/Subsystem", b, "Position", pos);
    add_block("simulink/Sources/In1", b + "/u", "Position", [20 43 50 57]);
    add_block("simulink/Sources/Digital Clock", b + "/t", "SampleTime", Ts, "Position", [20 90 60 110]);
    add_block("simulink/Sources/Constant", b + "/initial value", "Value", v0, "Position", [20 140 80 160]);
    add_block("simulink/Signal Routing/Switch", b + "/t >= tEnd", "Criteria", "u2 >= Threshold", ...
        "Threshold", tEnd, "Position", [140 40 180 160]);
    add_block("simulink/Sinks/Out1", b + "/y", "Position", [230 93 260 107]);
    add_line(b, "u/1", "t >= tEnd/1");  add_line(b, "t/1", "t >= tEnd/2");
    add_line(b, "initial value/1", "t >= tEnd/3");  add_line(b, "t >= tEnd/1", "y/1");
    markStartup(b, "output = " + v0 + " until t = " + tEnd + ", then the input (the Simscape measurement reads 0 at t = 0).");
end

function startupBalance(b, pos)
    % start-up balance: in 1 Pm (governor, damping, disturbance), in 2 Te
    % (machine electrical torque, pu). Until sys.tStartupEnd: out = Te[k-1] (shaft
    % torque = electrical torque at w = 1: the rotor does not accelerate,
    % and a small speed error corrects itself as Machine Mechanical Power
    % applies Pm / w; Te held at P0 until sm.tMeasHold, as the measurement
    % reads 0 at t = 0); offset = Te[k-1] - Pm is tracked. From tStartupEnd: out 1
    % = Pm + offset, offset frozen at its tStartupEnd value (bumpless: the governor
    % takes over from a balanced system). Out 2: the offset. As G1 is
    % linear, Pm + offset is exactly a turbine started at the balanced
    % power, whatever tStartupEnd.
    sm = "p.grid.sm";  sys = "p.grid.sys";
    add_block("built-in/Subsystem", b, "Position", pos);
    pb = @(lib, nm, xy, varargin) add_block(lib, b + "/" + nm, "Position", xy, varargin{:});
    ln = @(a, z) add_line(b, a, z, "autorouting", "smart");
    pb("simulink/Sources/In1", "Pm", [20 43 50 57]);
    pb("simulink/Sources/In1", "Te", [20 183 50 197], "Port", "2");
    startupHold(b + "/start-up Te", [90 175 140 205], sm + ".P0", sm + ".tMeasHold", "HPP_Tnet");
    pb("simulink/Discrete/Unit Delay", "Te[k-1]", [170 175 200 205], "SampleTime", "HPP_Tnet", "InitialCondition", sm + ".P0");
    pb("simulink/Math Operations/Sum", "Te - Pm", [250 120 270 140], "Inputs", "|-+", "IconShape", "round", "ShowName", "off");
    pb("simulink/Sources/Digital Clock", "t", [170 240 210 260], "SampleTime", "HPP_Tnet");
    pb("simulink/Signal Routing/Switch", "t >= tStartupEnd: hold", [330 110 370 260], "Criteria", "u2 >= Threshold", "Threshold", sys + ".tStartupEnd");
    pb("simulink/Discrete/Unit Delay", "offset[k-1]", [330 300 360 330], "SampleTime", "HPP_Tnet", "InitialCondition", "0", ...
        "Orientation", "left");
    pb("simulink/Math Operations/Sum", "Pm + offset", [430 40 450 60], "Inputs", "|++", "IconShape", "round", "ShowName", "off");
    pb("simulink/Sinks/Out1", "Pm out", [500 43 530 57]);
    pb("simulink/Sinks/Out1", "offset", [500 178 530 192], "Port", "2");
    ln("t >= tStartupEnd: hold/1", "offset/1");
    ln("Te/1", "start-up Te/1");  ln("start-up Te/1", "Te[k-1]/1");
    ln("Pm/1", "Te - Pm/1");  ln("Te[k-1]/1", "Te - Pm/2");
    ln("offset[k-1]/1", "t >= tStartupEnd: hold/1");  ln("t/1", "t >= tStartupEnd: hold/2");  ln("Te - Pm/1", "t >= tStartupEnd: hold/3");
    ln("t >= tStartupEnd: hold/1", "offset[k-1]/1");
    ln("Pm/1", "Pm + offset/1");  ln("t >= tStartupEnd: hold/1", "Pm + offset/2");  ln("Pm + offset/1", "Pm out/1");
    markStartup(b, "until p.grid.sys.tStartupEnd the shaft power is the electrical torque " + ...
        "(Pm out = Te[k-1]; no acceleration while the HPP ramps up); from tStartupEnd Pm out = Pm + offset, offset = Te - Pm " + ...
        "frozen at tStartupEnd (out 2). G1 is linear, so this equals a turbine started at the balanced power.");
end

function gmLoad(c, lib, xy)
    % system load at the machine bus: Dynamic Load (Three-Phase), LConn 1
    % network, 2 P, 3 Q; constant P, Q down to loadVmin, constant Z below;
    % P, Q from "load PQ" (Pload, Qload and the load step, tunable)
    sm = "p.grid.sm";  h = @(x) get_param(c + "/" + x, "PortHandles");
    x = xy(1);  y = xy(2);
    add_block(lib("Passive/Dynamic Load (Three-Phase)"), c + "/load", "Position", [x y x + 60 y + 80], ...
        "FRated", "HPP_f0", "Vline_rms_min", sm + ".loadVmin*p.grid.Vpoc", "Vline_rms_min_unit", "V", ...
        "Vline_rms_ini", sm + ".V0*p.grid.Vpoc", "Vline_rms_ini_unit", "V", "gmin", "1e-6");
    lpq = c + "/load PQ";
    newSub(lpq, [x - 100, y - 90, x - 20, y - 30], string.empty, ["P", "Q"]);
    pq = ["P", "Q"];
    for k = 1:2
        yy = 40 + 100*(k - 1);
        add_block("simulink/Sources/Constant", lpq + "/" + pq(k) + "0", "Value", sm + "." + pq(k) + "load", ...
            "Position", [40 yy 100 yy + 20]);
        add_block("simulink/Sources/Step", lpq + "/" + pq(k) + " step", "Time", sm + ".step.t0", "Before", "0", ...
            "After", sm + ".step.d" + pq(k), "SampleTime", "HPP_Tnet", "Position", [40 yy + 40 70 yy + 70]);
        add_block("simulink/Math Operations/Sum", lpq + "/" + pq(k) + " sum", "Inputs", "|++", "IconShape", "round", ...
            "ShowName", "off", "Position", [130 yy + 25 150 yy + 45]);
        add_block("simulink/Math Operations/Gain", lpq + "/" + pq(k) + " to W", "Gain", sm + ".S", ...
            "Position", [180 yy + 20 230 yy + 50]);
        set_param(lpq + "/" + pq(k), "Position", [270 yy + 28 300 yy + 42]);
        add_line(lpq, pq(k) + "0/1", pq(k) + " sum/1", "autorouting", "smart");
        add_line(lpq, pq(k) + " step/1", pq(k) + " sum/2", "autorouting", "smart");
        add_line(lpq, pq(k) + " sum/1", pq(k) + " to W/1");
        add_line(lpq, pq(k) + " to W/1", pq(k) + "/1");
        % (the load's P, Q ports are on its top: converters above them)
        lp = get_param(get_param(c + "/load", "PortHandles").LConn(k + 1), "Position");
        add_block("nesl_utility/Simulink-PS Converter", c + "/load " + pq(k), "Unit", "W", "Orientation", "down", ...
            "Position", [lp(1) - 7, lp(2) - 45, lp(1) + 8, lp(2) - 30]);
        add_line(c, "load PQ/" + k, "load " + pq(k) + "/1", "autorouting", "smart");
        add_line(c, h("load " + pq(k)).RConn(1), get_param(c + "/load", "PortHandles").LConn(k + 1));
    end
    set_param(lpq, "Description", "System load [W, var]: (Pload + dP, Qload + dQ from step.t0) Ssys.");
end

function faultGroup(b, pos, lib, tier)
    % fault (subsystem, physical port POC on the left): the dip, a
    % three-phase fault to ground at the POC through Zf = Zsc (1 - depth) /
    % depth (R-L with the grid's X/R): the POC voltage drops to about
    % 1 - depth with almost no phase jump (as E behind Zg with the ideal
    % source; a resistive fault rotates the POC voltage by ~50 deg and the
    % converters' PLLs then lose the angle at onset and clearing); the line
    % limits the machine's fault current. POC -> current sensor -> three
    % single-phase Fault blocks (1 mOhm faulted, 1 MOhm open) -> Zf ->
    % ground, each fault triggered by fault control: on from dip.t0 to
    % dip.t0 + dip.dur; in EMT each phase then clears at its next current
    % zero, as an arc or a breaker; in phasor mode all at once. The order
    % (switch first, R-L behind), the finite open resistance and the
    % current-zero clearing are needed: an R-L in front of an open fault, or
    % an infinite open resistance, makes Simscape's EMT start-up fail (the
    % machine starts at 0 V); clearing an inductive current mid-cycle
    % spikes to ~100 pu (Fault (Three-Phase) with one trigger: 106 pu).
    sm = "p.grid.sm";
    add_block("built-in/Subsystem", b, "Position", pos);
    h = @(x) get_param(b + "/" + x, "PortHandles");
    add_block("nesl_utility/Connection Port", b + "/POC", "Side", "Left", "Port", "1", "Position", [20 53 50 67]);
    add_block(lib("Sensors & Transducers/Current Sensor (Three-Phase)"), b + "/fault i sensor", ...
        "Position", [90 40 130 80]);
    add_block("nesl_utility/PS-Simulink Converter", b + "/fault i", "Unit", "A", "Position", [150 40 170 60]);
    % layout: split -> three faults 70 px apart (trigger converters just
    % left of their F ports) -> join -> Zf -> ground; fault control below
    add_block(sprintf("ee_lib/Connectors &\nReferences/Phase Splitter"), b + "/fault split", ...
        "Position", [60 100 90 280]);
    fp = ["a", "b", "c"];
    for k = 1:3
        y = 100 + 70*(k-1);
        add_block("ee_lib/Utilities/Fault", b + "/fault " + fp(k), "R_unfaulted", "1e6", "R_faulted", "1e-3", ...
            "enable_temporal_fault", "ee.enum.enable.no", "enable_external_fault", "ee.enum.enable.yes", ...
            "fault_condition", "ee.enum.fault_condition.fgt", "fault_threshold", "0.5", ...
            "fault_resettable", "ee.enum.enable.yes", "Position", [200, y, 250, y + 40]);
        pf = get_param(get_param(b + "/fault " + fp(k), "PortHandles").LConn(2), "Position");
        add_block("nesl_utility/Simulink-PS Converter", b + "/fault in " + fp(k), "ShowName", "off", ...
            "Position", [pf(1) - 45, pf(2) - 7, pf(1) - 30, pf(2) + 8]);
    end
    add_block(sprintf("ee_lib/Connectors &\nReferences/Phase Splitter"), b + "/fault join", ...
        "Orientation", "left", "Position", [310 100 340 280]);
    add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), b + "/fault Z", "component_structure", ...
        "ee.enum.rlc.structure.SeriesRL", "R_conf", "runtime", "L_conf", "runtime", "R", sm + ".Rfault", ...
        "L", sm + ".Lfault", "Orientation", "down", "Position", [390 165 440 215]);
    add_block(lib("Connectors & References/Grounded Neutral (Three-Phase)"), b + "/fault gn", "Position", [400 260 430 275]);
    faultControl(b + "/fault control", [-40 330 60 420], tier);
    % POC -> i sensor (LConn 1 ~1; RConn 1 I, 2 ~2) -> split -> fault a, b,
    % c (+ LConn 1, F LConn 2; - RConn 1) -> join -> fault Z -> ground;
    % fault control: i -> trigger per phase
    add_line(b, h("POC").RConn(1), h("fault i sensor").LConn(1), "autorouting", "on");
    add_line(b, h("fault i sensor").RConn(2), h("fault split").LConn(1), "autorouting", "on");
    add_line(b, h("fault i sensor").RConn(1), h("fault i").LConn(1), "autorouting", "on");
    add_line(b, "fault i/1", "fault control/1", "autorouting", "smart");
    for k = 1:3
        f = "fault " + fp(k);
        add_line(b, h("fault split").RConn(k), h(f).LConn(1), "autorouting", "on");
        add_line(b, h(f).RConn(1), h("fault join").RConn(k), "autorouting", "on");
        add_line(b, "fault control/" + k, "fault in " + fp(k) + "/1", "autorouting", "smart");
        add_line(b, h("fault in " + fp(k)).RConn(1), h(f).LConn(2), "autorouting", "on");
    end
    add_line(b, h("fault join").LConn(1), h("fault Z").LConn(1), "autorouting", "on");
    add_line(b, h("fault Z").RConn(1), h("fault gn").LConn(1), "autorouting", "on");
    set_param(b, "Description", "Dip: three-phase R-L fault to ground at the POC (Zf = Zsc (1 - depth)/depth), " + ...
        "three single-phase Fault blocks, on from dip.t0 to dip.t0 + dip.dur, each phase cleared at its current " + ...
        "zero in EMT (fault control).");
end

function faultControl(b, pos, tier)
    % Trigger of the three single-phase faults of the grid machine (1 =
    % faulted), at the network step: on from dip.t0 to dip.t0 + dip.dur
    % (p.grid.sm.faultOn: a dip at all); in the EMT tier each
    % phase then stays on until its current changes sign (current zero, as
    % an arc or a breaker): f = window | (emt & after & f[k-1] & ~zc),
    % zc = sign(i[k-1]) ~= sign(i[k-2]) (the fault currents one and two
    % steps old: no algebraic loop through the network). In 1 i_abc [A];
    % out 1-3 f_a, f_b, f_c.
    add_block("built-in/Subsystem", b, "Position", pos);
    T = "HPP_Tnet";
    add_block("simulink/Sources/In1", b + "/i", "Port", "1", "Position", [20 203 50 217]);
    % window, after
    add_block("simulink/Sources/Step", b + "/on", "Time", "p.grid.dip.t0", "Before", "0", ...
        "After", "p.grid.sm.faultOn", "SampleTime", T, "Position", [100 40 130 70]);
    add_block("simulink/Sources/Step", b + "/off", "Time", "p.grid.dip.t0 + p.grid.dip.dur", "Before", "0", ...
        "After", "p.grid.sm.faultOn", "SampleTime", T, "Position", [100 100 130 130]);
    add_block("simulink/Math Operations/Sum", b + "/window", "Inputs", "|+-", "IconShape", "round", ...
        "Position", [170 45 190 65]);
    add_line(b, "on/1", "window/1");  add_line(b, "off/1", "window/2", "autorouting", "smart");
    add_block("simulink/Logic and Bit Operations/Compare To Constant", b + "/in window", "relop", ">", ...
        "const", "0.5", "Position", [220 40 270 70]);
    add_line(b, "window/1", "in window/1");
    add_block("simulink/Logic and Bit Operations/Compare To Constant", b + "/after", "relop", ">", ...
        "const", "0.5", "Position", [220 100 270 130]);
    add_line(b, "off/1", "after/1", "autorouting", "smart");
    add_block("simulink/Sources/Constant", b + "/EMT", "Value", string(double(tier == "emt")), "OutDataTypeStr", "boolean", ...
        "SampleTime", T, "Position", [220 150 270 170]);
    % current zero: sign change between the last two steps
    add_block("simulink/Discrete/Unit Delay", b + "/i[k-1]", "SampleTime", T, "InitialCondition", "[0 0 0]", ...
        "Position", [80 195 110 225]);
    add_block("simulink/Discrete/Unit Delay", b + "/i[k-2]", "SampleTime", T, "InitialCondition", "[0 0 0]", ...
        "Position", [140 240 170 270]);
    add_line(b, "i/1", "i[k-1]/1");  add_line(b, "i[k-1]/1", "i[k-2]/1", "autorouting", "smart");
    add_block("simulink/Math Operations/Sign", b + "/sign 1", "Position", [200 195 230 225]);
    add_block("simulink/Math Operations/Sign", b + "/sign 2", "Position", [200 240 230 270]);
    add_line(b, "i[k-1]/1", "sign 1/1");  add_line(b, "i[k-2]/1", "sign 2/1");
    add_block("simulink/Logic and Bit Operations/Relational Operator", b + "/same sign", "Operator", "==", ...
        "Position", [260 200 290 260]);
    add_line(b, "sign 1/1", "same sign/1");  add_line(b, "sign 2/1", "same sign/2");
    % f = window | (EMT & after & f[k-1] & same sign)
    add_block("simulink/Discrete/Unit Delay", b + "/f[k-1]", "SampleTime", T, "InitialCondition", "[0 0 0]", ...
        "Orientation", "left", "Position", [380 300 410 330]);
    add_block("simulink/Signal Attributes/Data Type Conversion", b + "/f bool", "OutDataTypeStr", "boolean", ...
        "Position", [300 300 340 330], "Orientation", "left");
    add_block("simulink/Logic and Bit Operations/Logical Operator", b + "/hold", "Operator", "AND", ...
        "Inputs", "4", "Position", [340 110 370 270]);
    add_line(b, "after/1", "hold/1", "autorouting", "smart");  add_line(b, "EMT/1", "hold/2", "autorouting", "smart");
    add_line(b, "f bool/1", "hold/3", "autorouting", "smart");  add_line(b, "same sign/1", "hold/4", "autorouting", "smart");
    add_block("simulink/Logic and Bit Operations/Logical Operator", b + "/f", "Operator", "OR", ...
        "Inputs", "2", "Position", [420 50 450 180]);
    add_line(b, "in window/1", "f/1", "autorouting", "smart");  add_line(b, "hold/1", "f/2", "autorouting", "smart");
    add_block("simulink/Signal Attributes/Data Type Conversion", b + "/to double", "OutDataTypeStr", "double", ...
        "Position", [480 100 520 130]);
    add_line(b, "f/1", "to double/1");
    add_line(b, "to double/1", "f[k-1]/1", "autorouting", "smart");  add_line(b, "f[k-1]/1", "f bool/1");
    add_block("simulink/Signal Routing/Demux", b + "/abc", "Outputs", "3", "Position", [560 70 565 160]);
    add_line(b, "to double/1", "abc/1");
    n = ["f_a", "f_b", "f_c"];
    for k = 1:3
        add_block("simulink/Sinks/Out1", b + "/" + n(k), "Port", num2str(k), "Position", [610, 73 + 30*(k-1), 640, 87 + 30*(k-1)]);
        add_line(b, "abc/" + k, n(k) + "/1");
    end
    set_param(b, "Description", "Fault trigger per phase: on from dip.t0 to dip.t0 + dip.dur; in EMT each phase " + ...
        "clears at its next current zero after that (an arc or a breaker), in phasor mode all at once.");
end

function gridMachineLayouts(c)
    % layout of the grid machine (2026-12-08, Simscape blocks in sub-blocks
    % as in HPP_GFM): coded places; the hand layout of the fault control
    % (captureLayout, models/layout/grid_machine/fault control.json) is
    % applied inside the fault sub-block. The older captured layouts of this
    % level and of the custom governor, exciter and terminal voltage
    % (main.json, governor.json, exciter.json, terminal voltage.json) no
    % longer match and are not read; capture a new one after tidying.
    d = fullfile(currentProject().RootFolder, "models", "layout", "grid_machine");
    f = fullfile(d, "fault control.json");
    if isfile(f) && getSimulinkBlockHandle(c + "/fault/fault control") ~= -1
        applyLayout(c + "/fault/fault control", f);
    end
    for b = [c, c + "/AVR and Exciter", c + "/Governor and Prime Mover", c + "/fault", c + "/load PQ"]
        L = find_system(b, "SearchDepth", 1, "FindAll", "on", "Type", "line");
        try
            Simulink.BlockDiagram.routeLine(L);
        catch
        end
    end
end

function newSub(b, pos, ins, outs)
    % empty subsystem with the named in- and outports
    add_block("built-in/Subsystem", b, "Position", pos);
    for k = 1:numel(ins)
        add_block("simulink/Sources/In1", b + "/" + ins(k), "Port", num2str(k), "Position", [20 40*k 50 40*k + 14]);
    end
    for k = 1:numel(outs)
        add_block("simulink/Sinks/Out1", b + "/" + outs(k), "Port", num2str(k), "Position", [600 40*k 630 40*k + 14]);
    end
end

function solverVariant(vs, pos, tier)
    % Solver Configuration of the Simscape network, by tier:
    %   RMS: frequency-and-time (phasor) mode, local backward Euler, step
    %        HPP_Tnet = p.sim.Ts (or p.net.phasorTs)
    %   EMT: a Variant Subsystem, time mode, local solver step p.net.emtTs
    %        (the model's fixed step netSolverStep(p) follows), backward
    %        Euler (HPP_emtSolver 1), trapezoidal rule (2) or partitioning
    %        solver (3) (p.net.emtSolver, emtSolverCode)
    % All: fixed-step local solver, fixed cost.
    if tier ~= "emt"
        add_block("built-in/Subsystem", vs, "Position", pos);
        solverChoice(vs, "NE_FREQUENCY_TIME_EF", "NE_BACKWARD_EULER_ADVANCER");
        set_param(vs, "Description", "Simscape solver (RMS tier): frequency-and-time (phasor) mode, " + ...
            "backward Euler, step HPP_Tnet.");
        return
    end
    add_block("simulink/Ports & Subsystems/Variant Subsystem", vs, "Position", pos);
    for b = string(find_system(vs, "SearchDepth", 1, "MatchFilter", @Simulink.match.allVariants, "Type", "Block"))'
        if b ~= vs, delete_block(b); end
    end
    L = find_system(vs, "SearchDepth", 1, "FindAll", "on", "Type", "line");
    if ~isempty(L), delete_line(L); end
    add_block("nesl_utility/Connection Port", vs + "/~", "Side", "Right", "Position", [300 60 330 80]);
    names = ["EMT", "EMT trapezoidal", "EMT partitioning"];   % step HPP_Tnet = netSolverStep(p)
    adv = ["NE_BACKWARD_EULER_ADVANCER", "NE_TRAPEZOIDAL_ADVANCER", "NE_PARTITIONING_ADVANCER"];
    for j = 1:numel(names)
        c = vs + "/" + names(j);
        add_block("built-in/Subsystem", c, "Position", [100, 30 + 80*(j-1), 200, 80 + 80*(j-1)]);
        solverChoice(c, "NE_TIME_EF", adv(j));
        set_param(c, "VariantControl", "HPP_emtSolver == " + j);
    end
    set_param(vs, "VariantActivationTime", "update diagram", "Description", ...
        "Simscape solver (EMT tier), chosen per run by HPP_emtSolver (p.net.emtSolver): time mode, step " + ...
        "p.net.emtTs, backward Euler (1), trapezoidal rule (2) or partitioning solver (3). See emtSolverCode.");
end

function solverChoice(c, ef, adv)
    % a Solver Configuration (fixed-step local solver, fixed cost) and its
    % connection port ~ in the subsystem c
    add_block("nesl_utility/Solver Configuration", c + "/solver", "EquationFormulation", ef, ...
        "UseLocalSolver", "on", "LocalSolverChoice", adv, "LocalSolverSampleTime", "HPP_Tnet", ...
        "DoFixedCost", "on", "MaxNonlinIter", "1", "Position", [60 50 120 80]);
    add_block("nesl_utility/Connection Port", c + "/~", "Side", "Right", "Position", [220 55 250 75]);
    h = @(x) get_param(c + "/" + x, "PortHandles");
    add_line(c, h("solver").RConn(1), h("~").RConn(1));
end

function alignPhys(blk, x, yPort)
    % move a block so its left edge is at x and its first left physical
    % port (LConn 1) is at height yPort
    pos = get_param(blk, "Position");  w = pos(3) - pos(1);  h = pos(4) - pos(2);
    set_param(blk, "Position", [x, pos(2), x + w, pos(4)]);
    ph = get_param(blk, "PortHandles");  pp = get_param(ph.LConn(1), "Position");
    d = round(yPort - pp(2));
    set_param(blk, "Position", [x, pos(2) + d, x + w, pos(2) + d + h]);
end

function name = nodeLabel(sys, label, port, side)
    % Connection Label at a physical port: "right" puts it right of the port
    % (port on its left), "left" puts it left of the port (flipped)
    i = 1;
    while getSimulinkBlockHandle(sys + "/" + label + " label " + i) ~= -1, i = i + 1; end
    name = label + " label " + i;
    if side == "left", o = "left"; else, o = "right"; end
    add_block("nesl_utility/Connection Label", sys + "/" + name, "Label", label, "Orientation", o, "Position", [0 0 20 20]);
    pp = get_param(port, "Position");
    if side == "left"
        set_param(sys + "/" + name, "Position", [pp(1) - 60, pp(2) - 10, pp(1) - 40, pp(2) + 10]);
    else
        set_param(sys + "/" + name, "Position", [pp(1) + 40, pp(2) - 10, pp(1) + 60, pp(2) + 10]);
    end
    ph = get_param(sys + "/" + name, "PortHandles");
    add_line(sys, port, ph.LConn(1), "autorouting", "on");
end

function name = tapLabel(sys, label, port)
    % Connection Label below a physical port (a branch of that node)
    i = 1;
    while getSimulinkBlockHandle(sys + "/" + label + " label " + i) ~= -1, i = i + 1; end
    name = label + " label " + i;
    pp = get_param(port, "Position");
    add_block("nesl_utility/Connection Label", sys + "/" + name, "Label", label, "Orientation", "down", ...
        "Position", [pp(1) - 10, pp(2) + 40, pp(1) + 10, pp(2) + 60]);
    ph = get_param(sys + "/" + name, "PortHandles");
    add_line(sys, port, ph.LConn(1), "autorouting", "on");
end

function lib = eeLibrary()
    % lookup of ee_lib blocks by their path with spaces instead of line breaks
    raw = find_system('ee_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'BlockType', 'SimscapeBlock');
    all = string(strrep(raw, newline, ' '));
    lib = @(n) raw{all == "ee_lib/" + n};
end

function titles = plantTitles(p)
    % area titles of the plants, from their layout
    kv = @(v) sprintf("%g", v / 1e3);
    names = ["Wind plant", "PV plant", "BESS"];
    types = ["wt", "pv", "bess"];
    titles = strings(1, 3);
    for t = 1:3
        d = p.net.(types(t));
        s = names(t) + ": converters, unit impedances, " + kv(d.Vcol) + " kV feeders";
        if d.plant.S > 0, s = s + ", " + kv(d.Vcol) + "-" + kv(d.plant.V2) + " kV transformer"; end
        if d.export.len > 0
            s = s + ", " + d.export.len + " km " + kv(d.plant.V2) + " kV export";
            if d.export.Qsh > 0, s = s + " with shunt reactor"; end
        end
        if d.connect == 2, s = s + ", to the POC"; end
        if types(t) == "wt", s = s + " (" + d.layout + ")"; end
        titles(t) = s;
    end
end

function trBlock(sys, name, d, V1, V2, pos, lib, isEMT, mag)
    % two-winding Yg/Yg transformer: d = parameter struct path with S, uk, XR;
    % leakage and winding resistance split equally; magnetizing branch
    % from d.Rm, d.Xm when mag (p.net.magnetizing; the nodal model has the
    % same branch then). Without it: none in EMT; in phasor mode Xm = Rm =
    % 1e6 pu (the frequency-and-time initial conditions do not converge
    % without a branch; 250 W and 250 var at 250 MVA, the nodal model has
    % the same)
    % EMT with the branch: the core flux starts at its steady state. Otherwise energising
    % at t = 0 leaves a DC flux that decays only with Xm/(w R) (~80 s): DC in
    % the abc currents, a grid-frequency ripple in P and Q. Simscape's own
    % start flux is half the amplitude and in phase with the voltage (90 deg
    % off). The block's flux target phi only acts with saturation, so the
    % core is "saturable" with a straight curve i = phi/Xm (the same
    % magnetizing reactance). The plant starts from zero output, so at t = 0
    % every transformer (Yg/Yg) sees about the grid source voltage, a sine
    % at angle 0 (ideal source and machine, tested): v_a = V sin(wt). The
    % block's flux has the opposite sign of the integral of v (tested: with
    % -V cos the DC flux doubled), so phi(0) = V [1 -1/2 -1/2] pu, V =
    % p.grid.E (ideal) or p.grid.sm.V0 (machine), both 1 pu by default.
    r = "(" + d + ".uk/sqrt(1+" + d + ".XR^2))";
    add_block(lib("Passive/Transformers/Two-Winding Transformer (Three-Phase)"), sys + "/" + name, ...
        "SRated", d + ".S", "FRated", "HPP_f0", "VRated1", V1, "VRated2", V2, ...
        "Winding1Connection", "ee.enum.windingconnection.Yg", "Winding2Connection", "ee.enum.windingconnection.Yg", ...
        "pu_Rw1", r + "/2", "pu_Rw2", r + "/2", "leakage_reactance_option", "ee.enum.transformer_leakage.include", ...
        "pu_Xl1", r + "*" + d + ".XR/2", "pu_Xl2", r + "*" + d + ".XR/2", ...
        "Position", pos);
    if mag, inc = "include"; Xm = d + ".Xm"; Rm = d + ".Rm";
    elseif isEMT, inc = "exclude"; Xm = d + ".Xm"; Rm = d + ".Rm";
    else, inc = "include"; Xm = "1e6"; Rm = "1e6";
    end
    set_param(sys + "/" + name, ...
        "magnetizing_reactance_option", "ee.enum.transformer_magnetizingReactance." + inc, "pu_Xm", Xm, ...
        "magnetizing_resistance_option", "ee.enum.transformer_magnetizingResistance." + inc, "pu_Rm", Rm);
    % run-time parameters: transformer data change without recompiling
    for c = ["SRated", "VRated1", "VRated2", "pu_Rw1", "pu_Rw2", "pu_Xl1", "pu_Xl2", "pu_Rm", "pu_Xm"]
        set_param(sys + "/" + name, c + "_conf", "runtime");
    end
    if isEMT && mag
        set_param(sys + "/" + name, "saturation_option", "ee.enum.transformer_saturation.include", ...
            "current_data", "[0 1 2 4]/" + d + ".Xm", "magnetic_flux_data", "[0 1 2 4]", ...
            "current_data_conf", "runtime", "magnetic_flux_data_conf", "runtime", "phi_specify", "on", "phi_priority", "High", ...
            "phi", "((HPP_gridSource == 1)*p.grid.E + (HPP_gridSource == 2)*p.grid.sm.V0)*[1 -0.5 -0.5]");
    end
end

function piBlock(sys, name, cab, len, f0, pos, lib)
    % feeder segment (subsystem): pi model from basic three-phase blocks,
    % series R-L and half the charging capacitance to ground at each end.
    % Port a (left) = far end (tap), b (right) = towards the busbar.
    % cab = cable parameter path (R, X [ohm/km], C [F/km], nPar); len [km].
    % (The library Transmission Line (Three-Phase) cannot model a cable
    % with capacitance to ground only: it needs a line-to-line capacitance
    % > 0, and with a small one it diverges in EMT (tested 2026-11-30);
    % earlier it gave a non-physical 100 Hz power ripple in phasor mode.)
    % Layout (hand layout): a -- series -- b on one line, Ca and Cb hanging
    % below the two ends with their grounds.
    b = sys + "/" + name;
    add_block("built-in/Subsystem", b, "Position", pos);
    add_block("nesl_utility/Connection Port", b + "/a", "Side", "Left", "Position", [25 84 55 104]);
    add_block("nesl_utility/Connection Port", b + "/b", "Side", "Right", "Position", [333 84 363 104]);
    add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), b + "/series", "component_structure", ...
        "ee.enum.rlc.structure.SeriesRL", "R_conf", "runtime", "L_conf", "runtime", "R", cab + ".R*" + len + "/" + cab + ".nPar", ...
        "L", cab + ".X*" + len + "/(2*pi*" + f0 + ")/" + cab + ".nPar", "Position", [164 74 224 114]);
    for e = ["a", "b"]
        x = 100 + 178*(e == "b");
        add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), b + "/C" + e, "component_structure", ...
            "ee.enum.rlc.structure.C", "C_conf", "runtime", "C", cab + ".C*" + len + "*" + cab + ".nPar/2");
        set_param(b + "/C" + e, "BlockRotation", "90", "BlockMirror", "off", "NamePlacement", "alternate");
        set_param(b + "/C" + e, "Position", [x-20 139 x+20 179]);
        add_block(lib("Connectors & References/Grounded Neutral (Three-Phase)"), b + "/gnd " + e);
        set_param(b + "/gnd " + e, "BlockRotation", "270", "BlockMirror", "on");
        set_param(b + "/gnd " + e, "Position", [x-15 224 x+15 239]);
    end
    h = @(x) get_param(b + "/" + x, "PortHandles");
    add_line(b, h("a").RConn(1), h("series").LConn(1));  add_line(b, h("series").RConn(1), h("b").RConn(1));
    for e = ["a", "b"]
        % the capacitor branches onto the line above it, its ground below
        pc = get_param(h("C" + e).LConn(1), "Position");  pl = get_param(h("series").LConn(1), "Position");
        add_line(b, [pc; pc(1), pl(2)]);
        add_line(b, h("C" + e).RConn(1), h("gnd " + e).LConn(1));
    end
    set_param(b, "BackgroundColor", "[0.95 0.95 0.95]");
end

function meterBlock(sys, name, pos, lib)
    % subsystem: three-phase power sensor between ports a (left) and b
    % (right); outputs P [W], Q [var] flowing from a to b, sampled at
    % p.sim.Ts, unfiltered (in EMT the instantaneous powers: constant in a
    % balanced steady state; a filter here would also delay the logged
    % values; anti-aliasing belongs to the controllers). (Separate current
    % and voltage sensors with p = v.i in Simulink give the same result
    % but make the network about 2.5x slower to solve.)
    b = sys + "/" + name;
    add_block("built-in/Subsystem", b, "Position", pos);
    % layout (hand layout, wpp meter): the sensor at the bottom between a
    % and b; P and Q in two rows above: out -> hold
    add_block(lib("Sensors & Transducers/Power Sensor (Three-Phase)"), b + "/PQ", "f0", "HPP_f0", "Position", [113 128 173 188]);
    add_block("nesl_utility/Connection Port", b + "/a", "Side", "Left", "Position", [10 148 40 168]);
    add_block("nesl_utility/Connection Port", b + "/b", "Side", "Right", "Position", [240 148 270 168]);
    n = ["P", "Q"];
    h = @(x) get_param(b + "/" + x, "PortHandles");
    add_line(b, h("a").RConn(1), h("PQ").LConn(1));  add_line(b, h("b").RConn(1), h("PQ").RConn(1));
    for j = 1:2
        y0 = 38 + 40*(j-1);
        add_block("nesl_utility/PS-Simulink Converter", b + "/" + n(j) + " out", "Position", [185 y0 205 y0+20]);
        add_block("simulink/Discrete/Zero-Order Hold", b + "/" + n(j) + " hold", "SampleTime", "HPP_Ts", ...
            "Position", [425 y0+2 440 y0+18]);
        add_block("simulink/Sinks/Out1", b + "/" + n(j), "Port", num2str(j), "Position", [480 y0+3 510 y0+17]);
        add_line(b, h("PQ").LConn(1 + j), h(n(j) + " out").LConn(1), "autorouting", "smart");
        add_line(b, n(j) + " out/1", n(j) + " hold/1");  add_line(b, n(j) + " hold/1", n(j) + "/1");
    end
    set_param(b, "BackgroundColor", "[0.95 0.95 0.95]");
end

function vMeterBlock(sys, name, Vn, pos, lib)
    % subsystem: phase voltages at the port -> rms line voltage [pu of Vn]
    b = sys + "/" + name;
    add_block("built-in/Subsystem", b, "Position", pos);
    % layout (hand layout, HPP bus voltage): a -> sensor (ground at its
    % top right) -> v -> phasor; |V| in the middle, V_re above, V_im below
    add_block("nesl_utility/Connection Port", b + "/a", "Side", "Left", "Position", [33 98 63 118]);
    add_block(lib("Sensors & Transducers/Phase Voltage Sensor (Three-Phase)"), b + "/Vs", "Position", [124 73 164 113]);
    add_block(lib("Connectors & References/Grounded Neutral (Three-Phase)"), b + "/gn", "Position", [180 62 210 77]);
    add_block("nesl_utility/PS-Simulink Converter", b + "/v", "Position", [185 94 205 114]);
    addPhasor(b, [250 83 352 165], Vn);
    add_block("simulink/Math Operations/Math Function", b + "/abs", "Operator", "hypot", "Position", [437 104 477 144]);
    add_block("simulink/Sinks/Out1", b + "/V", "Port", "1", "Position", [523 117 553 131]);
    h = @(x) get_param(b + "/" + x, "PortHandles");
    add_line(b, h("a").RConn(1), h("Vs").LConn(1));  add_line(b, h("Vs").RConn(2), h("gn").LConn(1), "autorouting", "smart");
    add_line(b, h("Vs").RConn(1), h("v").LConn(1), "autorouting", "smart");
    add_line(b, "v/1", "phasor/1");
    add_line(b, "phasor/1", "abs/1");  add_line(b, "phasor/2", "abs/2");  add_line(b, "abs/1", "V/1");
    % the phasor itself (pu, common frame) for the frequency measurement
    add_block("simulink/Sinks/Out1", b + "/V_re", "Port", "2", "Position", [523 52 553 66]);
    add_block("simulink/Sinks/Out1", b + "/V_im", "Port", "3", "Position", [523 199 553 213]);
    add_line(b, "phasor/1", "V_re/1", "autorouting", "smart");  add_line(b, "phasor/2", "V_im/1", "autorouting", "smart");
    set_param(b, "BackgroundColor", "[0.95 0.95 0.95]");
end

function convBlock(sys, name, Ib, Vn, Sa, pos, lib, tier)
    % converter of one asset in the Simscape network, by tier:
    %   RMS (phasor mode): a current source injecting the asset's current
    %     i_mag e^(j i_ang) [asset pu] through L2 (no Cf: the RMS assets
    %     have no filter, as in the nodal network);
    %     in 1 i_mag, 2 i_ang
    %   EMT: the average-value VSC driven by the modulation waves m_abc (the
    %     asset's PI current loop), with the LCL filter; in 1 m_abc
    % Out: the measurement for the asset, network frame, one network step
    % old: 1 v_re, 2 v_im [pu] filter voltage, 3 i_re, 4 i_im [system pu]
    % converter current; physical port ~ (right). Ib: system base current
    % [A]; Vn: terminal line voltage [V]; Sa: rating of the asset [VA]
    % (expressions).
    c = sys + "/" + name;
    add_block("built-in/Subsystem", c, "Position", pos);
    ins = ["m_abc", "i_mag", "i_ang"];
    outs = ["v_re", "v_im", "i_re", "i_im"];
    for k = 1:3
        add_block("simulink/Sources/In1", c + "/" + ins(k), "Port", num2str(k), "Position", [380 18+25*k 410 32+25*k]);
    end
    for k = 1:4
        add_block("simulink/Sinks/Out1", c + "/" + outs(k), "Port", num2str(k), "Position", [1100 -30+40*k 1130 -16+40*k]);
    end
    add_block("nesl_utility/Connection Port", c + "/~", "Side", "Right", "Position", [900 60 930 80]);
    if tier == "emt"
        vscChoice(c, Ib, Vn, Sa, lib, "ModWave");
        unused = ["i_mag", "i_ang"];
        txt = "Converter (EMT): the average-value voltage source converter with LCL filter " + ...
            "(params/converterParameters.m), driven by the asset's modulation waves.";
    else
        vscChoice(c, Ib, Vn, Sa, lib, "Current");
        unused = "m_abc";
        txt = "Converter (RMS, phasor mode): a current source injecting the asset's current, through L2 (no filter capacitor).";
    end
    % the inputs this tier does not use: gone (the hand layout had them
    % ending in terminators)
    for x = unused
        lh = get_param(c + "/" + x, "LineHandles");
        if lh.Outport ~= -1, delete_line(lh.Outport); end
        delete_block(c + "/" + x + " unused");
        delete_block(c + "/" + x);
    end
    set_param(c, "BackgroundColor", areaColor("asset"), "Description", txt + ...
        " Out: filter voltage and converter current, one network step old.");
end

function vscChoice(c, Ib, Vn, Sa, lib, input)
    % the converter of one asset (Simscape Electrical): input "ModWave"
    % (EMT): the average-value voltage source converter driven by the
    % modulation waves m_abc (the asset's PI current loop), a stiff DC link
    % p.conv.VdcNet (split, midpoint grounded) and the LCL filter (L1, R1;
    % Cf with damping Rd in series, wye-grounded; L2, R2; per unit on the
    % asset rating Sa and the terminal voltage Vn); input "Current" (RMS
    % tier, phasor mode): a current source injecting the asset's current
    % i_mag e^(j i_ang) [system pu -> A rms, angle with a sine reference as
    % the network frame, frequency f0], then L2 only (no Cf, as the nodal
    % network: the RMS assets have no filter; the current dynamics are the
    % asset's own: generator system / REGC_A). Measurements back to the asset: the filter
    % voltage v [pu] and the converter current i [system pu] as space phasors
    % in the network frame (Park Transform at theta = w0 t), one network
    % step old (the converter's computation delay; it also breaks the loop
    % modulation -> network -> measurement within one step).
    Za = "(" + Vn + "^2/(" + Sa + "))";                          % asset base impedance [Ohm]
    w0 = "(2*pi*HPP_f0)";
    vsc = sprintf("ee_lib/Semiconductors &\nConverters/Converters/Average-Value\nVoltage Source\nConverter\n(Three-Phase)");
    if input == "ModWave"
        add_block(vsc, c + "/VSC", "FRated", "HPP_f0");
        add_block("nesl_utility/Simulink-PS Converter", c + "/m in");
        unused = ["i_mag", "i_ang"];
        % DC link: two halves of Vdc, midpoint grounded
        vh = "p.conv.VdcNet*sqrt(2/3)*" + Vn;                       % Vdc / 2 [V]
        add_block("fl_lib/Electrical/Electrical Sources/DC Voltage Source", c + "/Vdc+", "v0", vh);
        add_block("fl_lib/Electrical/Electrical Sources/DC Voltage Source", c + "/Vdc-", "v0", vh);
        add_block("fl_lib/Electrical/Electrical Elements/Electrical Reference", c + "/mid");
        seriesRL(c + "/L1", "p.conv.R1*" + Za, "p.conv.L1*" + Za + "/" + w0, 700, lib);
    else
        add_block(sprintf("ee_lib/Sources/Controlled Current\nSource\n(Three-Phase)"), c + "/I source", ...
            "input_option", "ee.enum.inputType.singleFreqAC", "FRated", "HPP_f0");
        add_block("simulink/Math Operations/Gain", c + "/to A", "Gain", "(" + Ib + ")");   % system pu -> A rms
        add_block("nesl_utility/Simulink-PS Converter", c + "/mag in", "Unit", "A");
        add_block("nesl_utility/Simulink-PS Converter", c + "/ang in", "Unit", "rad");
        add_block("fl_lib/Electrical/Electrical Elements/Electrical Reference", c + "/n");
        unused = "m_abc";
    end
    % LCL filter and sensors
    add_block(lib("Sensors & Transducers/Current Sensor (Three-Phase)"), c + "/i1 sensor");
    if input == "ModWave"                                         % the filter capacitor: EMT only
        add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), c + "/Cf", "component_structure", ...
            "ee.enum.rlc.structure.SeriesRC", "R_conf", "runtime", "C_conf", "runtime", "R", "p.conv.RdUsed*" + Za, ...
            "C", "p.conv.Cf/(" + Za + "*" + w0 + ")");
        add_block(lib("Connectors & References/Grounded Neutral (Three-Phase)"), c + "/Cf gn");
    end
    seriesRL(c + "/L2", "p.conv.R2*" + Za, "p.conv.L2*" + Za + "/" + w0, 840, lib);
    add_block(lib("Sensors & Transducers/Phase Voltage Sensor (Three-Phase)"), c + "/vn sensor");
    add_block(lib("Connectors & References/Grounded Neutral (Three-Phase)"), c + "/vn gn");
    add_block("nesl_utility/PS-Simulink Converter", c + "/i1", "Unit", "A");
    add_block("nesl_utility/PS-Simulink Converter", c + "/vn", "Unit", "V");
    % measurements: Park at w0 t, scaled to pu, one step old; the delay
    % starts at the nominal filter voltage 1 + 0j pu and zero current, so
    % the converter's first command is the grid voltage (synchronised start)
    add_block("simulink/Sources/Digital Clock", c + "/clock", "SampleTime", "HPP_Tnet");
    add_block("simulink/Math Operations/Gain", c + "/w0 t", "Gain", "2*pi*p.grid.f0");
    scale = ["1/(sqrt(2)*(" + Ib + "))", "sqrt(3/2)/(" + Vn + ")"];   % i1 -> system pu, vn -> pu
    for x = ["i1", "vn"]
        add_block("ee_sl_lib/Mathematical Transforms/Park Transform", c + "/Park " + x);
        for r = ["re", "im"]
            add_block("simulink/Discrete/Unit Delay", c + "/" + x + " " + r + " old", "SampleTime", "HPP_Tnet", ...
                "InitialCondition", string(double(x == "vn" && r == "re")));
        end
        add_block("simulink/Signal Routing/Demux", c + "/" + x + " dq0", "Outputs", "3", "ShowName", "off");
        add_block("simulink/Sinks/Terminator", c + "/" + x + " 0 unused");
        for r = ["re", "im"]
            add_block("simulink/Math Operations/Gain", c + "/" + x + " pu " + r, "Gain", scale(1 + (x == "vn")));
        end
    end
    for x = unused
        add_block("simulink/Sinks/Terminator", c + "/" + x + " unused");
    end
    layoutConverter(c, input);
end

function layoutConverter(c, input)
    % the user's hand layout of the Converter choices (2026-12-01): DC link
    % on the left with the converter facing left, the LCL filter as a
    % straight line to the right with Cf and the voltage sensor hanging
    % down, the measurements routed around the outside to their converters
    % on the left; below: the measurement chain (one step old, Park at
    % w0 t, pu) to the outputs, and the modulation input
    % name: position, rotation [deg], mirrored, side of the name
    if input == "Current"
        % phasor: the current source with its inputs on the left, L2 as a
        % straight line to the right with the voltage sensor hanging down
        % (no Cf); the measurement chain below
        P = {
        "m_abc",         [485 -147 515 -133],     0, "off", "normal"
        "i_mag",         [485 -112 515 -98],      0, "off", "normal"
        "i_ang",         [485 -77 515 -63],       0, "off", "normal"
        "I source",      [705 -115 765 -55],      0, "off", "normal"
        "L2",            [1140 -95 1190 -55],     0, "off", "normal"
        "Park i1",       [570 55 640 115],        0, "off", "normal"
        "Park vn",       [570 140 640 200],       0, "off", "normal"
        "ang in",        [625 -80 645 -60],       0, "off", "normal"
        "clock",         [410 90 450 110],        0, "off", "normal"
        "i1",            [420 60 440 80],         0, "off", "normal"
        "i1 0 unused",   [695 102 710 118],       0, "off", "normal"
        "i1 dq0",        [670 49 675 121],        0, "off", "normal"
        "i1 im old",     [820 77 835 93],         0, "off", "normal"
        "i1 pu im",      [730 75 780 95],         0, "off", "normal"
        "i1 pu re",      [730 50 780 70],         0, "off", "normal"
        "i1 re old",     [820 52 835 68],         0, "off", "normal"
        "i1 sensor",     [825 -105 865 -65],      0, "off", "normal"
        "m_abc unused",  [575 -150 590 -130],     0, "off", "normal"
        "mag in",        [625 -115 645 -95],      0, "off", "normal"
        "n",             [745 -20 765 0],         0, "off", "normal"
        "to A",          [545 -115 595 -95],      0, "off", "normal"
        "vn",            [420 145 440 165],       0, "off", "normal"
        "vn 0 unused",   [695 177 710 193],       0, "off", "normal"
        "vn dq0",        [670 145 675 195],       0, "off", "normal"
        "vn gn",         [950 25 980 40],       270, "on", "normal"
        "vn im old",     [820 162 835 178],       0, "off", "normal"
        "vn pu im",      [730 160 780 180],       0, "off", "normal"
        "vn pu re",      [730 145 780 165],       0, "off", "normal"
        "vn re old",     [820 147 835 163],       0, "off", "normal"
        "vn sensor",     [933 -55 977 -5],      270, "on", "normal"
        "w0 t",          [475 85 515 115],        0, "off", "normal"
        "~",             [1230 -85 1260 -65],     0, "on", "alternate"
        "v_re",          [870 148 900 162],       0, "off", "normal"
        "v_im",          [870 163 900 177],       0, "off", "normal"
        "i_re",          [870 53 900 67],         0, "off", "normal"
        "i_im",          [870 78 900 92],         0, "off", "normal"};
    else
        % EMT: DC link on the left with the converter facing left, the LCL
        % filter to the right; the measurement chain below
        P = {
        "m_abc",         [415 -17 445 -3],        0, "off", "normal"
        "i_mag",         [415 13 445 27],         0, "off", "normal"
        "i_ang",         [415 38 445 52],         0, "off", "normal"
        "Cf",            [1110 -50 1150 0],      90, "off", "alternate"
        "Cf gn",         [1115 25 1145 40],     270, "on", "normal"
        "L1",            [925 -95 975 -55],       0, "off", "normal"
        "L2",            [1175 -95 1225 -55],     0, "off", "normal"
        "Park i1",       [570 80 640 140],        0, "off", "normal"
        "Park vn",       [570 165 640 225],       0, "off", "normal"
        "VSC",           [585 -105 665 -25],    180, "off", "alternate"
        "Vdc+",          [525 -60 555 -30],       0, "on", "normal"
        "Vdc-",          [525 -100 555 -70],    180, "on", "alternate"
        "clock",         [420 115 460 135],       0, "off", "normal"
        "i1",            [420 85 440 105],        0, "off", "normal"
        "i1 0 unused",   [690 127 705 143],       0, "off", "normal"
        "i1 dq0",        [660 70 665 150],        0, "off", "normal"
        "i1 im old",     [865 102 880 118],       0, "off", "normal"
        "i1 pu im",      [805 100 855 120],       0, "off", "normal"
        "i1 pu re",      [805 75 855 95],         0, "off", "normal"
        "i1 re old",     [865 77 880 93],         0, "off", "normal"
        "i1 sensor",     [775 -105 815 -65],      0, "off", "normal"
        "i_ang unused",  [475 35 490 55],         0, "off", "normal"
        "i_mag unused",  [475 10 490 30],         0, "off", "normal"
        "m in",          [660 -20 680 0],         0, "off", "normal"
        "mid",           [445 -75 465 -55],       0, "on", "normal"
        "vn",            [420 170 440 190],       0, "off", "normal"
        "vn 0 unused",   [690 212 705 228],       0, "off", "normal"
        "vn dq0",        [660 155 665 235],       0, "off", "normal"
        "vn gn",         [1005 25 1035 40],     270, "on", "normal"
        "vn im old",     [865 187 880 203],       0, "off", "normal"
        "vn pu im",      [805 185 855 205],       0, "off", "normal"
        "vn pu re",      [805 160 855 180],       0, "off", "normal"
        "vn re old",     [865 162 880 178],       0, "off", "normal"
        "vn sensor",     [988 -50 1032 0],      270, "on", "normal"
        "w0 t",          [490 110 530 140],       0, "off", "normal"
        "~",             [1255 -85 1285 -65],     0, "on", "alternate"
        "v_re",          [935 163 965 177],       0, "off", "normal"
        "v_im",          [935 188 965 202],       0, "off", "normal"
        "i_re",          [935 78 965 92],         0, "off", "normal"
        "i_im",          [935 103 965 117],       0, "off", "normal"};
    end
    for k = 1:height(P)
        b = c + "/" + P{k, 1};
        if getSimulinkBlockHandle(b) == -1, continue, end      % the other input option
        set_param(b, "BlockRotation", num2str(P{k, 3}), "BlockMirror", P{k, 4}, "NamePlacement", P{k, 5});
        set_param(b, "Position", P{k, 2});
    end
    L = find_system(c, "SearchDepth", 1, "FindAll", "on", "Type", "line");
    if ~isempty(L), delete_line(L); end
    h = @(x) get_param(c + "/" + x, "PortHandles");
    at = @(x, f, k) get_param(h(x).(f)(k), "Position");
    % signals
    if input == "ModWave"
        sm = ["i_mag", "i_mag unused/1"; "i_ang", "i_ang unused/1"; "m_abc", "m in/1"];
    else
        sm = ["m_abc", "m_abc unused/1"; "i_mag", "to A/1"; "to A", "mag in/1"; "i_ang", "ang in/1"];
    end
    for s = sm'
        add_line(c, s(1) + "/1", s(2), "autorouting", "smart");
    end
    for s = ["i1", "Park i1/1"; "vn", "Park vn/1"; "clock", "w0 t/1"; "w0 t", "Park i1/2"
             "Park i1", "i1 dq0/1"; "Park vn", "vn dq0/1"]'
        add_line(c, s(1) + "/1", s(2), "autorouting", "smart");
    end
    % w0 t down to Park vn on its own run, branching off at x = 535
    a = at("w0 t", "Outport", 1);  q = at("Park vn", "Inport", 2);
    l = add_line(c, "w0 t/1", "Park vn/2");
    set_param(l, "Points", [a; 535, a(2); 535, q(2); q]);
    for x = ["i1", "vn"]
        add_line(c, x + " dq0/3", x + " 0 unused/1", "autorouting", "smart");
        add_line(c, x + " dq0/1", x + " pu re/1", "autorouting", "smart");
        add_line(c, x + " dq0/2", x + " pu im/1", "autorouting", "smart");
        for r = ["re", "im"]
            add_line(c, x + " pu " + r + "/1", x + " " + r + " old/1");
            add_line(c, x + " " + r + " old/1", extractBefore(x, 2) + "_" + r + "/1");   % i1 -> i, vn -> v
        end
    end
    % physical: ports that meet, straight lines, then the routed ones
    if input == "Current"
        % current source -> i1 sensor -> (vn) -> L2 -> ~
        s = h("I source");
        add_line(c, h("mag in").RConn(1), s.LConn(1));
        a = at("ang in", "RConn", 1);  q = get_param(s.LConn(2), "Position");
        l = add_line(c, h("ang in").RConn(1), s.LConn(2));
        set_param(l, "Points", [a; 676, a(2); 676, q(2); q]);
        a = get_param(s.LConn(3), "Position");  q = at("n", "LConn", 1);
        l = add_line(c, s.LConn(3), h("n").LConn(1));
        set_param(l, "Points", [a; 681, a(2); 681, q(2); q]);
        add_line(c, s.RConn(1), h("i1 sensor").LConn(1), "autorouting", "smart");
        add_line(c, h("i1 sensor").RConn(2), h("L2").LConn(1));
        yF = at("L2", "LConn", 1);  yF = yF(2);              % the filter line
    else
        v = h("VSC");
        ac = numel(v.LConn);                             % the AC port: last on the left
        add_line(c, v.RConn(1), h("Vdc+").LConn(1));  add_line(c, h("Vdc-").RConn(1), v.RConn(2));
        add_line(c, v.LConn(ac), h("i1 sensor").LConn(1), "autorouting", "smart");
        add_line(c, h("i1 sensor").RConn(2), h("L1").LConn(1));
        add_line(c, h("L1").RConn(1), h("L2").LConn(1));
        yF = at("L1", "RConn", 1);  yF = yF(2);              % the filter line
    end
    add_line(c, h("L2").RConn(1), h("~").RConn(1));
    add_line(c, h("vn sensor").RConn(2), h("vn gn").LConn(1));
    branches = "vn sensor";
    if input == "ModWave"
        add_line(c, h("Cf").RConn(1), h("Cf gn").LConn(1));
        branches = [branches, "Cf"];
    end
    for x = branches                                         % branches onto it
        a = at(x, "LConn", 1);
        add_line(c, [a; a(1), yF]);
    end
    if input == "ModWave"
        % DC midpoint: Vdc+ to ground with the corner at x = 480, Vdc- joins
        % at the corner
        p = at("Vdc+", "RConn", 1);  g = at("mid", "LConn", 1);  q = at("Vdc-", "LConn", 1);  x = 480;
        l = add_line(c, h("Vdc+").RConn(1), h("mid").LConn(1));
        set_param(l, "Points", [p; x, p(2); x, g(2); g]);
        add_line(c, [q; x, q(2); x, g(2)]);
        % modulation: up into the converter
        m = at("m in", "RConn", 1);  vm = get_param(v.LConn(1), "Position");
        l = add_line(c, h("m in").RConn(1), v.LConn(1));
        set_param(l, "Points", [m; 704, m(2); 704, vm(2); vm]);
    end
    % measurements: around the outside to their converters on the left
    % (out to the right first: a vertical run straight from a physical port
    % is drawn shifted, slanted)
    a = at("i1 sensor", "RConn", 1);  b = at("i1", "LConn", 1);
    xr = a(1) + 24;
    if input == "Current", ytop = -174; else, ytop = -184; end
    l = add_line(c, h("i1 sensor").RConn(1), h("i1").LConn(1));
    set_param(l, "Points", unique([a; xr, a(2); xr, ytop; 396 + 2*(input == "Current"), ytop; ...
        396 + 2*(input == "Current"), b(2); b], "rows", "stable"));
    a = at("vn sensor", "RConn", 1);  b = at("vn", "LConn", 1);
    ybot = 256 + 8*(input ~= "Current");
    l = add_line(c, h("vn sensor").RConn(1), h("vn").LConn(1));
    set_param(l, "Points", [a; a(1), ybot; 396, ybot; 396, b(2); b]);
end

function seriesRL(blk, R, L, x, lib)
    % RLC (Three-Phase) as series R-L with run-time R [Ohm] and L [H]
    add_block(lib("Passive/RLC Assemblies/RLC (Three-Phase)"), blk, "component_structure", ...
        "ee.enum.rlc.structure.SeriesRL", "R_conf", "runtime", "L_conf", "runtime", "R", R, "L", L, ...
        "Position", [x 40 x+50 80]);
end

function addPhasor(b, pos, Vn)
    % Subsystem "phasor": in v (phase voltages [V]); out 1 V_re, 2 V_im [pu
    % of the line voltage Vn] at p.sim.Ts. The Park Transform of Simscape
    % Electrical at theta = w0 t (its own clock at the network step
    % HPP_Tnet) gives d + jq = the space phasor in the frame rotating at w0,
    % with the grid source at angle 0 (sine reference of the library);
    % sqrt(3/2)/Vn scales it to pu of the line voltage; sampled at p.sim.Ts,
    % unfiltered (in EMT constant in a balanced steady state).
    s = b + "/phasor";
    add_block("built-in/Subsystem", s, "Position", pos);
    add_block("simulink/Sources/In1", s + "/v", "Port", "1", "Position", [20 43 50 57]);
    add_block("simulink/Sources/Digital Clock", s + "/clock", "SampleTime", "HPP_Tnet", "Position", [20 95 60 115]);
    add_block("simulink/Math Operations/Gain", s + "/w0 t", "Gain", "2*pi*p.grid.f0", "Position", [90 90 140 120]);
    add_block("ee_sl_lib/Mathematical Transforms/Park Transform", s + "/Park", "Position", [180 35 250 125]);
    add_block("simulink/Signal Routing/Demux", s + "/dq0", "Outputs", "3", "ShowName", "off", "Position", [280 40 285 120]);
    add_block("simulink/Sinks/Terminator", s + "/0 unused", "Position", [310 105 325 120]);
    io = ["re", "im"];
    for j = 1:2
        add_block("simulink/Math Operations/Gain", s + "/pu " + io(j), "Gain", "sqrt(3/2)/(" + Vn + ")", ...
            "Position", [310 40+30*(j-1) 370 60+30*(j-1)]);
    end
    for j = 1:2
        add_block("simulink/Discrete/Zero-Order Hold", s + "/hold " + io(j), "SampleTime", "HPP_Ts", ...
            "Position", [510 50+40*(j-1) 530 70+40*(j-1)]);
    end
    add_block("simulink/Sinks/Out1", s + "/V_re", "Port", "1", "Position", [570 53 600 67]);
    add_block("simulink/Sinks/Out1", s + "/V_im", "Port", "2", "Position", [570 93 600 107]);
    add_line(s, "v/1", "Park/1");  add_line(s, "clock/1", "w0 t/1");  add_line(s, "w0 t/1", "Park/2");
    add_line(s, "Park/1", "dq0/1");  add_line(s, "dq0/3", "0 unused/1");
    add_line(s, "dq0/1", "pu re/1");  add_line(s, "dq0/2", "pu im/1");
    add_line(s, "pu re/1", "hold re/1");  add_line(s, "pu im/1", "hold im/1");
    add_line(s, "hold re/1", "V_re/1");  add_line(s, "hold im/1", "V_im/1");
end
