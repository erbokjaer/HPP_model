function buildAsset(type, folder)
    mdl = string(type + "_asset");
    ctrl = type + "_ctrl";
    t = lower(type);
    closeIfLoaded(mdl);
    new_system(mdl);
    set_param(mdl, "SolverType", "Fixed-step", "Solver", "ode4", "FixedStep", "HPP_Tconv", "StopTime", "inf", ...
        "Description", type + " asset: " + ctrl + " (asset controller) + generator / converter model " + ...
                       "(WT: IEC 61400-27-1 Type 4 generator system; PV, BESS: WECC REGC_A) + converter control " + ...
                       "(PLL, current loop, modulation). In: set-points and the network's measurement v, i; out: " + ...
                       "the modulation for the network's converter model, the current ip, iq and PLL angle th_pll " + ...
                       "(nodal network: I = (ip - j iq) e^(j th_pll)). Per unit on the asset rating " + ...
                       "(voltage on the nominal voltage). Argument ap = p." + t + ".ap(k).");
    ws = get_param(mdl, "ModelWorkspace");
    ws.DataSource = "MATLAB Code";
    ws.MATLABCode = char(strjoin([
        "% Defaults for standalone use. In HPP.slx each instance k gets p." + t + ".ap(k)."
        "pDefault = HPP_parameters();"
        "ap   = pDefault." + t + ".ap(1);   % asset arguments (incl. controller par)"
        "Tsim = pDefault.sim.Ts;"
        "clear pDefault"], newline));
    reload(ws);
    set_param(mdl, "ParameterArgumentNames", "ap");
    isB = type == "BESS";
    switch type
        case "WT", src = "P_wind_avail";
        case "PV", src = "P_pv_avail";
        otherwise, src = "";
    end
    cm.ref  = ["P_set", "Q_set", "ip_cmd", "iq_cmd", "ip", "iq"];
    cm.meas = ["v_re", "v_im", "i_re", "i_im", "V_term", "P_meas", "Q_meas", "P", "Q", "SOC", "P_avail", ...
               "P_wind_avail", "P_pv_avail", "th_pll", "f_pll"];
    % set-points, the network's measurement for the converter control (filter
    % voltage v, converter current i, network frame, at HPP_Tconv), source
    ins = ["P_set", "Q_set", "v_re", "v_im"];
    if src ~= "", ins(end+1) = src; end
    ins = [ins, "i_re", "i_im"];
    [hIn, x] = ctrlInputs(mdl, ins, repmat("1", 1, numel(ins)), cm, "-1");

    % P and Q (converter control) one step old for the controller
    nb(mdl, "mem", "P meas");  nb(mdl, "mem", "Q meas");
    rowsM = {
        [stg("@P", 0), stg("P meas"), stg(">P_meas")]
        [stg("@Q", 0), stg("Q meas"), stg(">Q_meas")]};
    [y, h1, r1] = ctrlSection(mdl, "Terminal measurements", rowsM, x, 20, cm, areaColor("interface"));

    % asset controller (future DLL), ports in 1 P_set 2 Q_set 3 V_term 4 P_meas
    % 5 Q_meas 6 source; out 1 ip_cmd 2 iq_cmd 3 P_avail
    cb = mdl + "/ctrl";
    add_block("simulink/Ports & Subsystems/Model", cb, "ModelName", ctrl, "Position", [0 0 180 210]);
    Simulink.ModelReference.refresh(cb);
    setArg(cb, "par", "ap.ctrl");
    set_param(cb, "BackgroundColor", areaColor("controller"));
    if src ~= "", s6 = "@" + src; else, s6 = "@SOC"; end
    rowsC = {[stg("@P_set", 0), stg("ctrl", 1, {2, "@Q_set"; 3, "@V_term"; 4, "@P_meas"; 5, "@Q_meas"; 6, s6}, ...
              {2, "iq_cmd"; 3, "P_avail"}), stg(">ip_cmd")]};
    [y, h2, r2] = ctrlSection(mdl, "Asset controller (" + ctrl + ")", rowsC, x, y, cm, areaColor("controller"));
    % converter control (converterControl): the asset PLL (PLL_asset,
    % argument ap.pll) giving th_pll, the angle the converter injects along
    % (rad), and f_pll; the current loop at HPP_Tconv and the modulation for
    % the network's converter model (m_abc; phasor network: i_mag, i_ang); the filtered
    % measurement for the controller: V_term, P, Q
    cc = mdl + "/Converter control";
    add_block("built-in/Subsystem", cc, "Position", [0 0 140 260]);
    converterControl(cc);
    rowsP = {[stg("@ip", 0), stg("Converter control", 1, {2, "@iq"; 3, "@v_re"; 4, "@v_im"; 5, "@i_re"; 6, "@i_im"}, ...
              {2, "f_pll"; 3, "V_term"; 4, "P"; 5, "Q"; 6, "m_abc"; 7, "i_mag"; 8, "i_ang"}), stg(">th_pll")]};
    [y, h2b, r2b] = ctrlSection(mdl, "Converter control (PLL, current loop, modulation)", rowsP, x, y, cm, areaColor("asset"));
    h2 = [h2 h2b];  r2 = max(r2, r2b);

    % generator system (WT, IEC 61400-27-1) / converter (PV, BESS, WECC
    % REGC_A), a virtual subsystem: the current dynamics, ip_cmd, iq_cmd ->
    % ip, iq: the reference of the converter control (and, in the nodal
    % network, the injection I = (ip - j iq) e^(j th_pll))
    if type == "WT", gName = "Generator system"; else, gName = "Converter"; end
    gs = mdl + "/" + gName;
    add_block("built-in/Subsystem", gs, "Position", [0 0 120 90]);
    if type == "WT"
        % IEC 61400-27-1 Type 4 generator system: current rate limits, then
        % a first-order lag Tg (active current: only its rise is limited)
        nb(gs, "rate", "dipmax", "RisingSlewLimit", "ap.gen.dipmax", "FallingSlewLimit", "-1e6");
        contLag(gs, "Tg ip", "ap.gen.Tg");
        nb(gs, "rate", "diqmax", "RisingSlewLimit", "ap.gen.diqmax", "FallingSlewLimit", "-ap.gen.diqmax");
        contLag(gs, "Tg iq", "ap.gen.Tg");
        rowsG = [{
            [stg("@ip_cmd", 0), stg("dipmax"), stg("Tg ip"), stg(">ip")]
            [stg("@iq_cmd", 0), stg("diqmax"), stg("Tg iq"), stg(">iq")]}];
        gTitle = "Generator system (IEC 61400-27-1 Type 4)";
    else
        % WECC REGC_A: Ip recovery ramp Rrpwr, Iq ramps Iqrmax/Iqrmin, lag Tg;
        % low voltage active current management (LVACM) and low voltage
        % power logic (LVPL), both static on the voltage V_f, V_term through
        % the lag Tfltr (WECC: Tfltr on the LVPL voltage; here on both: the
        % static limits on the raw voltage close a fast V -> ip -> V loop
        % that is unstable in the EMT network during deep dips)
        nb(gs, "rate", "Rrpwr", "RisingSlewLimit", "ap.gen.Rrpwr", "FallingSlewLimit", "-1e6");
        contLag(gs, "Tg ip", "ap.gen.Tg");
        nb(gs, "rate", "Iqrmax", "RisingSlewLimit", "ap.gen.Iqrmax", "FallingSlewLimit", "ap.gen.Iqrmin");
        contLag(gs, "Tg iq", "ap.gen.Tg");
        contLag(gs, "Tfltr", "ap.gen.Tfltr", "1");
        % LVPL: ipl = 0 for |V| <= Zerox, Lvpl1 (|V| - Zerox) / (Brkpt - Zerox)
        % up to Brkpt, no limit (1e6) above or with Lvplsw = 0;
        % ip_l = sat(ip, +-ipl). LVACM: ip = k ip_l, k = sat((|V| - Lvpnt0) /
        % (Lvpnt1 - Lvpnt0), 0, 1). |V| = V_f (V_term: the converter control's |v|).
        kc(gs, "Zerox", "ap.gen.Zerox");  kc(gs, "Brkpt - Zerox", "ap.gen.Brkpt - ap.gen.Zerox");
        kc(gs, "Brkpt", "ap.gen.Brkpt");  kc(gs, "zero ipl", "0");  kc(gs, "no limit", "1e6");
        kc(gs, "no limit 2", "1e6");  kc(gs, "Lvplsw", "ap.gen.Lvplsw");
        kc(gs, "Lvpnt0", "ap.gen.Lvpnt0");  kc(gs, "Lvpnt1 - Lvpnt0", "ap.gen.Lvpnt1 - ap.gen.Lvpnt0");
        nb(gs, "sum", "V - Zerox", "Inputs", "+-");
        nb(gs, "gain", "Lvpl1", "Gain", "ap.gen.Lvpl1");
        nb(gs, "div", "÷ (Brkpt - Zerox)");
        nb(gs, "minmax", "max 0", "Function", "max", "Inputs", "2");
        nb(gs, "rel", "V < Brkpt", "Operator", "<");
        nb(gs, "switch", "below Brkpt?", "Criteria", "u2 ~= 0");
        nb(gs, "switch", "LVPL on?", "Criteria", "u2 ~= 0");
        nb(gs, "gain", "-ipl", "Gain", "-1");
        nb(gs, "satdyn", "ip limit");
        nb(gs, "sum", "V - Lvpnt0", "Inputs", "+-");
        nb(gs, "div", "÷ (Lvpnt1 - Lvpnt0)");
        nb(gs, "sat", "k 0..1", "UpperLimit", "1", "LowerLimit", "0");
        nb(gs, "prod", "k ip");
        rowsLV = {
            [stg("@V_term", 0), stg("Tfltr"), stg(">V_f")]
            [stg("@V_f", 0), stg("V - Zerox", 1, {2, "Zerox"}), stg("Lvpl1"), stg("÷ (Brkpt - Zerox)", 1, {2, "Brkpt - Zerox"}), ...
             stg("max 0", 1, {2, "zero ipl"}), stg(">ipl_lin")]
            [stg("@V_f", 0), stg("V < Brkpt", 1, {2, "Brkpt"}), stg(">below_brk")]
            [stg("@ipl_lin", 0), stg("below Brkpt?", 1, {2, "@below_brk"; 3, "no limit"}), stg("LVPL on?", 1, {2, "Lvplsw"; 3, "no limit 2"}), stg(">ipl")]
            [stg("@ipl", 0), stg("-ipl"), stg(">ipl_neg")]
            [stg("@ip_raw", 0), stg("ip limit", 2, {1, "@ipl"; 3, "@ipl_neg"}), stg(">ip_l")]
            [stg("@V_f", 0), stg("V - Lvpnt0", 1, {2, "Lvpnt0"}), stg("÷ (Lvpnt1 - Lvpnt0)", 1, {2, "Lvpnt1 - Lvpnt0"}), stg("k 0..1"), stg(">k_lvacm")]
            [stg("@ip_l", 0), stg("k ip", 1, {2, "@k_lvacm"}), stg(">ip")]};
        rowsG = [{
            [stg("@ip_cmd", 0), stg("Rrpwr"), stg("Tg ip"), stg(">ip_raw")]
            [stg("@iq_cmd", 0), stg("Iqrmax"), stg("Tg iq"), stg(">iq")]}; rowsLV];
        gTitle = "Converter (WECC REGC_A)";
    end
    % inside the blocks: inputs -> the rows above -> outputs
    gin = ["ip_cmd", "iq_cmd"];
    if type ~= "WT", gin(end+1) = "V_term"; end      % LVPL, LVACM
    fillBlock(gs, gin, ["ip", "iq"], rowsG, gTitle, cm);
    layoutConverter(gs, type == "WT", gTitle);
    sG = {2, "@iq_cmd"};
    if type ~= "WT", sG(end+1, :) = {3, "@V_term"}; end
    rowsGB = {[stg("@ip_cmd", 0), stg(gName, 1, sG, {2, "iq"}), stg(">ip")]};
    [y, h3, r3] = ctrlSection(mdl, gTitle, rowsGB, x, y, cm, areaColor("asset"));
    hMid = [h1 h2 h3];  rMax = max([r1 r2 r3]);

    if isB
        % battery energy: dSOC/dt = -kSOC * P  (P in pu, + = discharge)
        nb(mdl, "gain", "kSOC", "Gain", "-ap.kSOC");
        nb(mdl, "int", "SOC int", "InitialCondition", "ap.SOC0");
        rowsB = {[stg("@P", 0), stg("kSOC"), stg("SOC int"), stg(">SOC")]};
        [~, h4, r4] = ctrlSection(mdl, "Battery energy", rowsB, x, y, cm, areaColor("asset"));
        hMid(end+1) = h4;  rMax = max(rMax, r4);
    end

    outs = ["P", "Q", "P_avail", "ip", "iq", "th_pll"];
    if isB, outs(end+1) = "SOC"; end
    outs = [outs, "m_abc", "i_mag", "i_ang"];            % to the network's converter
    hOut = ctrlOutputs(mdl, outs, "@" + outs, rMax + 110, cm);
    alignColumns(hIn, hMid, hOut);
    % layout: the template models/layout/asset.json (the WT_asset hand
    % layout); PV and BESS by role; the converter's V_term as a label
    f = fullfile(currentProject().RootFolder, "models", "layout", "asset.json");
    if isfile(f)
        if type == "WT"
            r = applyLayout(mdl, f);
        else
            m = ["Generator system", "Converter"; "P_wind_avail", src
                 "Generator system (IEC 61400-27-1 Type 4)", gTitle
                 "Asset controller (WT_ctrl)", "Asset controller (" + ctrl + ")"];
            if src == "", m = m([1 3 4], :); end
            tg = dictionary(string.empty, string.empty);  pl = cell(0, 3);
            if isB
                % battery energy at the bottom of the converter area; SOC out
                % as a label (SOC feeds the controller and the SOC outport, a
                % line would cross the converter)
                tg = dictionary("SOC int", "SOC");
                pl = {"kSOC", 1010, 400;  "SOC int", 1100, 400;  "SOC", 1685, 350};
            end
            r = applyLayout(mdl, f, Map=dictionary(m(:, 1), m(:, 2)), Tags=tg, Place=pl);
        end
        if ~isempty(r.missing),  fprintf("  %s template: not here: %s\n", mdl, strjoin(r.missing, ", ")); end
        if ~isempty(r.unplaced), fprintf("  %s template: placed by its neighbours: %s\n", mdl, strjoin(r.unplaced, ", ")); end
    end
    save_system(mdl, fullfile(folder, mdl + ".slx"));
    close_system(mdl);
    registerInProject(fullfile(folder, mdl + ".slx"));
end

function layoutConverter(gs, isWT, title)
    % inside of the Generator system (WT) / Converter (PV, BESS) block, in
    % the style of the BESS_ctrl hand layout (docs/layout_rules.md): rows
    % with their ports level, lines; labels only where a line would cross
    b = @(n) gs + "/" + n;
    if isWT
        % IEC Type 4: two rows, ip and iq
        putAt(gs, "dipmax", 200, "in", 1, 60);  putAt(gs, "Tg ip", 290, "in", 1, 60);
        putAt(gs, "diqmax", 200, "in", 1, 140);  putAt(gs, "Tg iq", 290, "in", 1, 140);
        putAt(gs, "ip_cmd", 40, "out", 1, 60);  putAt(gs, "iq_cmd", 40, "out", 1, 140);
        putAt(gs, "ip", 440, "in", 1, portY(b("Tg ip"), "out", 1));
        putAt(gs, "iq", 440, "in", 1, portY(b("Tg iq"), "out", 1));
        main = ["dipmax", "Tg ip", "diqmax", "Tg iq"];
        tags = dictionary(string.empty, string.empty);  keep = strings(1, 0);
    else
        % REGC_A: LVPL on top, its switches stepped down so that ipl meets
        % the ip limit's upper port; the ip row into the ip limit and k ip;
        % -ipl into the lower port; LVACM below, up into k ip; iq at the
        % bottom
        for n = ["below Brkpt?", "LVPL on?"], set_param(b(n), "Position", [0 0 40 120]); end
        set_param(b("ip limit"), "Position", [0 0 50 270]);   % its u port well below LVPL on?
        yA = 80;
        putAt(gs, "Tfltr", 150, "in", 1, yA);
        putAt(gs, "V - Zerox", 360, "in", 1, yA);  placeLeft(gs, "Zerox", b("V - Zerox"), 2, 15);
        putAt(gs, "Lvpl1", 450, "in", 1, portY(b("V - Zerox"), "out", 1));
        putAt(gs, "÷ (Brkpt - Zerox)", 790, "in", 1, portY(b("Lvpl1"), "out", 1));
        placeLeft(gs, "Brkpt - Zerox", b("÷ (Brkpt - Zerox)"), 2, 15);
        putAt(gs, "max 0", 920, "in", 1, portY(b("÷ (Brkpt - Zerox)"), "out", 1));
        placeLeft(gs, "zero ipl", b("max 0"), 2, 15);
        putAt(gs, "below Brkpt?", 1020, "in", 1, portY(b("max 0"), "out", 1));
        placeLeft(gs, "no limit", b("below Brkpt?"), 3, 15);
        putAt(gs, "LVPL on?", 1260, "in", 1, portY(b("below Brkpt?"), "out", 1));
        placeLeft(gs, "Lvplsw", b("LVPL on?"), 2, 15);  placeLeft(gs, "no limit 2", b("LVPL on?"), 3, 15);
        putAt(gs, "ip limit", 1420, "in", 1, portY(b("LVPL on?"), "out", 1));
        yIp = portY(b("ip limit"), "in", 2);
        putAt(gs, "V < Brkpt", 360, "in", 1, yA + 70);  placeLeft(gs, "Brkpt", b("V < Brkpt"), 2, 15);
        putAt(gs, "Rrpwr", 360, "in", 1, yIp);  putAt(gs, "Tg ip", 460, "in", 1, yIp);
        putAt(gs, "-ipl", 1280, "out", 1, portY(b("ip limit"), "in", 3));
        putAt(gs, "k ip", 1530, "in", 1, portY(b("ip limit"), "out", 1));
        yL = portY(b("ip limit"), "in", 3) + 70;
        putAt(gs, "V - Lvpnt0", 360, "in", 1, yL);  placeLeft(gs, "Lvpnt0", b("V - Lvpnt0"), 2, 15);
        putAt(gs, "÷ (Lvpnt1 - Lvpnt0)", 740, "in", 1, portY(b("V - Lvpnt0"), "out", 1));
        placeLeft(gs, "Lvpnt1 - Lvpnt0", b("÷ (Lvpnt1 - Lvpnt0)"), 2, 15);
        putAt(gs, "k 0..1", 830, "in", 1, portY(b("÷ (Lvpnt1 - Lvpnt0)"), "out", 1));
        yIq = yL + 70;
        putAt(gs, "Iqrmax", 360, "in", 1, yIq);  putAt(gs, "Tg iq", 460, "in", 1, yIq);
        putAt(gs, "ip_cmd", 40, "out", 1, yIp);  putAt(gs, "iq_cmd", 40, "out", 1, yIq);
        putAt(gs, "V_term", 40, "out", 1, yA);
        putAt(gs, "ip", 1650, "in", 1, portY(b("k ip"), "out", 1));
        putAt(gs, "iq", 1650, "in", 1, portY(b("Tg iq"), "out", 1));
        main = ["Tfltr", "V - Zerox", "Zerox", "Lvpl1", "÷ (Brkpt - Zerox)", "Brkpt - Zerox", "max 0", "zero ipl", ...
                "below Brkpt?", "no limit", "LVPL on?", "Lvplsw", "no limit 2", "ip limit", "V < Brkpt", "Brkpt", ...
                "Rrpwr", "Tg ip", "-ipl", "k ip", "V - Lvpnt0", "Lvpnt0", "÷ (Lvpnt1 - Lvpnt0)", ...
                "Lvpnt1 - Lvpnt0", "k 0..1", "Iqrmax", "Tg iq"];
        % V_f feeds three rows; below_brk would cross the LVPL row; -ipl
        % below the ip row (a line from ipl would cross it)
        tags = dictionary(["Tfltr", "V < Brkpt", "LVPL on?"], ["V_f", "below_brk", "ipl"]);
        keep = ["V_term->Tfltr", "Tfltr->V - Zerox", "LVPL on?->ip limit"];
    end
    % areas: inputs | the block's function | outputs
    ins = string(get_param(find_system(gs, "SearchDepth", 1, "BlockType", "Inport"), "Name"))';
    outs = string(get_param(find_system(gs, "SearchDepth", 1, "BlockType", "Outport"), "Name"))';
    box = @(n) cell2mat(arrayfun(@(x) get_param(b(x), "Position"), n(:), "UniformOutput", false));
    Pm = box(main);  Pi = box(ins);  Po = box(outs);
    top = min([Pm(:, 2); Pi(:, 2); Po(:, 2)]) - 40;  bot = max([Pm(:, 4); Pi(:, 4); Po(:, 4)]) + 30;
    A = struct("title", {"Inputs", title, "Outputs"}, ...
        "pos", {[min(Pi(:, 1)) - 20, top, max(Pi(:, 3)) + 30, bot], ...
                [max(min(Pm(:, 1)) - 140, max(Pi(:, 3)) + 50), top, max(Pm(:, 3)) + 20, bot], ...
                [max(min(Po(:, 1)) - 20, max(Pm(:, 3)) + 40), top, max(Po(:, 3)) + 20, bot]}, ...
        "color", {areaColor("interface"), areaColor("asset"), areaColor("interface")});
    applyCodedLayout(gs, A, tags, keep);
    if ~isWT
        % the [ipl] label above its line, so the line into the ip limit's
        % upper port stays straight
        E0 = signalEdges(gs);
        g = find_system(gs, "SearchDepth", 1, "FindAll", "on", "BlockType", "Goto", "GotoTag", "ipl");
        sp = portH2(b("LVPL on?"), "out", 1);  ps = get_param(sp, "Position");
        p = get_param(g, "Position");  w = p(3) - p(1);  h = p(4) - p(2);
        gp = get_param(g, "PortHandles");  delete_line(get_param(gp.Inport, "Line"));
        dp = portH2(b("ip limit"), "in", 1);  delete_line(get_param(dp, "Line"));
        set_param(g, "Position", [ps(1) + 30, ps(2) - 35 - h / 2, ps(1) + 30 + w, ps(2) - 35 + h / 2]);
        add_line(gs, sp, dp, "autorouting", "smart");
        add_line(gs, sp, gp.Inport, "autorouting", "smart");
        if ~isequal(signalEdges(gs), E0), error("layoutConverter:connections", "connections changed in %s", gs); end
    end
end

function p = portH2(blk, kind, k)
    ph = get_param(blk, "PortHandles");
    if kind == "in", p = ph.Inport(k); else, p = ph.Outport(k); end
end

function fillBlock(sub, ins, outs, rows, title, cm)
    % contents of a virtual subsystem of an asset: inports -> Goto, the rows
    % in one area, From -> outports
    [hI, x] = ctrlInputs(sub, ins, repmat("1", 1, numel(ins)), cm, "-1");
    [~, h, r] = ctrlSection(sub, title, rows, x, 20, cm, areaColor("asset"));
    hO = ctrlOutputs(sub, outs, "@" + outs, r + 110, cm);
    alignColumns(hI, h, hO);
    set_param(sub, "BackgroundColor", areaColor("asset"), "Description", title);
end

function contLag(sys, name, T, y0)
    % continuous first-order lag 1/(T s + 1), initial output y0 (default
    % 0), built as
    % err -> gain 1/T -> integrator with feedback: the same as a Transfer Fcn
    % block, but its parameter "1/(T)" stays tunable in generated code (a
    % Transfer Fcn denominator "[T 1]" does not: vector concatenation)
    blk = sys + "/" + name;
    add_block("built-in/Subsystem", blk, "Position", [0 0 70 34]);
    add_block("built-in/Inport", blk + "/u", "Position", [20 43 50 57]);
    add_block("simulink/Math Operations/Sum", blk + "/err", "Inputs", "+-", "IconShape", "rectangular", ...
        "Position", [90 35 115 65]);
    add_block("simulink/Math Operations/Gain", blk + "/gain", "Gain", "1/(" + T + ")", "Position", [145 35 205 65]);
    if nargin < 4, y0 = "0"; end
    add_block("simulink/Continuous/Integrator", blk + "/state", "InitialCondition", y0, "Position", [235 35 265 65]);
    add_block("built-in/Outport", blk + "/y", "Position", [520 43 550 57]);
    add_line(blk, "u/1", "err/1");  add_line(blk, "err/1", "gain/1");
    add_line(blk, "gain/1", "state/1");  add_line(blk, "state/1", "y/1");
    add_line(blk, "state/1", "err/2", "autorouting", "on");
    tn = extractBefore(name + " ", " ");                % "Tg ip" -> Tg
    set_param(blk, "Mask", "on", "MaskDisplay", "disp('1 / (" + tn + " s + 1)')", "MaskIconOpaque", "off", ...
        "Description", "first-order lag " + tn);
end
