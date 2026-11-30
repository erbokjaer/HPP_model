function converterControl(cc)
%CONVERTERCONTROL  Contents of an asset's "Converter control" subsystem.
%   converterControl(cc) fills the (emptied) subsystem cc: the converter
%   control of a grid-following converter, between the asset controller
%   (current commands ip, iq) and the network's converter model. It works
%   from one measurement of the network: the filter voltage v and the
%   converter current i, space phasors in the network frame (rotating at
%   w0), asset pu, at the converter-control rate HPP_Tconv (the network
%   step in EMT, p.sim.Ts otherwise; in EMT they are instantaneous, in the
%   phasor and nodal network phasors). Five blocks:
%   - PLL (PLL_asset, argument ap.pll) on v at HPP_Tconv: th_pll, the angle
%     of the PLL frame in the network frame, and f_pll;
%   - current loop at HPP_Tconv: i and v into the PLL frame; reference
%     i* = (ip - j iq) + j Cf v (grid current + filter capacitor current),
%     limited to |i*| <= Imax keeping its angle; PI per axis (kp, ki,
%     clamping) with decoupling j L1 i and feed-forward of v (EMT,
%     ap.conv.dynamic = 1) or the quasi-static model v + (R1 + j L1) i*
%     (phasor and nodal network: there the filter currents follow the
%     voltages algebraically, a PI loop on them is unstable at any step);
%     |v_c| <= VdcNet; back to the network frame;
%   - modulation: m_abc = Inverse Park(v_c / VdcNet, w0 t) (EMT), m_mag =
%     |v_c| / VdcNet, m_ang = angle(v_c) (phasor mode);
%   - measurement filter: v and i through a first-order filter (time
%     constant ap.conv.Tmeas) at HPP_Tconv, then to p.sim.Ts for the asset
%     controller (anti-aliasing; a pass-through when HPP_Tconv = p.sim.Ts);
%   - terminal quantities at p.sim.Ts: V_term = |v|, the grid current
%     i - j Cf v (with the LCL filter of the Simscape network, ap.conv.lcl)
%     and P + j Q = v conj(grid current).
%   Parameters: ap.conv (converterParameters, deriveParameters), ap.pll.
%   Ports: in 1 ip 2 iq (asset pu, PLL frame, p.sim.Ts) 3 v_re 4 v_im
%   5 i_re 6 i_im; out 1 th_pll 2 f_pll 3 V_term 4 P 5 Q (p.sim.Ts) 6 m_abc
%   7 m_mag 8 m_ang (HPP_Tconv).
    cc = string(cc);
    for b = string(find_system(cc, "SearchDepth", 1, "Type", "block"))'
        if b ~= cc, delete_block(b); end
    end
    L = find_system(cc, "SearchDepth", 1, "FindAll", "on", "Type", "line");
    if ~isempty(L), delete_line(L); end
    T = "HPP_Tconv";
    % layout as the controllers: inputs -> labels (Goto) on the left; each
    % signal path one straight row (rowChain), other inputs from labels
    % next to their ports; outputs at the row ends
    ins = ["ip", "iq", "v_re", "v_im", "i_re", "i_im"];
    for k = 1:6
        add_block("simulink/Sources/In1", cc + "/" + ins(k), "Port", num2str(k), "Position", [0 0 30 14]);
    end
    outs = ["th_pll", "f_pll", "V_term", "P", "Q", "m_abc", "m_mag", "m_ang"];
    for k = 1:8
        add_block("simulink/Sinks/Out1", cc + "/" + outs(k), "Port", num2str(k), "Position", [0 0 30 14]);
    end
    pllBlock(cc + "/PLL", [0 0 120 100], T);
    loopBlock(cc + "/current loop", [0 0 140 300], T);
    modulationBlock(cc + "/modulation", [0 0 120 110], T);
    filterBlock(cc + "/measurement filter", [0 0 120 160], T);
    terminalBlock(cc + "/terminal quantities", [0 0 140 160]);
    for k = 1:2
        add_block("simulink/Signal Attributes/Rate Transition", cc + "/" + outs(k) + " to Tsim", ...
            "OutPortSampleTime", "Tsim", "Position", [0 0 30 24]);
    end
    cm.ref = ["vc_im", "m_mag", "m_ang"];
    cm.meas = ["v_re", "v_im", "i_re", "i_im", "th", "f", "v_re_f", "v_im_f", "i_re_f", "i_im_f", "P", "Q"];
    y = inGotos(cc, ["v_re", "v_im", "i_re", "i_im"], 30, 300, cm);
    R = {
        [stg("@v_re", 0), stg("PLL", 1, {2, "@v_im"}, {2, "f"}), stg(">th")]
        [stg("@th", 0), stg("th_pll to Tsim"), stg("th_pll")]
        [stg("@f", 0), stg("f_pll to Tsim"), stg("f_pll")]
        [stg("ip", 0), stg("current loop", 1, {2, "iq"; 3, "@th"; 4, "@v_re"; 5, "@v_im"; 6, "@i_re"; 7, "@i_im"}, {2, "vc_im"}), ...
         stg("modulation", 1, {2, "@vc_im"}, {2, "m_mag"; 3, "m_ang"}), stg("m_abc")]
        [stg("@m_mag", 0), stg("m_mag")]
        [stg("@m_ang", 0), stg("m_ang")]
        [stg("@v_re", 0), stg("measurement filter", 1, {2, "@v_im"; 3, "@i_re"; 4, "@i_im"}, ...
         {2, "v_im_f"; 3, "i_re_f"; 4, "i_im_f"}), stg(">v_re_f")]
        [stg("@v_re_f", 0), stg("terminal quantities", 1, {2, "@v_im_f"; 3, "@i_re_f"; 4, "@i_im_f"}, {2, "P"; 3, "Q"}), ...
         stg("V_term")]
        [stg("@P", 0), stg("P")]
        [stg("@Q", 0), stg("Q")]};
    stackRows(cc, 260, 20, R, cm);
    set_param(cc, "BackgroundColor", "[0.92 0.96 1.0]", "Description", ...
        "Converter control of the asset (converterControl.m): PLL, current loop and modulation at HPP_Tconv " + ...
        "from the network's measurement of the filter voltage and converter current; the measurement " + ...
        "filtered to p.sim.Ts for the asset controller (V_term, P, Q).");
end

%% ------------------------------------------------------------- blocks
function pllBlock(b, pos, T)
    % the asset PLL (PLL_asset, argument ap.pll) on the filter voltage
    % at HPP_Tconv; in 1 v_re 2 v_im; out 1 th 2 f
    newBlock(b, pos, ["v_re", "v_im"], ["th", "f"]);
    add_block("simulink/Ports & Subsystems/Model", b + "/PLL_asset", "ModelName", "PLL_asset", "Position", [120 30 240 100]);
    Simulink.ModelReference.refresh(b + "/PLL_asset");
    setArgLocal(b + "/PLL_asset", "pll", "ap.pll");
    add_line(b, "v_re/1", "PLL_asset/1");  add_line(b, "v_im/1", "PLL_asset/2");
    add_line(b, "PLL_asset/1", "th/1");  add_line(b, "PLL_asset/2", "f/1");
    set_param(b, "Description", "Asset PLL: the SRF-PLL model PLL_asset (argument ap.pll) at the converter-control " + ...
        "rate on the filter voltage; th = angle of the PLL frame in the network frame [rad], f [pu].");
end

function loopBlock(b, pos, T)
    % current loop: in 1 ip 2 iq (p.sim.Ts) 3 th 4 v_re 5 v_im 6 i_re
    % 7 i_im (HPP_Tconv); out 1 vc_re 2 vc_im (converter voltage, network
    % frame, pu)
    newBlock(b, pos, ["ip", "iq", "th", "v_re", "v_im", "i_re", "i_im"], ["vc_re", "vc_im"]);
    for x = ["ip", "iq"]
        add_block("simulink/Signal Attributes/Rate Transition", b + "/RT " + x, "OutPortSampleTime", T, "Position", [0 0 30 24]);
    end
    add_block("simulink/Math Operations/Trigonometric Function", b + "/cos", "Operator", "cos", "Position", [0 0 30 20]);
    add_block("simulink/Math Operations/Trigonometric Function", b + "/sin", "Operator", "sin", "Position", [0 0 30 20]);
    rotateBlock(b + "/v to PLL frame", [0 0 80 80], false);
    rotateBlock(b + "/i to PLL frame", [0 0 80 80], false);
    refBlock(b + "/reference", [0 0 100 120]);
    voltageBlock(b + "/converter voltage", [0 0 120 190], T);
    rotateBlock(b + "/to network frame", [0 0 80 80], true);
    cm.ref = ["iq_set", "id_ref", "iq_ref", "vcq"];
    cm.meas = ["th", "v_re", "v_im", "i_re", "i_im", "c", "s", "v_d", "v_q", "i_d", "i_q"];
    y = inGotos(b, ["th", "v_re", "v_im", "i_re", "i_im"], 30, 260, cm);
    R = {
        [stg("@th", 0), stg("cos"), stg(">c")]
        [stg("@th", 0), stg("sin"), stg(">s")]
        [stg("@v_re", 0), stg("v to PLL frame", 1, {2, "@v_im"; 3, "@c"; 4, "@s"}, {2, "v_q"}), stg(">v_d")]
        [stg("@i_re", 0), stg("i to PLL frame", 1, {2, "@i_im"; 3, "@c"; 4, "@s"}, {2, "i_q"}), stg(">i_d")]
        [stg("iq", 0), stg("RT iq"), stg(">iq_set")]
        [stg("ip", 0), stg("RT ip"), stg("reference", 1, {2, "@iq_set"; 3, "@v_d"; 4, "@v_q"}, {2, "iq_ref"}), stg(">id_ref")]
        [stg("@id_ref", 0), stg("converter voltage", 1, {2, "@iq_ref"; 3, "@v_d"; 4, "@v_q"; 5, "@i_d"; 6, "@i_q"}, {2, "vcq"}), ...
         stg("to network frame", 1, {2, "@vcq"; 3, "@c"; 4, "@s"}, {2, "vc_im_n"}), stg("vc_re")]
        [stg("@vc_im_n", 0), stg("vc_im")]};
    stackRows(b, 200, 20, R, cm);
    set_param(b, "Description", "Current loop at the converter-control rate: measurements into the PLL frame, " + ...
        "reference and current limit, converter voltage (PI loop in EMT, quasi-static model otherwise), back " + ...
        "to the network frame.");
end

function refBlock(b, pos)
    % i* = (ip - j iq) + j Cf v, limited to Imax keeping its angle;
    % in 1 ip 2 iq 3 vd 4 vq; out 1 id* 2 iq*
    newBlock(b, pos, ["ip", "iq", "vd", "vq"], ["id*", "iq*"]);
    add_block("simulink/Math Operations/Gain", b + "/Cf vq", "Gain", "ap.conv.Cf", "Position", [120 130 170 150]);
    add_block("simulink/Math Operations/Gain", b + "/Cf vd", "Gain", "ap.conv.Cf", "Position", [120 90 170 110]);
    add_block("simulink/Math Operations/Sum", b + "/d", "Inputs", "|+-", "IconShape", "round", "Position", [220 30 240 50]);
    add_block("simulink/Math Operations/Sum", b + "/q", "Inputs", "|-+", "IconShape", "round", "Position", [220 70 240 90]);
    add_line(b, "vq/1", "Cf vq/1", "autorouting", "smart");  add_line(b, "vd/1", "Cf vd/1", "autorouting", "smart");
    add_line(b, "ip/1", "d/1", "autorouting", "smart");  add_line(b, "Cf vq/1", "d/2", "autorouting", "smart");
    add_line(b, "iq/1", "q/1", "autorouting", "smart");  add_line(b, "Cf vd/1", "q/2", "autorouting", "smart");
    limitBlock(b + "/current limit", [300 30 400 110], "ap.conv.Imax");
    add_line(b, "d/1", "current limit/1", "autorouting", "smart");  add_line(b, "q/1", "current limit/2", "autorouting", "smart");
    add_line(b, "current limit/1", "id*/1", "autorouting", "smart");  add_line(b, "current limit/2", "iq*/1", "autorouting", "smart");
    set_param(b, "Description", "Current reference i* = (ip - j iq) + j Cf v (grid current + filter capacitor " + ...
        "current), limited to |i*| <= Imax keeping its angle.");
end

function voltageBlock(b, pos, T)
    % in 1 id* 2 iq* 3 vd 4 vq 5 id 6 iq; out 1 vcd 2 vcq (|vc| <= VdcNet)
    %   PI loop (ap.conv.dynamic = 1): vc = PI(i* - i) + j L1 i + v
    %   quasi-static model: vc = v + (R1 + j L1) i*
    io = ["id*", "iq*", "vd", "vq", "id", "iq"];
    newBlock(b, pos, io, ["vcd", "vcq"]);
    pi_ = b + "/PI loop";  st = b + "/quasi-static";
    newBlock(pi_, [0 0 120 190], io, ["vcd", "vcq"]);
    newBlock(st, [0 0 120 130], io(1:4), ["vcd", "vcq"]);
    % PI loop: errors, PI per axis, decoupling and feed-forward
    add_block("simulink/Math Operations/Sum", pi_ + "/ed", "Inputs", "|+-", "IconShape", "round", "Position", [0 0 20 20]);
    add_block("simulink/Math Operations/Sum", pi_ + "/eq", "Inputs", "|+-", "IconShape", "round", "Position", [0 0 20 20]);
    for ax = ["d", "q"]
        add_block("simulink/Discrete/Discrete PID Controller", pi_ + "/PI " + ax, "Position", [0 0 70 30], ...
            "Controller", "PI", "P", "ap.conv.kp", "I", "ap.conv.ki", "SampleTime", T, "IntegratorMethod", "Forward Euler", ...
            "LimitOutput", "on", "UpperSaturationLimit", "ap.conv.VdcNet", "LowerSaturationLimit", "-ap.conv.VdcNet", ...
            "AntiWindupMode", "clamping");
    end
    add_block("simulink/Math Operations/Gain", pi_ + "/L1 iq", "Gain", "ap.conv.L1", "Position", [0 0 50 20]);
    add_block("simulink/Math Operations/Gain", pi_ + "/L1 id", "Gain", "ap.conv.L1", "Position", [0 0 50 20]);
    add_block("simulink/Math Operations/Sum", pi_ + "/vcd sum", "Inputs", "+-+", "IconShape", "rectangular", "Position", [0 0 20 60]);
    add_block("simulink/Math Operations/Sum", pi_ + "/vcq sum", "Inputs", "+++", "IconShape", "rectangular", "Position", [0 0 20 60]);
    cm.ref = ["id_ref", "iq_ref", "L1iq", "L1id"];  cm.meas = ["v_d", "v_q", "i_d", "i_q"];
    t = ["id_ref", "iq_ref", "v_d", "v_q", "i_d", "i_q"];
    inGotos(pi_, io, 30, 20, cm, t);
    stackRows(pi_, 200, 20, {
        [stg("@i_q", 0), stg("L1 iq"), stg(">L1iq")]
        [stg("@i_d", 0), stg("L1 id"), stg(">L1id")]
        [stg("@id_ref", 0), stg("ed", 1, {2, "@i_d"}), stg("PI d"), stg("vcd sum", 1, {2, "@L1iq"; 3, "@v_d"}), stg("vcd")]
        [stg("@iq_ref", 0), stg("eq", 1, {2, "@i_q"}), stg("PI q"), stg("vcq sum", 1, {2, "@L1id"; 3, "@v_q"}), stg("vcq")]}, cm);
    set_param(pi_, "Description", "PI per axis on the current error (kp, ki, clamping) with decoupling j L1 i and " + ...
        "feed-forward of the filter voltage.");
    % quasi-static: vcd = vd + R1 id* - L1 iq*, vcq = vq + R1 iq* + L1 id*
    g = ["R1 id*", "ap.conv.R1", "id_ref", "R1id"; "L1 iq*", "ap.conv.L1", "iq_ref", "L1iq"
         "R1 iq*", "ap.conv.R1", "iq_ref", "R1iq"; "L1 id*", "ap.conv.L1", "id_ref", "L1id"];
    for k = 1:4
        add_block("simulink/Math Operations/Gain", st + "/" + g(k, 1), "Gain", g(k, 2), "Position", [0 0 50 20]);
    end
    add_block("simulink/Math Operations/Sum", st + "/vcd sum", "Inputs", "++-", "IconShape", "rectangular", "Position", [0 0 20 60]);
    add_block("simulink/Math Operations/Sum", st + "/vcq sum", "Inputs", "+++", "IconShape", "rectangular", "Position", [0 0 20 60]);
    cmS.ref = ["id_ref", "iq_ref", "R1id", "L1iq", "R1iq", "L1id"];  cmS.meas = ["v_d", "v_q"];
    inGotos(st, io(1:4), 30, 20, cmS, t(1:4));
    Rs = cell(6, 1);
    for k = 1:4
        Rs{k} = [stg("@" + g(k, 3), 0), stg(g(k, 1)), stg(">" + g(k, 4))];
    end
    Rs{5} = [stg("@v_d", 0), stg("vcd sum", 1, {2, "@R1id"; 3, "@L1iq"}), stg("vcd")];
    Rs{6} = [stg("@v_q", 0), stg("vcq sum", 1, {2, "@R1iq"; 3, "@L1id"}), stg("vcq")];
    stackRows(st, 200, 20, Rs, cmS);
    set_param(st, "Description", "Quasi-static model of the filter inductor: vc = v + (R1 + j L1) i*, so i = i* " + ...
        "(phasor and nodal network).");
    % the choice (EMT: PI loop) and the voltage limit
    add_block("simulink/Sources/Constant", b + "/dynamic", "Value", "ap.conv.dynamic", "Position", [0 0 50 20]);
    for ax = ["d", "q"]
        add_block("simulink/Signal Routing/Switch", b + "/vc" + ax + "?", "Criteria", "u2 > Threshold", "Threshold", "0.5", ...
            "Position", [0 0 30 60]);
    end
    limitBlock(b + "/voltage limit", [0 0 100 80], "ap.conv.VdcNet");
    cmV.ref = ["id_ref", "iq_ref", "vcq_pi", "vcd_qs", "vcq_qs", "vcq_sw", "vcq_lim"];
    cmV.meas = ["v_d", "v_q", "i_d", "i_q"];
    inGotos(b, io, 30, 20, cmV, t);
    stackRows(b, 200, 20, {
        [stg("@id_ref", 0), stg("PI loop", 1, {2, "@iq_ref"; 3, "@v_d"; 4, "@v_q"; 5, "@i_d"; 6, "@i_q"}, {2, "vcq_pi"}), ...
         stg("vcd?", 1, {2, "@dyn"; 3, "@vcd_qs"}), stg("voltage limit", 1, {2, "@vcq_sw"}, {2, "vcq_lim"}), stg("vcd")]
        [stg("@vcq_pi", 0), stg("vcq?", 1, {2, "@dyn"; 3, "@vcq_qs"}), stg(">vcq_sw")]
        [stg("@id_ref", 0), stg("quasi-static", 1, {2, "@iq_ref"; 3, "@v_d"; 4, "@v_q"}, {2, "vcq_qs"}), stg(">vcd_qs")]
        [stg("dynamic", 0), stg(">dyn")]
        [stg("@vcq_lim", 0), stg("vcq")]}, cmV);
    set_param(b, "Description", "Converter voltage in the PLL frame: the PI loop (ap.conv.dynamic = 1, EMT) or the " + ...
        "quasi-static model (phasor and nodal network), limited to |vc| <= VdcNet.");
end

function modulationBlock(b, pos, T)
    % in 1 vc_re 2 vc_im; out 1 m_abc 2 m_mag 3 m_ang
    newBlock(b, pos, ["vc_re", "vc_im"], ["m_abc", "m_mag", "m_ang"]);
    add_block("simulink/Math Operations/Gain", b + "/re per Vdc", "Gain", "1/ap.conv.VdcNet", "Position", [100 30 150 50]);
    add_block("simulink/Math Operations/Gain", b + "/im per Vdc", "Gain", "1/ap.conv.VdcNet", "Position", [100 70 150 90]);
    add_line(b, "vc_re/1", "re per Vdc/1");  add_line(b, "vc_im/1", "im per Vdc/1");
    add_block("simulink/Sources/Constant", b + "/0", "Value", "0", "Position", [100 110 130 130]);
    add_block("simulink/Signal Routing/Mux", b + "/dq0", "Inputs", "3", "Position", [190 25 195 135]);
    add_line(b, "re per Vdc/1", "dq0/1", "autorouting", "smart");  add_line(b, "im per Vdc/1", "dq0/2", "autorouting", "smart");
    add_line(b, "0/1", "dq0/3", "autorouting", "smart");
    add_block("simulink/Sources/Digital Clock", b + "/clock", "SampleTime", T, "Position", [100 160 140 180]);
    add_block("simulink/Math Operations/Gain", b + "/w0 t", "Gain", "ap.pll.w0", "Position", [170 155 220 185]);
    add_line(b, "clock/1", "w0 t/1");
    add_block("ee_sl_lib/Mathematical Transforms/Inverse Park Transform", b + "/Inverse Park", "Position", [260 40 330 120]);
    add_line(b, "dq0/1", "Inverse Park/1", "autorouting", "smart");  add_line(b, "w0 t/1", "Inverse Park/2", "autorouting", "smart");
    add_line(b, "Inverse Park/1", "m_abc/1", "autorouting", "smart");
    add_block("simulink/Math Operations/Math Function", b + "/|m|", "Operator", "hypot", "Position", [260 160 300 190]);
    add_block("simulink/Math Operations/Trigonometric Function", b + "/angle", "Operator", "atan2", "Position", [260 210 300 240]);
    add_line(b, "re per Vdc/1", "|m|/1", "autorouting", "smart");  add_line(b, "im per Vdc/1", "|m|/2", "autorouting", "smart");
    add_line(b, "im per Vdc/1", "angle/1", "autorouting", "smart");  add_line(b, "re per Vdc/1", "angle/2", "autorouting", "smart");
    add_line(b, "|m|/1", "m_mag/1", "autorouting", "smart");  add_line(b, "angle/1", "m_ang/1", "autorouting", "smart");
    set_param(b, "Description", "Modulation for the network's converter model: m_abc = Inverse Park(vc / VdcNet, w0 t) " + ...
        "(EMT, modulation waves), m_mag = |vc| / VdcNet and m_ang = angle(vc) (phasor mode).");
end

function filterBlock(b, pos, T)
    % first-order filter of v and i at HPP_Tconv (a = ap.conv.aMeas:
    % y = y[k-1] + a (u - y[k-1]), starting at v = 1, i = 0), then to
    % p.sim.Ts; in 1 v_re 2 v_im 3 i_re 4 i_im; out the same, filtered
    io = ["v_re", "v_im", "i_re", "i_im"];
    newBlock(b, pos, io, io + " f");
    add_block("simulink/Signal Routing/Mux", b + "/u", "Inputs", "4", "Position", [100 20 105 180]);
    for k = 1:4
        add_line(b, io(k) + "/1", "u/" + k, "autorouting", "smart");
    end
    add_block("simulink/Math Operations/Sum", b + "/u - y", "Inputs", "|+-", "IconShape", "round", "Position", [150 90 170 110]);
    add_block("simulink/Math Operations/Gain", b + "/a", "Gain", "ap.conv.aMeas", "Position", [200 85 240 115]);
    add_block("simulink/Math Operations/Sum", b + "/y", "Inputs", "|++", "IconShape", "round", "Position", [280 90 300 110]);
    add_block("simulink/Discrete/Unit Delay", b + "/y[k-1]", "SampleTime", T, "InitialCondition", "[1; 0; 0; 0]", ...
        "Position", [280 150 310 180], "Orientation", "left");
    add_line(b, "u/1", "u - y/1");  add_line(b, "u - y/1", "a/1");  add_line(b, "a/1", "y/1");
    add_line(b, "y/1", "y[k-1]/1", "autorouting", "smart");  add_line(b, "y[k-1]/1", "y/2", "autorouting", "smart");
    add_line(b, "y[k-1]/1", "u - y/2", "autorouting", "smart");
    add_block("simulink/Signal Attributes/Rate Transition", b + "/to Tsim", "OutPortSampleTime", "Tsim", "Position", [350 85 380 115]);
    add_line(b, "y/1", "to Tsim/1");
    add_block("simulink/Signal Routing/Demux", b + "/y demux", "Outputs", "4", "Position", [420 20 425 180]);
    add_line(b, "to Tsim/1", "y demux/1");
    for k = 1:4
        add_line(b, "y demux/" + k, io(k) + " f/1", "autorouting", "smart");
    end
    set_param(b, "Description", "Anti-aliasing for the asset controller: first-order filter (time constant " + ...
        "ap.conv.Tmeas) of the measurement at the converter-control rate, then sampled at p.sim.Ts; a pass-through " + ...
        "when both rates are equal.");
end

function terminalBlock(b, pos)
    % in 1 v_re 2 v_im 3 i_re 4 i_im (p.sim.Ts); out 1 V_term 2 P 3 Q:
    % |v|, P + j Q = v conj(i2), grid current i2 = i - j Cf lcl v
    newBlock(b, pos, ["v_re", "v_im", "i_re", "i_im"], ["V_term", "P", "Q"]);
    add_block("simulink/Math Operations/Math Function", b + "/|v|", "Operator", "hypot", "Position", [0 0 40 40]);
    for x = ["v_im", "v_re"]
        add_block("simulink/Math Operations/Gain", b + "/Cf " + x, "Gain", "ap.conv.Cf*ap.conv.lcl", "Position", [0 0 60 20]);
    end
    add_block("simulink/Math Operations/Sum", b + "/i2_re", "Inputs", "|++", "IconShape", "round", "Position", [0 0 20 20]);
    add_block("simulink/Math Operations/Sum", b + "/i2_im", "Inputs", "|+-", "IconShape", "round", "Position", [0 0 20 20]);
    for x = ["v_re i2_re", "v_im i2_im", "v_im i2_re", "v_re i2_im"]
        add_block("simulink/Math Operations/Product", b + "/" + x, "Position", [0 0 30 40]);
    end
    add_block("simulink/Math Operations/Sum", b + "/P sum", "Inputs", "|++", "IconShape", "round", "Position", [0 0 20 20]);
    add_block("simulink/Math Operations/Sum", b + "/Q sum", "Inputs", "|+-", "IconShape", "round", "Position", [0 0 20 20]);
    cm.ref = string.empty;  cm.meas = ["v_re", "v_im", "i_re", "i_im", "Cfv_im", "Cfv_re", "i2_re", "i2_im", "P2", "Q2"];
    inGotos(b, ["v_re", "v_im", "i_re", "i_im"], 30, 20, cm);
    stackRows(b, 200, 20, {
        [stg("@v_re", 0), stg("|v|", 1, {2, "@v_im"}), stg("V_term")]
        [stg("@v_im", 0), stg("Cf v_im"), stg(">Cfv_im")]
        [stg("@v_re", 0), stg("Cf v_re"), stg(">Cfv_re")]
        [stg("@i_re", 0), stg("i2_re", 1, {2, "@Cfv_im"}), stg(">i2_re")]
        [stg("@i_im", 0), stg("i2_im", 1, {2, "@Cfv_re"}), stg(">i2_im")]
        [stg("@v_im", 0), stg("v_im i2_im", 1, {2, "@i2_im"}), stg(">P2")]
        [stg("@v_re", 0), stg("v_re i2_re", 1, {2, "@i2_re"}), stg("P sum", 1, {2, "@P2"}), stg("P")]
        [stg("@v_re", 0), stg("v_re i2_im", 1, {2, "@i2_im"}), stg(">Q2")]
        [stg("@v_im", 0), stg("v_im i2_re", 1, {2, "@i2_re"}), stg("Q sum", 1, {2, "@Q2"}), stg("Q")]}, cm);
    set_param(b, "Description", "Terminal quantities for the asset controller: V_term = |v|, grid current i - j Cf v " + ...
        "(the filter capacitor of the Simscape network), P + j Q = v conj(grid current) [asset pu].");
end

%% ------------------------------------------------------------ helpers
function y = inGotos(sys, ports, x, y, cm, tags)
    % inports -> labels (Goto) in a column at x from y; tags default to the
    % port names; returns the bottom
    if nargin < 6, tags = ports; end
    for k = 1:numel(ports)
        y = rowChain(sys, x, y, [stg(ports(k), 0), stg(">" + tags(k))], cm) + 20;
    end
end

function y = stackRows(sys, x, y, rows, cm)
    % rows (rowChain) one below the other from y at x; returns the bottom
    for k = 1:numel(rows)
        y = rowChain(sys, x, y, rows{k}, cm) + 40;
    end
    roundSides(sys);
end

function roundSides(sys)
    % round sums: the label of the second input below the sum, the line
    % up into it with one corner; the sum without its name
    S = string(find_system(sys, "SearchDepth", 1, "BlockType", "Sum", "IconShape", "round"));
    for b = S'
        set_param(b, "ShowName", "off");
        lh = get_param(b, "LineHandles");  l = lh.Inport(2);
        if l <= 0, continue, end
        src = get_param(l, "SrcBlockHandle");
        if get_param(src, "BlockType") ~= "From", continue, end
        ph = get_param(b, "PortHandles");  pin = get_param(ph.Inport(2), "Position");
        delete_line(l);
        p = get_param(src, "Position");  w = p(3) - p(1);  h = p(4) - p(2);
        y0 = pin(2) + 30;
        set_param(src, "Position", [pin(1) - 25 - w, y0 - h/2, pin(1) - 25, y0 + h/2]);
        sp = get_param(src, "PortHandles").Outport;  po = get_param(sp, "Position");
        l = add_line(sys, sp, ph.Inport(2));
        set_param(l, "Points", [po; pin(1), po(2); pin]);
    end
end

function newBlock(b, pos, ins, outs)
    % empty subsystem with the named in- and outports
    add_block("built-in/Subsystem", b, "Position", pos);
    for k = 1:numel(ins)
        add_block("simulink/Sources/In1", b + "/" + ins(k), "Port", num2str(k), "Position", [20 40*k 50 40*k + 14]);
    end
    for k = 1:numel(outs)
        add_block("simulink/Sinks/Out1", b + "/" + outs(k), "Port", num2str(k), "Position", [900 40*k 930 40*k + 14]);
    end
end

function rotateBlock(b, pos, back)
    % rotation by the PLL angle (c = cos th, s = sin th) of (x, y):
    %   into the PLL frame (back = false): d = x c + y s, q = y c - x s
    %   back to the network frame (back = true): re = x c - y s, im = x s + y c
    % in 1 x 2 y 3 c 4 s; out 1, 2
    add_block("built-in/Subsystem", b, "Position", pos);
    n = ["x", "y", "c", "s"];
    for k = 1:4
        add_block("simulink/Sources/In1", b + "/" + n(k), "Port", num2str(k), "Position", [20 30*k 50 30*k + 14]);
    end
    prods = ["x c", "x", "c"; "y s", "y", "s"; "y c", "y", "c"; "x s", "x", "s"];
    for k = 1:4
        add_block("simulink/Math Operations/Product", b + "/" + prods(k, 1), "Position", [120 20+40*(k-1) 150 50+40*(k-1)]);
        add_line(b, prods(k, 2) + "/1", prods(k, 1) + "/1", "autorouting", "smart");
        add_line(b, prods(k, 3) + "/1", prods(k, 1) + "/2", "autorouting", "smart");
    end
    if back
        add_block("simulink/Math Operations/Sum", b + "/out 1", "Inputs", "|+-", "IconShape", "round", "Position", [200 40 220 60]);  % x c - y s
        add_block("simulink/Math Operations/Sum", b + "/out 2", "Inputs", "|++", "IconShape", "round", "Position", [200 120 220 140]); % x s + y c
        add_line(b, "x c/1", "out 1/1");  add_line(b, "y s/1", "out 1/2");
        add_line(b, "x s/1", "out 2/1");  add_line(b, "y c/1", "out 2/2");
    else
        add_block("simulink/Math Operations/Sum", b + "/out 1", "Inputs", "|++", "IconShape", "round", "Position", [200 40 220 60]);  % x c + y s
        add_block("simulink/Math Operations/Sum", b + "/out 2", "Inputs", "|+-", "IconShape", "round", "Position", [200 120 220 140]); % y c - x s
        add_line(b, "x c/1", "out 1/1");  add_line(b, "y s/1", "out 1/2");
        add_line(b, "y c/1", "out 2/1");  add_line(b, "x s/1", "out 2/2");
    end
    add_block("simulink/Sinks/Out1", b + "/1", "Port", "1", "Position", [260 43 290 57]);
    add_block("simulink/Sinks/Out1", b + "/2", "Port", "2", "Position", [260 123 290 137]);
    add_line(b, "out 1/1", "1/1");  add_line(b, "out 2/1", "2/1");
    if back
        set_param(b, "Description", "Back to the network frame: re = x cos th - y sin th, im = x sin th + y cos th.");
    else
        set_param(b, "Description", "Into the PLL frame: d = x cos th + y sin th, q = y cos th - x sin th.");
    end
end

function limitBlock(b, pos, maxExpr)
    % (x, y) scaled by min(1, max / |(x, y)|): magnitude limit, angle kept
    add_block("built-in/Subsystem", b, "Position", pos);
    add_block("simulink/Sources/In1", b + "/x", "Port", "1", "Position", [20 40 50 54]);
    add_block("simulink/Sources/In1", b + "/y", "Port", "2", "Position", [20 120 50 134]);
    add_block("simulink/Math Operations/Math Function", b + "/|.|", "Operator", "hypot", "Position", [100 70 140 100]);
    add_block("simulink/Math Operations/MinMax", b + "/no zero", "Function", "max", "Inputs", "2", "Position", [170 70 200 100]);
    add_block("simulink/Sources/Constant", b + "/eps", "Value", "1e-9", "Position", [100 120 130 140]);
    add_block("simulink/Sources/Constant", b + "/max", "Value", maxExpr, "Position", [170 20 230 40]);
    add_block("simulink/Math Operations/Divide", b + "/max over |.|", "Position", [250 30 280 90]);
    add_block("simulink/Math Operations/MinMax", b + "/k", "Function", "min", "Inputs", "2", "Position", [310 40 340 80]);
    add_block("simulink/Sources/Constant", b + "/1", "Value", "1", "Position", [250 100 280 120]);
    add_block("simulink/Math Operations/Product", b + "/k x", "Position", [380 30 410 60]);
    add_block("simulink/Math Operations/Product", b + "/k y", "Position", [380 110 410 140]);
    add_block("simulink/Sinks/Out1", b + "/x lim", "Port", "1", "Position", [450 38 480 52]);
    add_block("simulink/Sinks/Out1", b + "/y lim", "Port", "2", "Position", [450 118 480 132]);
    add_line(b, "x/1", "|.|/1", "autorouting", "smart");  add_line(b, "y/1", "|.|/2", "autorouting", "smart");
    add_line(b, "|.|/1", "no zero/1");  add_line(b, "eps/1", "no zero/2", "autorouting", "smart");
    add_line(b, "max/1", "max over |.|/1", "autorouting", "smart");  add_line(b, "no zero/1", "max over |.|/2", "autorouting", "smart");
    add_line(b, "max over |.|/1", "k/1", "autorouting", "smart");  add_line(b, "1/1", "k/2", "autorouting", "smart");
    add_line(b, "k/1", "k x/1", "autorouting", "smart");  add_line(b, "x/1", "k x/2", "autorouting", "smart");
    add_line(b, "k/1", "k y/1", "autorouting", "smart");  add_line(b, "y/1", "k y/2", "autorouting", "smart");
    add_line(b, "k x/1", "x lim/1");  add_line(b, "k y/1", "y lim/1");
    set_param(b, "Description", "Magnitude limit keeping the angle: (x, y) min(1, " + maxExpr + " / |(x, y)|).");
end

function setArgLocal(blk, name, value)
    ip = get_param(blk, "InstanceParameters");
    k = strcmp({ip.Name}, name);
    ip(k).Value = char(value);
    set_param(blk, "InstanceParameters", ip);
end
