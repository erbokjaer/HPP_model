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
    ins = ["ip", "iq", "v_re", "v_im", "i_re", "i_im"];
    yIn = [60 100 260 300 340 380];
    for k = 1:6
        add_block("simulink/Sources/In1", cc + "/" + ins(k), "Port", num2str(k), "Position", [30 yIn(k) 60 yIn(k) + 14]);
    end
    outs = ["th_pll", "f_pll", "V_term", "P", "Q", "m_abc", "m_mag", "m_ang"];
    yOut = [40 80 460 500 540 160 200 240];
    for k = 1:8
        add_block("simulink/Sinks/Out1", cc + "/" + outs(k), "Port", num2str(k), "Position", [1000 yOut(k) 1030 yOut(k) + 14]);
    end
    % the five blocks
    pllBlock(cc + "/PLL", [300 20 420 120], T);
    loopBlock(cc + "/current loop", [500 50 640 400], T);
    modulationBlock(cc + "/modulation", [760 150 880 260], T);
    filterBlock(cc + "/measurement filter", [300 440 420 600], T);
    terminalBlock(cc + "/terminal quantities", [560 440 700 600]);
    % rate transitions of the PLL outputs to p.sim.Ts
    for k = 1:2
        add_block("simulink/Signal Attributes/Rate Transition", cc + "/" + outs(k) + " to Tsim", "OutPortSampleTime", "Tsim", ...
            "Position", [900 yOut(k) - 5 930 yOut(k) + 19]);
    end
    % lines (inputs -> blocks; the measurement fans out by line)
    add_line(cc, "v_re/1", "PLL/1", "autorouting", "smart");  add_line(cc, "v_im/1", "PLL/2", "autorouting", "smart");
    add_line(cc, "ip/1", "current loop/1", "autorouting", "smart");  add_line(cc, "iq/1", "current loop/2", "autorouting", "smart");
    add_line(cc, "PLL/1", "current loop/3", "autorouting", "smart");
    for k = 3:6
        add_line(cc, ins(k) + "/1", "current loop/" + (k + 1), "autorouting", "smart");
        add_line(cc, ins(k) + "/1", "measurement filter/" + (k - 2), "autorouting", "smart");
    end
    add_line(cc, "current loop/1", "modulation/1", "autorouting", "smart");
    add_line(cc, "current loop/2", "modulation/2", "autorouting", "smart");
    for k = 1:3
        add_line(cc, "modulation/" + k, outs(5 + k) + "/1", "autorouting", "smart");
    end
    for k = 1:4
        add_line(cc, "measurement filter/" + k, "terminal quantities/" + k, "autorouting", "smart");
    end
    for k = 1:3
        add_line(cc, "terminal quantities/" + k, outs(2 + k) + "/1", "autorouting", "smart");
    end
    for k = 1:2
        add_line(cc, "PLL/" + k, outs(k) + " to Tsim/1", "autorouting", "smart");
        add_line(cc, outs(k) + " to Tsim/1", outs(k) + "/1");
    end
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
    % to the converter-control rate
    for x = ["ip", "iq"]
        add_block("simulink/Signal Attributes/Rate Transition", b + "/RT " + x, "OutPortSampleTime", T, ...
            "Position", [100 40*find(x == ["ip", "iq"]) 130 40*find(x == ["ip", "iq"]) + 24]);
        add_line(b, x + "/1", "RT " + x + "/1");
    end
    add_block("simulink/Math Operations/Trigonometric Function", b + "/cos", "Operator", "cos", "Position", [100 130 130 150]);
    add_block("simulink/Math Operations/Trigonometric Function", b + "/sin", "Operator", "sin", "Position", [100 170 130 190]);
    add_line(b, "th/1", "cos/1", "autorouting", "smart");  add_line(b, "th/1", "sin/1", "autorouting", "smart");
    % measurements into the PLL frame
    rotateBlock(b + "/v to PLL frame", [200 200 280 280], false);
    rotateBlock(b + "/i to PLL frame", [200 300 280 380], false);
    for x = ["v", "i"]
        r = x + " to PLL frame";
        add_line(b, x + "_re/1", r + "/1", "autorouting", "smart");  add_line(b, x + "_im/1", r + "/2", "autorouting", "smart");
        add_line(b, "cos/1", r + "/3", "autorouting", "smart");  add_line(b, "sin/1", r + "/4", "autorouting", "smart");
    end
    % reference i* = (ip - j iq) + j Cf v, limited
    refBlock(b + "/reference", [360 30 460 150]);
    add_line(b, "RT ip/1", "reference/1", "autorouting", "smart");  add_line(b, "RT iq/1", "reference/2", "autorouting", "smart");
    add_line(b, "v to PLL frame/1", "reference/3", "autorouting", "smart");  add_line(b, "v to PLL frame/2", "reference/4", "autorouting", "smart");
    % converter voltage: PI loop (EMT) or quasi-static model
    voltageBlock(b + "/converter voltage", [540 30 660 290], T);
    add_line(b, "reference/1", "converter voltage/1", "autorouting", "smart");  add_line(b, "reference/2", "converter voltage/2", "autorouting", "smart");
    for k = 1:2
        add_line(b, "v to PLL frame/" + k, "converter voltage/" + (2 + k), "autorouting", "smart");
        add_line(b, "i to PLL frame/" + k, "converter voltage/" + (4 + k), "autorouting", "smart");
    end
    % back to the network frame
    rotateBlock(b + "/to network frame", [720 30 800 110], true);
    add_line(b, "converter voltage/1", "to network frame/1", "autorouting", "smart");
    add_line(b, "converter voltage/2", "to network frame/2", "autorouting", "smart");
    add_line(b, "cos/1", "to network frame/3", "autorouting", "smart");  add_line(b, "sin/1", "to network frame/4", "autorouting", "smart");
    add_line(b, "to network frame/1", "vc_re/1", "autorouting", "smart");  add_line(b, "to network frame/2", "vc_im/1", "autorouting", "smart");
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
    newBlock(b, pos, ["id*", "iq*", "vd", "vq", "id", "iq"], ["vcd", "vcq"]);
    pi_ = b + "/PI loop";  st = b + "/quasi-static";
    newBlock(pi_, [160 30 280 170], ["id*", "iq*", "vd", "vq", "id", "iq"], ["vcd", "vcq"]);
    newBlock(st, [160 220 280 360], ["id*", "iq*", "vd", "vq"], ["vcd", "vcq"]);
    for k = 1:6
        add_line(b, b2n(b, k) + "/1", "PI loop/" + k, "autorouting", "smart");
        if k <= 4, add_line(b, b2n(b, k) + "/1", "quasi-static/" + k, "autorouting", "smart"); end
    end
    % PI loop: errors, PI per axis, decoupling and feed-forward
    add_block("simulink/Math Operations/Sum", pi_ + "/ed", "Inputs", "|+-", "IconShape", "round", "Position", [120 30 140 50]);
    add_block("simulink/Math Operations/Sum", pi_ + "/eq", "Inputs", "|+-", "IconShape", "round", "Position", [120 110 140 130]);
    add_line(pi_, "id*/1", "ed/1", "autorouting", "smart");  add_line(pi_, "id/1", "ed/2", "autorouting", "smart");
    add_line(pi_, "iq*/1", "eq/1", "autorouting", "smart");  add_line(pi_, "iq/1", "eq/2", "autorouting", "smart");
    for ax = ["d", "q"]
        y = 25 + 80*(ax == "q");
        add_block("simulink/Discrete/Discrete PID Controller", pi_ + "/PI " + ax, "Position", [190 y 260 y + 30], ...
            "Controller", "PI", "P", "ap.conv.kp", "I", "ap.conv.ki", "SampleTime", T, "IntegratorMethod", "Forward Euler", ...
            "LimitOutput", "on", "UpperSaturationLimit", "ap.conv.VdcNet", "LowerSaturationLimit", "-ap.conv.VdcNet", ...
            "AntiWindupMode", "clamping");
        add_line(pi_, "e" + ax + "/1", "PI " + ax + "/1");
    end
    add_block("simulink/Math Operations/Gain", pi_ + "/L1 iq", "Gain", "ap.conv.L1", "Position", [190 180 240 200]);
    add_block("simulink/Math Operations/Gain", pi_ + "/L1 id", "Gain", "ap.conv.L1", "Position", [190 220 240 240]);
    add_line(pi_, "iq/1", "L1 iq/1", "autorouting", "smart");  add_line(pi_, "id/1", "L1 id/1", "autorouting", "smart");
    add_block("simulink/Math Operations/Sum", pi_ + "/vcd sum", "Inputs", "+-+", "IconShape", "rectangular", "Position", [320 25 340 75]);
    add_block("simulink/Math Operations/Sum", pi_ + "/vcq sum", "Inputs", "+++", "IconShape", "rectangular", "Position", [320 105 340 155]);
    add_line(pi_, "PI d/1", "vcd sum/1", "autorouting", "smart");  add_line(pi_, "L1 iq/1", "vcd sum/2", "autorouting", "smart");
    add_line(pi_, "vd/1", "vcd sum/3", "autorouting", "smart");
    add_line(pi_, "PI q/1", "vcq sum/1", "autorouting", "smart");  add_line(pi_, "L1 id/1", "vcq sum/2", "autorouting", "smart");
    add_line(pi_, "vq/1", "vcq sum/3", "autorouting", "smart");
    add_line(pi_, "vcd sum/1", "vcd/1", "autorouting", "smart");  add_line(pi_, "vcq sum/1", "vcq/1", "autorouting", "smart");
    set_param(pi_, "Description", "PI per axis on the current error (kp, ki, clamping) with decoupling j L1 i and " + ...
        "feed-forward of the filter voltage.");
    % quasi-static: vcd = vd + R1 id* - L1 iq*, vcq = vq + R1 iq* + L1 id*
    g = ["R1 id*", "ap.conv.R1", "id*"; "L1 iq*", "ap.conv.L1", "iq*"; "R1 iq*", "ap.conv.R1", "iq*"; "L1 id*", "ap.conv.L1", "id*"];
    for k = 1:4
        add_block("simulink/Math Operations/Gain", st + "/" + g(k, 1), "Gain", g(k, 2), "Position", [120 20+40*(k-1) 170 40+40*(k-1)]);
        add_line(st, g(k, 3) + "/1", g(k, 1) + "/1", "autorouting", "smart");
    end
    add_block("simulink/Math Operations/Sum", st + "/vcd sum", "Inputs", "++-", "IconShape", "rectangular", "Position", [240 20 260 70]);
    add_block("simulink/Math Operations/Sum", st + "/vcq sum", "Inputs", "+++", "IconShape", "rectangular", "Position", [240 100 260 150]);
    add_line(st, "vd/1", "vcd sum/1", "autorouting", "smart");  add_line(st, "R1 id*/1", "vcd sum/2", "autorouting", "smart");
    add_line(st, "L1 iq*/1", "vcd sum/3", "autorouting", "smart");
    add_line(st, "vq/1", "vcq sum/1", "autorouting", "smart");  add_line(st, "R1 iq*/1", "vcq sum/2", "autorouting", "smart");
    add_line(st, "L1 id*/1", "vcq sum/3", "autorouting", "smart");
    add_line(st, "vcd sum/1", "vcd/1", "autorouting", "smart");  add_line(st, "vcq sum/1", "vcq/1", "autorouting", "smart");
    set_param(st, "Description", "Quasi-static model of the filter inductor: vc = v + (R1 + j L1) i*, so i = i* " + ...
        "(phasor and nodal network).");
    % choice and voltage limit
    add_block("simulink/Sources/Constant", b + "/dynamic", "Value", "ap.conv.dynamic", "Position", [320 160 370 180]);
    for k = 1:2
        ax = ["d", "q"];
        sw = "vc" + ax(k) + "?";
        add_block("simulink/Signal Routing/Switch", b + "/" + sw, "Criteria", "u2 > Threshold", "Threshold", "0.5", ...
            "Position", [420 40+90*(k-1) 450 100+90*(k-1)]);
        add_line(b, "PI loop/" + k, sw + "/1", "autorouting", "smart");
        add_line(b, "dynamic/1", sw + "/2", "autorouting", "smart");
        add_line(b, "quasi-static/" + k, sw + "/3", "autorouting", "smart");
    end
    limitBlock(b + "/voltage limit", [500 60 600 180], "ap.conv.VdcNet");
    add_line(b, "vcd?/1", "voltage limit/1", "autorouting", "smart");  add_line(b, "vcq?/1", "voltage limit/2", "autorouting", "smart");
    add_line(b, "voltage limit/1", "vcd/1", "autorouting", "smart");  add_line(b, "voltage limit/2", "vcq/1", "autorouting", "smart");
    set_param(b, "Description", "Converter voltage in the PLL frame: the PI loop (ap.conv.dynamic = 1, EMT) or the " + ...
        "quasi-static model (phasor and nodal network), limited to |vc| <= VdcNet.");
end

function n = b2n(b, k)
    % name of input port k of subsystem b
    p = find_system(b, "SearchDepth", 1, "BlockType", "Inport", "Port", num2str(k));
    n = string(get_param(p{1}, "Name"));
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
    % |v|, P + j Q = v conj(i - j Cf lcl v)
    newBlock(b, pos, ["v_re", "v_im", "i_re", "i_im"], ["V_term", "P", "Q"]);
    add_block("simulink/Math Operations/Math Function", b + "/|v|", "Operator", "hypot", "Position", [120 20 160 50]);
    add_line(b, "v_re/1", "|v|/1", "autorouting", "smart");  add_line(b, "v_im/1", "|v|/2", "autorouting", "smart");
    add_line(b, "|v|/1", "V_term/1", "autorouting", "smart");
    % grid current: i2 = i - j Cf v (the filter capacitor, Simscape only)
    add_block("simulink/Math Operations/Gain", b + "/Cf v_im", "Gain", "ap.conv.Cf*ap.conv.lcl", "Position", [120 80 170 100]);
    add_block("simulink/Math Operations/Gain", b + "/Cf v_re", "Gain", "ap.conv.Cf*ap.conv.lcl", "Position", [120 120 170 140]);
    add_line(b, "v_im/1", "Cf v_im/1", "autorouting", "smart");  add_line(b, "v_re/1", "Cf v_re/1", "autorouting", "smart");
    add_block("simulink/Math Operations/Sum", b + "/i2_re", "Inputs", "|++", "IconShape", "round", "Position", [210 160 230 180]);
    add_block("simulink/Math Operations/Sum", b + "/i2_im", "Inputs", "|+-", "IconShape", "round", "Position", [210 200 230 220]);
    add_line(b, "i_re/1", "i2_re/1", "autorouting", "smart");  add_line(b, "Cf v_im/1", "i2_re/2", "autorouting", "smart");
    add_line(b, "i_im/1", "i2_im/1", "autorouting", "smart");  add_line(b, "Cf v_re/1", "i2_im/2", "autorouting", "smart");
    % P = v_re i2_re + v_im i2_im, Q = v_im i2_re - v_re i2_im
    pr = ["v_re i2_re", "v_re", "i2_re"; "v_im i2_im", "v_im", "i2_im"; "v_im i2_re", "v_im", "i2_re"; "v_re i2_im", "v_re", "i2_im"];
    for k = 1:4
        add_block("simulink/Math Operations/Product", b + "/" + pr(k, 1), "Position", [280 60+40*(k-1) 310 85+40*(k-1)]);
        add_line(b, pr(k, 2) + "/1", pr(k, 1) + "/1", "autorouting", "smart");
        add_line(b, pr(k, 3) + "/1", pr(k, 1) + "/2", "autorouting", "smart");
    end
    add_block("simulink/Math Operations/Sum", b + "/P sum", "Inputs", "|++", "IconShape", "round", "Position", [360 70 380 90]);
    add_block("simulink/Math Operations/Sum", b + "/Q sum", "Inputs", "|+-", "IconShape", "round", "Position", [360 150 380 170]);
    add_line(b, "v_re i2_re/1", "P sum/1", "autorouting", "smart");  add_line(b, "v_im i2_im/1", "P sum/2", "autorouting", "smart");
    add_line(b, "v_im i2_re/1", "Q sum/1", "autorouting", "smart");  add_line(b, "v_re i2_im/1", "Q sum/2", "autorouting", "smart");
    add_line(b, "P sum/1", "P/1", "autorouting", "smart");  add_line(b, "Q sum/1", "Q/1", "autorouting", "smart");
    set_param(b, "Description", "Terminal quantities for the asset controller: V_term = |v|, grid current i - j Cf v " + ...
        "(the filter capacitor of the Simscape network), P + j Q = v conj(grid current) [asset pu].");
end

%% ------------------------------------------------------------ helpers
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
