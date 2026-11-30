function converterControl(cc)
%CONVERTERCONTROL  Contents of an asset's "Converter control" subsystem.
%   converterControl(cc) fills the (emptied) subsystem cc. The converter
%   control of a grid-following converter, between the asset controller
%   (current commands ip, iq) and the network's converter model:
%   - PLL: the PLL model (argument ap.pll) on the terminal voltage phasor;
%     th_pll is the angle of the PLL frame in the network frame (rad);
%   - current loop at the converter-control rate HPP_Tconv (the network
%     step in EMT, p.sim.Ts otherwise; global, variantVars): the measured
%     converter current i1 and filter voltage vn (network frame, asset pu)
%     rotated into the PLL frame; reference i1* = (ip - j iq) + j Cf vn
%     (grid current + filter capacitor current), limited to |i1*| <= Imax
%     keeping its angle; PI per axis (kp, ki, clamping) with decoupling
%     j L1 i1 and feed-forward of vn (EMT, ap.conv.dynamic = 1), or the
%     quasi-static model v = vn + (R1 + j L1) i1* (phasor and nodal
%     network: there the filter currents follow the voltages
%     algebraically and a PI loop on them is unstable at any step);
%     |v| <= VdcNet;
%   - modulation: the converter voltage back in the network frame,
%     m_abc = Inverse Park(v / VdcNet, w0 t) (EMT: the VSC's modulation
%     waves), m_mag = |v| / VdcNet and m_ang = angle(v) (phasor mode).
%   Parameters: ap.conv (converterParameters, converterGains), ap.pll.
%   Ports: in 1 V_re 2 V_im (terminal voltage phasor, pu, p.sim.Ts) 3 ip
%   4 iq (asset pu, PLL frame) 5 i1_re 6 i1_im (asset pu) 7 vn_re 8 vn_im
%   (pu); out 1 th_pll 2 f_pll 3 m_abc 4 m_mag 5 m_ang.
    cc = string(cc);
    for b = string(find_system(cc, "SearchDepth", 1, "Type", "block"))'
        if b ~= cc, delete_block(b); end
    end
    L = find_system(cc, "SearchDepth", 1, "FindAll", "on", "Type", "line");
    if ~isempty(L), delete_line(L); end
    T = "HPP_Tconv";
    ins = ["V_re", "V_im", "ip", "iq", "i1_re", "i1_im", "vn_re", "vn_im"];
    yIn = [40 80 180 220 300 340 420 460];
    yOut = [40 80 420 470 520];
    for k = 1:8
        add_block("simulink/Sources/In1", cc + "/" + ins(k), "Port", num2str(k), "Position", [30 yIn(k) 60 yIn(k) + 14]);
    end
    outs = ["th_pll", "f_pll", "m_abc", "m_mag", "m_ang"];
    yOut = [40 80 420 470 520];
    for k = 1:5
        add_block("simulink/Sinks/Out1", cc + "/" + outs(k), "Port", num2str(k), "Position", [1900 yOut(k) 1930 yOut(k) + 14]);
    end
    % PLL: custom or built-in (pllSelect, ap.conv.pllImpl)
    pllSelect(cc + "/PLL", [110 30 230 130], T);
    add_line(cc, "V_re/1", "PLL/1");  add_line(cc, "V_im/1", "PLL/2");
    add_line(cc, "vn_re/1", "PLL/3", "autorouting", "smart");  add_line(cc, "vn_im/1", "PLL/4", "autorouting", "smart");
    for k = 1:2
        o = ["th_pll", "f_pll"];
        add_block("simulink/Signal Attributes/Rate Transition", cc + "/" + o(k) + " to Tsim", "OutPortSampleTime", "Tsim", ...
            "Position", [1820 yOut(k) - 5 1850 yOut(k) + 19]);
        add_line(cc, "PLL/" + k, o(k) + " to Tsim/1", "autorouting", "smart");
        add_line(cc, o(k) + " to Tsim/1", o(k) + "/1");
    end
    % to the converter-control rate
    rt = ["th", "ip", "iq"];  rtSrc = ["PLL/1", "ip/1", "iq/1"];  yRt = [140 180 220];   % (the PLL's own rate to HPP_Tconv)
    for k = 1:3
        add_block("simulink/Signal Attributes/Rate Transition", cc + "/RT " + rt(k), "OutPortSampleTime", T, ...
            "Position", [290 yRt(k) 320 yRt(k) + 24]);
        add_line(cc, rtSrc(k), "RT " + rt(k) + "/1", "autorouting", "smart");
    end
    add_block("simulink/Math Operations/Trigonometric Function", cc + "/cos", "Operator", "cos", "Position", [360 120 390 140]);
    add_block("simulink/Math Operations/Trigonometric Function", cc + "/sin", "Operator", "sin", "Position", [360 150 390 170]);
    add_line(cc, "RT th/1", "cos/1", "autorouting", "smart");  add_line(cc, "RT th/1", "sin/1", "autorouting", "smart");
    % measurements into the PLL frame: d = re c + im s, q = im c - re s
    rotateBlock(cc + "/i1 to PLL frame", [430 290 530 370], false);
    rotateBlock(cc + "/vn to PLL frame", [430 410 530 490], false);
    for x = ["i1", "vn"]
        b = x + " to PLL frame";
        add_line(cc, x + "_re/1", b + "/1", "autorouting", "smart");  add_line(cc, x + "_im/1", b + "/2", "autorouting", "smart");
        add_line(cc, "cos/1", b + "/3", "autorouting", "smart");  add_line(cc, "sin/1", b + "/4", "autorouting", "smart");
    end
    % current reference: i1* = (ip - j iq) + j Cf vn
    nb(cc, "simulink/Math Operations/Gain", "Cf vq", [600 170 650 190], "Gain", "ap.conv.Cf");
    nb(cc, "simulink/Math Operations/Gain", "Cf vd", [600 210 650 230], "Gain", "ap.conv.Cf");
    nb(cc, "simulink/Math Operations/Sum", "i1d*", [690 170 710 190], "Inputs", "+-", "IconShape", "round");
    nb(cc, "simulink/Math Operations/Sum", "i1q*", [690 210 710 230], "Inputs", "-+", "IconShape", "round");
    add_line(cc, "vn to PLL frame/2", "Cf vq/1", "autorouting", "smart");  add_line(cc, "vn to PLL frame/1", "Cf vd/1", "autorouting", "smart");
    add_line(cc, "RT ip/1", "i1d*/1", "autorouting", "smart");  add_line(cc, "Cf vq/1", "i1d*/2", "autorouting", "smart");
    add_line(cc, "RT iq/1", "i1q*/1", "autorouting", "smart");  add_line(cc, "Cf vd/1", "i1q*/2", "autorouting", "smart");
    % current limit |i1*| <= Imax, angle kept
    limitBlock(cc + "/current limit", [760 160 860 240], "ap.conv.Imax");
    add_line(cc, "i1d*/1", "current limit/1", "autorouting", "smart");  add_line(cc, "i1q*/1", "current limit/2", "autorouting", "smart");
    % PI per axis on the error, decoupling and feed-forward
    nb(cc, "simulink/Math Operations/Sum", "ed", [920 170 940 190], "Inputs", "+-", "IconShape", "round");
    nb(cc, "simulink/Math Operations/Sum", "eq", [920 210 940 230], "Inputs", "+-", "IconShape", "round");
    add_line(cc, "current limit/1", "ed/1", "autorouting", "smart");  add_line(cc, "i1 to PLL frame/1", "ed/2", "autorouting", "smart");
    add_line(cc, "current limit/2", "eq/1", "autorouting", "smart");  add_line(cc, "i1 to PLL frame/2", "eq/2", "autorouting", "smart");
    for ax = ["d", "q"]
        y = 160 + 40*(ax == "q");
        nb(cc, "simulink/Discrete/Discrete PID Controller", "PI " + ax, [980 y 1060 y + 30], ...
            "Controller", "PI", "P", "ap.conv.kp", "I", "ap.conv.ki", "SampleTime", T, "IntegratorMethod", "Forward Euler", ...
            "LimitOutput", "on", "UpperSaturationLimit", "ap.conv.VdcNet", "LowerSaturationLimit", "-ap.conv.VdcNet", ...
            "AntiWindupMode", "clamping");
        add_line(cc, "e" + ax + "/1", "PI " + ax + "/1", "autorouting", "smart");
    end
    nb(cc, "simulink/Math Operations/Gain", "L1 i1q", [1000 270 1050 290], "Gain", "ap.conv.L1");
    nb(cc, "simulink/Math Operations/Gain", "L1 i1d", [1000 310 1050 330], "Gain", "ap.conv.L1");
    add_line(cc, "i1 to PLL frame/2", "L1 i1q/1", "autorouting", "smart");  add_line(cc, "i1 to PLL frame/1", "L1 i1d/1", "autorouting", "smart");
    nb(cc, "simulink/Math Operations/Sum", "vd", [1110 165 1130 195], "Inputs", "+-+", "IconShape", "rectangular");
    nb(cc, "simulink/Math Operations/Sum", "vq", [1110 205 1130 235], "Inputs", "+++", "IconShape", "rectangular");
    add_line(cc, "PI d/1", "vd/1", "autorouting", "smart");  add_line(cc, "L1 i1q/1", "vd/2", "autorouting", "smart");
    add_line(cc, "vn to PLL frame/1", "vd/3", "autorouting", "smart");
    add_line(cc, "PI q/1", "vq/1", "autorouting", "smart");  add_line(cc, "L1 i1d/1", "vq/2", "autorouting", "smart");
    add_line(cc, "vn to PLL frame/2", "vq/3", "autorouting", "smart");
    % quasi-static model (phasor and nodal network: the filter currents
    % follow the voltages algebraically there, a PI loop on them would be
    % unstable): v = vn + (R1 + j L1) i1*, so that i1 = i1*
    nb(cc, "simulink/Math Operations/Gain", "R1 i1d*", [1000 380 1050 400], "Gain", "ap.conv.R1");
    nb(cc, "simulink/Math Operations/Gain", "L1 i1q*", [1000 410 1050 430], "Gain", "ap.conv.L1");
    nb(cc, "simulink/Math Operations/Gain", "R1 i1q*", [1000 450 1050 470], "Gain", "ap.conv.R1");
    nb(cc, "simulink/Math Operations/Gain", "L1 i1d*", [1000 480 1050 500], "Gain", "ap.conv.L1");
    add_line(cc, "current limit/1", "R1 i1d*/1", "autorouting", "smart");  add_line(cc, "current limit/2", "L1 i1q*/1", "autorouting", "smart");
    add_line(cc, "current limit/2", "R1 i1q*/1", "autorouting", "smart");  add_line(cc, "current limit/1", "L1 i1d*/1", "autorouting", "smart");
    nb(cc, "simulink/Math Operations/Sum", "vd static", [1110 380 1130 410], "Inputs", "++-", "IconShape", "rectangular");
    nb(cc, "simulink/Math Operations/Sum", "vq static", [1110 450 1130 480], "Inputs", "+++", "IconShape", "rectangular");
    add_line(cc, "vn to PLL frame/1", "vd static/1", "autorouting", "smart");  add_line(cc, "R1 i1d*/1", "vd static/2", "autorouting", "smart");
    add_line(cc, "L1 i1q*/1", "vd static/3", "autorouting", "smart");
    add_line(cc, "vn to PLL frame/2", "vq static/1", "autorouting", "smart");  add_line(cc, "R1 i1q*/1", "vq static/2", "autorouting", "smart");
    add_line(cc, "L1 i1d*/1", "vq static/3", "autorouting", "smart");
    % EMT (ap.conv.dynamic = 1): the PI loop; otherwise the static model
    nb(cc, "simulink/Sources/Constant", "dynamic", [1080 300 1130 320], "Value", "ap.conv.dynamic");
    for ax = ["d", "q"]
        y = 160 + 40*(ax == "q");
        nb(cc, "simulink/Signal Routing/Switch", "v" + ax + "?", [1150 y-5 1170 y+35], "Criteria", "u2 > Threshold", "Threshold", "0.5");
        add_line(cc, "v" + ax + "/1", "v" + ax + "?/1", "autorouting", "smart");
        add_line(cc, "dynamic/1", "v" + ax + "?/2", "autorouting", "smart");
        add_line(cc, "v" + ax + " static/1", "v" + ax + "?/3", "autorouting", "smart");
    end
    % |v| <= VdcNet, then back to the network frame: re = d c - q s, im = d s + q c
    limitBlock(cc + "/voltage limit", [1200 160 1300 240], "ap.conv.VdcNet");
    add_line(cc, "vd?/1", "voltage limit/1", "autorouting", "smart");  add_line(cc, "vq?/1", "voltage limit/2", "autorouting", "smart");
    rotateBlock(cc + "/v to network frame", [1330 160 1430 240], true);
    add_line(cc, "voltage limit/1", "v to network frame/1", "autorouting", "smart");
    add_line(cc, "voltage limit/2", "v to network frame/2", "autorouting", "smart");
    add_line(cc, "cos/1", "v to network frame/3", "autorouting", "smart");  add_line(cc, "sin/1", "v to network frame/4", "autorouting", "smart");
    % modulation: m_abc = Inverse Park(v / VdcNet, w0 t); m_mag, m_ang
    nb(cc, "simulink/Math Operations/Gain", "re per Vdc", [1480 165 1530 185], "Gain", "1/ap.conv.VdcNet");
    nb(cc, "simulink/Math Operations/Gain", "im per Vdc", [1480 205 1530 225], "Gain", "1/ap.conv.VdcNet");
    add_line(cc, "v to network frame/1", "re per Vdc/1", "autorouting", "smart");  add_line(cc, "v to network frame/2", "im per Vdc/1", "autorouting", "smart");
    nb(cc, "simulink/Sources/Constant", "0", [1480 245 1510 265], "Value", "0");
    nb(cc, "simulink/Signal Routing/Mux", "dq0", [1570 160 1575 270], "Inputs", "3");
    add_line(cc, "re per Vdc/1", "dq0/1", "autorouting", "smart");  add_line(cc, "im per Vdc/1", "dq0/2", "autorouting", "smart");
    add_line(cc, "0/1", "dq0/3", "autorouting", "smart");
    nb(cc, "simulink/Sources/Digital Clock", "clock", [1480 320 1520 340], "SampleTime", T);
    nb(cc, "simulink/Math Operations/Gain", "w0 t", [1550 315 1600 345], "Gain", "ap.pll.w0");
    add_line(cc, "clock/1", "w0 t/1");
    nb(cc, "ee_sl_lib/Mathematical Transforms/Inverse Park Transform", "Inverse Park", [1660 380 1740 460]);
    add_line(cc, "dq0/1", "Inverse Park/1", "autorouting", "smart");  add_line(cc, "w0 t/1", "Inverse Park/2", "autorouting", "smart");
    add_line(cc, "Inverse Park/1", "m_abc/1", "autorouting", "smart");
    nb(cc, "simulink/Math Operations/Math Function", "|m|", [1660 470 1700 500], "Operator", "hypot");
    nb(cc, "simulink/Math Operations/Trigonometric Function", "angle", [1660 515 1700 545], "Operator", "atan2");
    add_line(cc, "re per Vdc/1", "|m|/1", "autorouting", "smart");  add_line(cc, "im per Vdc/1", "|m|/2", "autorouting", "smart");
    add_line(cc, "im per Vdc/1", "angle/1", "autorouting", "smart");  add_line(cc, "re per Vdc/1", "angle/2", "autorouting", "smart");
    add_line(cc, "|m|/1", "m_mag/1", "autorouting", "smart");  add_line(cc, "angle/1", "m_ang/1", "autorouting", "smart");
    set_param(cc, "BackgroundColor", "[0.92 0.96 1.0]", "Description", ...
        "Converter control of the asset: PLL, current loop at HPP_Tconv (PLL frame, PI per axis with decoupling " + ...
        "and feed-forward, current limit Imax, |v| <= VdcNet) and modulation for the network's converter model " + ...
        "(m_abc in EMT, m_mag / m_ang in phasor mode). See converterControl.m.");
end

function nb(sys, lib, name, pos, varargin)
    add_block(lib, sys + "/" + name, "Position", pos, varargin{:});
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
        add_block("simulink/Math Operations/Sum", b + "/out 1", "Inputs", "+-", "Position", [200 30 220 70]);   % x c - y s
        add_block("simulink/Math Operations/Sum", b + "/out 2", "Inputs", "++", "Position", [200 110 220 150]); % x s + y c
        add_line(b, "x c/1", "out 1/1");  add_line(b, "y s/1", "out 1/2");
        add_line(b, "x s/1", "out 2/1");  add_line(b, "y c/1", "out 2/2");
    else
        add_block("simulink/Math Operations/Sum", b + "/out 1", "Inputs", "++", "Position", [200 30 220 70]);   % x c + y s
        add_block("simulink/Math Operations/Sum", b + "/out 2", "Inputs", "+-", "Position", [200 110 220 150]); % y c - x s
        add_line(b, "x c/1", "out 1/1");  add_line(b, "y s/1", "out 1/2");
        add_line(b, "y c/1", "out 2/1");  add_line(b, "x s/1", "out 2/2");
    end
    add_block("simulink/Sinks/Out1", b + "/1", "Port", "1", "Position", [260 43 290 57]);
    add_block("simulink/Sinks/Out1", b + "/2", "Port", "2", "Position", [260 123 290 137]);
    add_line(b, "out 1/1", "1/1");  add_line(b, "out 2/1", "2/1");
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
end

function pllSelect(b, pos, T)
    % the asset PLL (subsystem): in 1 V_re 2 V_im (terminal voltage phasor,
    % p.sim.Ts) 3 vn_re 4 vn_im (filter voltage, network frame, HPP_Tconv);
    % out 1 th_pll (angle of the PLL frame in the network frame, rad)
    % 2 f_pll (pu), at HPP_Tconv. Chosen per run by ap.conv.pllImpl
    % (p.pll.assetImpl, tunable; a Variant Subsystem in a referenced model
    % only builds for Rapid Accelerator with the choice saved in it):
    %   1 custom: the PLL model (argument ap.pll) on V_re, V_im;
    %   2 built-in: Sinusoidal Measurement (PLL, Three-Phase) (HPP_pll_lib,
    %     buildPllLib) on vn back
    %     to abc (Inverse Park at w0 t), gains pllKp, pllKi from the asset
    %     model workspace (p.pll.asset of HPP_parameters, fixed per build:
    %     the block with model arguments as gains stops code generation,
    %     "argParamEntry"), no input
    %     filter; th_pll = its angle - w0 t (wrapped), f / f0. Always
    %     computed (in an Enabled Subsystem the asset's Rapid Accelerator
    %     build fails: "Computed interface information must match saved
    %     interface information"); ~1.7 s per simulated second at 10 us.
    add_block("built-in/Subsystem", b, "Position", pos);
    ins = ["V_re", "V_im", "vn_re", "vn_im"];  outs = ["th_pll", "f_pll"];
    for k = 1:4
        add_block("simulink/Sources/In1", b + "/" + ins(k), "Port", num2str(k), "Position", [20 40*k 50 40*k + 14]);
    end
    for k = 1:2
        add_block("simulink/Sinks/Out1", b + "/" + outs(k), "Port", num2str(k), "Position", [760 40 + 60*(k-1) 790 54 + 60*(k-1)]);
    end
    % custom
    add_block("simulink/Ports & Subsystems/Model", b + "/custom PLL", "ModelName", "PLL", "Position", [120 30 240 100]);
    Simulink.ModelReference.refresh(b + "/custom PLL");
    setArgLocal(b + "/custom PLL", "pll", "ap.pll");
    add_line(b, "V_re/1", "custom PLL/1");  add_line(b, "V_im/1", "custom PLL/2");
    for k = 1:2
        add_block("simulink/Signal Attributes/Rate Transition", b + "/custom " + outs(k), "OutPortSampleTime", T, ...
            "Position", [300 32 + 40*(k-1) 330 56 + 40*(k-1)]);
        add_line(b, "custom PLL/" + k, "custom " + outs(k) + "/1");
    end
    % built-in
    e = b + "/built-in PLL";
    add_block("built-in/Subsystem", e, "Position", [120 160 240 260]);
    add_block("simulink/Sources/In1", e + "/vn_re", "Port", "1", "Position", [20 120 50 134]);
    add_block("simulink/Sources/In1", e + "/vn_im", "Port", "2", "Position", [20 160 50 174]);
    add_block("simulink/Sources/Constant", e + "/0", "Value", "0", "Position", [80 200 110 220]);
    add_block("simulink/Signal Routing/Mux", e + "/dq0", "Inputs", "3", "Position", [150 110 155 210]);
    add_block("simulink/Sources/Digital Clock", e + "/clock", "SampleTime", T, "Position", [80 250 120 270]);
    add_block("simulink/Math Operations/Gain", e + "/w0 t", "Gain", "ap.pll.w0", "Position", [150 245 200 275]);
    add_block("ee_sl_lib/Mathematical Transforms/Inverse Park Transform", e + "/Inverse Park", "Position", [240 120 310 200]);
    % (the library block without its Variant Subsystems, buildPllLib: they
    % would stop the asset's Rapid Accelerator build)
    add_block("HPP_pll_lib/PLL", e + "/PLL", ...
        "F0", "50", "Ts", T, "Kp_LF", "pllKp", "Ki_LF", "pllKi", "Position", [350 120 450 200]);
    set_param(e + "/PLL", "LinkStatus", "none");       % a plain copy: a library link stalls the Rapid build
    add_line(e, "vn_re/1", "dq0/1", "autorouting", "smart");  add_line(e, "vn_im/1", "dq0/2", "autorouting", "smart");
    add_line(e, "0/1", "dq0/3", "autorouting", "smart");
    add_line(e, "clock/1", "w0 t/1");  add_line(e, "dq0/1", "Inverse Park/1");  add_line(e, "w0 t/1", "Inverse Park/2", "autorouting", "smart");
    add_line(e, "Inverse Park/1", "PLL/1");
    % th_pll = angle - w0 t, wrapped to (-pi, pi]: atan2(sin, cos)
    add_block("simulink/Math Operations/Sum", e + "/- w0 t", "Inputs", "|+-", "IconShape", "round", "Position", [490 125 510 145]);
    add_block("simulink/Math Operations/Trigonometric Function", e + "/sin", "Operator", "sin", "Position", [540 100 570 120]);
    add_block("simulink/Math Operations/Trigonometric Function", e + "/cos", "Operator", "cos", "Position", [540 140 570 160]);
    add_block("simulink/Math Operations/Trigonometric Function", e + "/wrap", "Operator", "atan2", "Position", [600 110 640 150]);
    add_block("simulink/Math Operations/Gain", e + "/Hz to pu", "Gain", "1/ap.pll.f0", "Position", [600 60 640 80]);
    add_block("simulink/Sinks/Out1", e + "/th_pll", "Port", "1", "Position", [680 123 710 137]);
    add_block("simulink/Sinks/Out1", e + "/f_pll", "Port", "2", "Position", [680 63 710 77]);
    add_block("simulink/Sinks/Terminator", e + "/magnitude unused", "Position", [490 180 505 195]);
    add_line(e, "PLL/2", "- w0 t/1", "autorouting", "smart");  add_line(e, "w0 t/1", "- w0 t/2", "autorouting", "smart");
    add_line(e, "- w0 t/1", "sin/1", "autorouting", "smart");  add_line(e, "- w0 t/1", "cos/1", "autorouting", "smart");
    add_line(e, "sin/1", "wrap/1");  add_line(e, "cos/1", "wrap/2");  add_line(e, "wrap/1", "th_pll/1");
    add_line(e, "PLL/1", "Hz to pu/1", "autorouting", "smart");  add_line(e, "Hz to pu/1", "f_pll/1");
    add_line(e, "PLL/3", "magnitude unused/1", "autorouting", "smart");
    add_line(b, "vn_re/1", "built-in PLL/1", "autorouting", "smart");  add_line(b, "vn_im/1", "built-in PLL/2", "autorouting", "smart");
    % the choice: a switch on ap.conv.pllImpl
    add_block("simulink/Sources/Constant", b + "/impl", "Value", "ap.conv.pllImpl", "SampleTime", T, "Position", [20 300 70 320]);
    for k = 1:2
        sw = outs(k) + "?";
        add_block("simulink/Signal Routing/Switch", b + "/" + sw, "Criteria", "u2 > Threshold", "Threshold", "1.5", ...
            "Position", [600 30 + 60*(k-1) 630 80 + 60*(k-1)]);
        add_line(b, "built-in PLL/" + k, sw + "/1", "autorouting", "smart");
        add_line(b, "impl/1", sw + "/2", "autorouting", "smart");
        add_line(b, "custom " + outs(k) + "/1", sw + "/3", "autorouting", "smart");
        add_line(b, sw + "/1", outs(k) + "/1");
    end
    set_param(b, "Description", "Asset PLL, chosen per run by ap.conv.pllImpl (p.pll.assetImpl): custom (1, the " + ...
        "PLL model on the terminal voltage phasor) or built-in (2, Sinusoidal Measurement (PLL, Three-Phase) on the " + ...
        "filter voltage).");
end

function setArgLocal(blk, name, value)
    ip = get_param(blk, "InstanceParameters");
    k = strcmp({ip.Name}, name);
    ip(k).Value = char(value);
    set_param(blk, "InstanceParameters", ip);
end
