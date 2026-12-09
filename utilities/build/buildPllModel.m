function buildPllModel(folder)
    % The PLL models, argument pll (pllParameters, deriveParameters):
    %   models/ctrl/PLL.slx at the simulation step (Ts of its workspace,
    %     p.sim.Ts): the frequency meters (FreqMeter, argument p.pll.<meter>);
    %   models/ctrl/PLL_asset.slx at the converter-control rate HPP_Tconv:
    %     the asset's converter control (converterControl, argument ap.pll,
    %     whose Ts is that rate).
    % In V_re, V_im; out th (the angle of the PLL frame; pll.on = 0: the
    % angle of V), f [pu]. The PLL is a choice of a variant (Variant Source
    % blocks on the outputs, the global variable HPP_pll = p.pll.type,
    % activation at update diagram), kept for later PLL types; one choice:
    %   SRF-PLL (HPP_pll == 1): the minimal synchronous-reference-frame PLL
    % Built by buildHPP (if missing or this builder changed).
    for mdl = ["PLL", "PLL_asset"]
        pllModelHeader(mdl, "pll", "pll.asset", "PLL, chosen per run (HPP_pll): SRF-PLL (1). " + ...
            "Argument pll: see params/pllParameters.m.");
        if mdl == "PLL_asset"
            set_param(mdl, "FixedStep", "HPP_Tconv", "Description", "PLL of the asset's converter control at the " + ...
                "converter-control rate HPP_Tconv (pll.Ts must be that rate), chosen per run (HPP_pll): SRF-PLL (1). " + ...
                "Argument pll: see params/pllParameters.m.");
        end
        add_block("simulink/Sources/In1", mdl + "/V_re", "Port", "1", "Position", [30 83 60 97]);
        add_block("simulink/Sources/In1", mdl + "/V_im", "Port", "2", "Position", [30 123 60 137]);
        add_block("built-in/Subsystem", mdl + "/SRF-PLL");
        pllSimple(mdl + "/SRF-PLL", "pll");
        set_param(mdl + "/SRF-PLL", "Position", [160 70 300 150], "Description", "the minimal SRF-PLL (HPP_pll = 1)");
        for o = ["th", "f"]
            v = mdl + "/" + o + " variant";
            add_block("simulink/Signal Routing/Variant Source", v);
            set_param(v, "VariantControls", {'HPP_pll == 1'}, "VariantActivationTime", "update diagram");
        end
        set_param(mdl + "/th variant", "Position", [380 70 400 110]);
        set_param(mdl + "/f variant", "Position", [380 120 400 160]);
        add_block("simulink/Sinks/Out1", mdl + "/th", "Port", "1", "Position", [450 83 480 97]);
        add_block("simulink/Sinks/Out1", mdl + "/f", "Port", "2", "Position", [450 133 480 147]);
        ln(mdl, "V_re/1", "SRF-PLL/1");  ln(mdl, "V_im/1", "SRF-PLL/2");
        ln(mdl, "SRF-PLL/1", "th variant/1");  ln(mdl, "SRF-PLL/2", "f variant/1");
        ln(mdl, "th variant/1", "th/1", "th");  ln(mdl, "f variant/1", "f/1", "f");
        save_system(mdl, fullfile(folder, mdl + ".slx"));
        close_system(mdl);
        registerInProject(fullfile(folder, mdl + ".slx"));
    end
end

%% ---------------------------------------------------------------- PLL
function pllSimple(s, P)
    % SRF-PLL (the choice of the PLL variant), the minimal
    % loop: vdq = V e^(-j th[k-1]), e = vq / max(|vdq|, 1e-3), dw = kp e +
    % xi (no limits), th = th[k-1] + Ts dw (not wrapped; start: the angle
    % of V), f = 1 + dw / w0; no prefilter, no dip hold. th_inj: the PLL
    % angle (on = 0: along V). In V_re, V_im; out th, f.
    % Start-up logic (orange, markStartup; 2026-12-09): until pll.tMeasHold
    % the PLL is held on the measured angle (th = angle(V), e = 0, so f =
    % 1): the measured voltage is 0 at the first sample, and a PLL started
    % at angle 0 swung by up to 0.26 Hz while it locked on.
    add_block("simulink/Sources/In1", s + "/V_re", "Port", "1");  portAt(s, "V_re", [20 45]);
    add_block("simulink/Sources/In1", s + "/V_im", "Port", "2");  portAt(s, "V_im", [20 75]);
    add_block("simulink/Sinks/Out1", s + "/th", "Port", "1");
    add_block("simulink/Sinks/Out1", s + "/f", "Port", "2");
    % layout as the textbook loop: dq transform -> PI -> integrator on one
    % row, theta[k-1] fed back below from the integrator to the transform;
    % frequency above, the start value (angle of V) below
    pb(s, "ri2c", "V", [80 60], "Input", "Real and imag");
    pllDq(box(s, "dq transform", ["V", "th_prev"], "e", [160 40 280 100], ...
        "vdq = V e^(-j th[k-1]); e = vq / max(|vdq|, 1e-3): the PI drives vq to zero"));
    pllPiPlain(box(s, "PI", "e", "dw", [340 55 440 85], "dw = kp e + xi, xi = xi[k-1] + ki Ts e (no limits)"), P);
    pllIntegrator(box(s, "integrator", ["dw", "th0", "run"], ["th", "th_prev"], [500 40 620 100], ...
        "th = th[k-1] + Ts dw (not wrapped); th[k-1] starts at the angle of V; th = angle(V) until run"), P);
    pllStartup(box(s, "start-up flag", string.empty, "run", [180 220 280 250], ""), P);
    markStartup(s + "/start-up flag", "run = 0 until pll.tMeasHold (counted in steps of pll.Ts), then 1.");
    pk(s, "0", "0", [250 130]);
    pb(s, "switch", "start-up: e = 0", [300 70], "Criteria", "u2 > Threshold", "Threshold", "0.5");
    markStartup(s + "/start-up: e = 0", "the PI gets e = 0 until pll.tMeasHold (no frequency while the PLL is held on angle(V)).");
    startupNote(s, [160 280], "Until pll.tMeasHold the PLL is held on the measured angle (f = 1).");
    pllInjection(box(s, "PLL on or ideal", ["th", "V"], "th_inj", [700 40 800 100], ...
        "the angle the converter injects along: the PLL angle; on = 0 (ideal): the angle of V"), P);
    portAt(s, "th", [860 55]);
    pb(s, "c2ma", "angle(V)", [400 160], "Output", "Angle");
    pk(s, "w0", P + ".w0", [480 -20]);
    pb(s, "div", "dw ÷ w0", [560 -30]);
    pb(s, "bias", "1 +", [640 -30], "Bias", "1");
    portAt(s, "f", [860 -30]);
    ln(s, "V_re/1", "V/1");  ln(s, "V_im/1", "V/2");
    ln(s, "V/1", "dq transform/1", "V");  ln(s, "dq transform/1", "start-up: e = 0/1", "e");
    ln(s, "start-up flag/1", "start-up: e = 0/2");  ln(s, "0/1", "start-up: e = 0/3");
    ln(s, "start-up: e = 0/1", "PI/1");  ln(s, "start-up flag/1", "integrator/3", "run");
    ln(s, "PI/1", "integrator/1", "dw");  ln(s, "integrator/1", "PLL on or ideal/1", "th");
    ln(s, "V/1", "PLL on or ideal/2");  ln(s, "PLL on or ideal/1", "th/1", "th");
    ln(s, "integrator/2", "dq transform/2", "th[k-1]");          % the feedback
    ln(s, "V/1", "angle(V)/1");  ln(s, "angle(V)/1", "integrator/2", "angle(V)");
    ln(s, "PI/1", "dw ÷ w0/1");  ln(s, "w0/1", "dw ÷ w0/2");  ln(s, "dw ÷ w0/1", "1 +/1");  ln(s, "1 +/1", "f/1", "f");
end

function pllDq(s)
    % vdq = V e^(-j th[k-1]); e = vq / max(|vdq|, 1e-3) (the guard only
    % against division by zero)
    portAt(s, "V", [20 60]);  portAt(s, "th_prev", [20 160]);  portAt(s, "e", [520 80]);
    pb(s, "ma2c", "e^(j th)", [90 160], "Input", "Angle", "ConstantPart", "1");
    pb(s, "math", "conj", [170 160], "Operator", "conj");
    pb(s, "prod", "rotate", [250 70]);
    pb(s, "c2ri", "vq", [330 70], "Output", "Imag");
    pb(s, "abs", "|vdq|", [300 140]);
    pk(s, "1e-3", "1e-3", [300 190]);
    pb(s, "minmax", "max", [370 150], "Function", "max", "Inputs", "2");
    pb(s, "div", "vq ÷ |vdq|", [430 80]);
    ln(s, "th_prev/1", "e^(j th)/1");  ln(s, "e^(j th)/1", "conj/1");
    ln(s, "V/1", "rotate/1");  ln(s, "conj/1", "rotate/2");
    ln(s, "rotate/1", "vq/1", "vdq");  ln(s, "rotate/1", "|vdq|/1");
    ln(s, "|vdq|/1", "max/1");  ln(s, "1e-3/1", "max/2");
    ln(s, "vq/1", "vq ÷ |vdq|/1", "vq");  ln(s, "max/1", "vq ÷ |vdq|/2");
    ln(s, "vq ÷ |vdq|/1", "e/1");
end

function pllPiPlain(s, P)
    % dw = kp e + xi, xi = xi[k-1] + ki Ts e (no limits)
    portAt(s, "e", [20 60]);  portAt(s, "dw", [420 70]);
    pb(s, "gain", "kp", [110 60], "Gain", P + ".kp");
    pb(s, "gain", "ki Ts", [110 150], "Gain", P + ".ki * " + P + ".Ts");
    pb(s, "sum", "xi[k-1] +", [220 160], "Inputs", "++");
    pb(s, "udelay", "xi[k-1]", [220 240], "InitialCondition", "0");  flip(s, "xi[k-1]");
    pb(s, "sum", "kp e + xi", [330 70], "Inputs", "++");
    ln(s, "e/1", "kp/1");  ln(s, "e/1", "ki Ts/1");
    ln(s, "ki Ts/1", "xi[k-1] +/2");  ln(s, "xi[k-1] +/1", "xi[k-1]/1", "xi");  ln(s, "xi[k-1]/1", "xi[k-1] +/1");
    ln(s, "kp/1", "kp e + xi/1");  ln(s, "xi[k-1] +/1", "kp e + xi/2");  ln(s, "kp e + xi/1", "dw/1");
end

function pllIntegrator(s, P)
    % th = th[k-1] + Ts dw; th[k-1] = z^-1 th, start th0 (not wrapped:
    % cos / sin do not need it); start-up: th = th0 (the angle of V) while
    % run = 0
    portAt(s, "dw", [20 60]);  portAt(s, "th0", [20 180]);  portAt(s, "run", [20 240]);
    portAt(s, "th", [480 70]);  portAt(s, "th_prev", [480 160]);
    pb(s, "gain", "Ts", [90 60], "Gain", P + ".Ts");
    pb(s, "sum", "th[k-1] + Ts dw", [200 70], "Inputs", "++");
    pb(s, "switch", "start-up: th = angle(V)", [330 70], "Criteria", "u2 > Threshold", "Threshold", "0.5");
    markStartup(s + "/start-up: th = angle(V)", "th = th0 (the angle of V) until pll.tMeasHold, then the integrator.");
    pb(s, "delay", "z^-1", [260 160], "DelayLength", "1", "InitialConditionSource", "Input port");  flip(s, "z^-1");
    ln(s, "dw/1", "Ts/1");  ln(s, "Ts/1", "th[k-1] + Ts dw/2");
    ln(s, "th[k-1] + Ts dw/1", "start-up: th = angle(V)/1");  ln(s, "run/1", "start-up: th = angle(V)/2");
    ln(s, "th0/1", "start-up: th = angle(V)/3");
    ln(s, "start-up: th = angle(V)/1", "th/1");  ln(s, "start-up: th = angle(V)/1", "z^-1/1");  ln(s, "th0/1", "z^-1/2");
    ln(s, "z^-1/1", "th[k-1] + Ts dw/1", "th[k-1]");  ln(s, "z^-1/1", "th_prev/1");
end

function pllStartup(s, P)
    % run = (n[k-1] Ts >= tMeasHold): n counts the steps (inherited sample
    % time, so the same block works at HPP_Ts and HPP_Tconv)
    portAt(s, "run", [420 60]);
    pk(s, "1", "1", [20 60]);
    pb(s, "sum", "n", [100 60], "Inputs", "++");
    pb(s, "udelay", "n[k-1]", [100 140], "InitialCondition", "0");  flip(s, "n[k-1]");
    pb(s, "gain", "Ts", [190 60], "Gain", P + ".Ts");
    pk(s, "tMeasHold", P + ".tMeasHold", [190 120]);
    pb(s, "rel", "t >= tMeasHold", [280 60], "Operator", ">=");
    pb(s, "dtc", "double", [350 60], "OutDataTypeStr", "double");
    ln(s, "1/1", "n/1");  ln(s, "n/1", "n[k-1]/1");  ln(s, "n[k-1]/1", "n/2");  ln(s, "n[k-1]/1", "Ts/1");
    ln(s, "Ts/1", "t >= tMeasHold/1", "t");  ln(s, "tMeasHold/1", "t >= tMeasHold/2");  ln(s, "t >= tMeasHold/1", "double/1");
    ln(s, "double/1", "run/1");
end

function pllInjection(s, P)
    % th_inj = th (PLL on), the angle of V (on = 0: ideal, along V)
    portAt(s, "th", [20 50]);  portAt(s, "V", [20 120]);  portAt(s, "th_inj", [400 60]);
    pb(s, "c2ma", "angle(V)", [110 120], "Output", "Angle");
    pk(s, "on", P + ".on", [180 80]);
    pb(s, "switch", "PLL on?", [290 60], "Criteria", "u2 > Threshold", "Threshold", "0.5");
    ln(s, "th/1", "PLL on?/1");  ln(s, "on/1", "PLL on?/2");  ln(s, "V/1", "angle(V)/1");
    ln(s, "angle(V)/1", "PLL on?/3");  ln(s, "PLL on?/1", "th_inj/1");
end
