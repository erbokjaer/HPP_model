function freqMeterBlock(blk, src, pos)
    % Frequency meter of one controller (stage 7): Model block of
    % models/ctrl/FreqMeter.slx, argument m = p.pll.<src> (pllParameters).
    % In: 1 V_re, 2 V_im (voltage phasor at the measurement point), 3 f_sys
    % (system frequency; used with m.on = 0). Out: 1 f [pu], 2 RoCoF [Hz/s].
    add_block("simulink/Ports & Subsystems/Model", blk, "ModelName", "FreqMeter", "Position", [0 0 110 80]);
    Simulink.ModelReference.refresh(blk);
    setArg(blk, "m", "p.pll." + src);
    set_param(blk, "BackgroundColor", areaColor("interface"));
    if nargin > 2, set_param(blk, "Position", pos); end
end
