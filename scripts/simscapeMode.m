function [code, Tsolver] = simscapeMode(p)
%SIMSCAPEMODE  Variant code and solver step of the Simscape network mode.
%
%   [code, Tsolver] = simscapeMode(p)
%     code     1 = phasor (frequency-and-time mode, RMS tier), 2 = EMT
%              (time mode, EMT tier); the variable HPP_simscape in the top
%              model's workspace (the network's solver and fault switching
%              follow it)
%     Tsolver  [s] step of the Simscape local solver and fundamental step
%              of the top model: p.net.emtTs in the EMT tier,
%              p.net.phasorTs with the Simscape network in the RMS tier,
%              p.sim.Ts with the nodal network (the controllers keep their
%              rates)
%   The mode follows the tier, p.sim.tier ("rms" | "emt"), which is fixed
%   at compile time (compileSignature; one top model per tier, topModel).
    tier = string(p.sim.tier);
    if ~any(tier == ["rms", "emt"])
        error("simscapeMode:tier", "p.sim.tier must be ""rms"" or ""emt"", not ""%s"".", tier);
    end
    emt = tier == "emt";
    code = 1 + emt;
    if emt
        Tsolver = p.net.emtTs;
        r = p.sim.Ts / Tsolver;
        if abs(r - round(r)) > 1e-9
            error("simscapeMode:step", "p.sim.Ts (%g s) must be an integer multiple of p.net.emtTs (%g s).", ...
                p.sim.Ts, Tsolver);
        end
    elseif p.net.solverType == "simscape"
        % phasor mode: p.net.phasorTs (the converters' current loops run at
        % this step too, HPP_Tconv)
        Tsolver = p.net.phasorTs;
        r = p.sim.Ts / Tsolver;
        if abs(r - round(r)) > 1e-9
            error("simscapeMode:step", "p.sim.Ts (%g s) must be an integer multiple of p.net.phasorTs (%g s).", ...
                p.sim.Ts, Tsolver);
        end
    else
        Tsolver = p.sim.Ts;
    end
end
