function wasOn = fastRestartOff(mdl)
%FASTRESTARTOFF  Switch Fast Restart off if the model is loaded with it on.
%
%   wasOn = fastRestartOff(mdl) for the model mdl (a top model, topModel);
%   fastRestartOff() for both top models (HPP_RMS, HPP_EMT). Needed before Rapid Accelerator (they exclude each other) and
%   when compile-time values changed.

    if nargin < 1, mdl = ["HPP_RMS", "HPP_EMT"]; end
    wasOn = false;
    for m = string(mdl)
        if bdIsLoaded(m) && strcmp(get_param(m, "FastRestart"), "on")
            set_param(m, "FastRestart", "off");
            wasOn = true;
        end
    end
end
