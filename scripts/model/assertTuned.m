function assertTuned(label)
%ASSERTTUNED  Error if the last Rapid Accelerator run ignored its p.
%   Call lastwarn("") before sim and assertTuned(label) after it. When a
%   run changes a value of p that the target took at compile time,
%   Simulink only warns "Unable to tune the variable 'p'" and runs with the
%   whole p of the build, so the results belong to another case. Such a
%   value belongs in compileSignature (then the target is rebuilt).
    [msg, id] = lastwarn;
    if contains(msg, "Unable to tune the variable 'p'")
        error("assertTuned:ignored", "Rapid Accelerator ignored p in ""%s"": it changes a value that the " + ...
            "target took at compile time (warning %s above lists the blocks). Add that value to " + ...
            "compileSignature so the target is rebuilt for it.", label, id);
    end
end
