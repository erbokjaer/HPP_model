function ctrlHeader(mdl, c, desc, withN)
    closeIfLoaded(mdl);
    new_system(mdl);
    % the asset controllers run at the run's simulation step (the global
    % HPP_Ts, set per run by setVariants; ctrlStep), the plant controllers
    % and HPPC at their own Ts (model workspace)
    asset = any(c == ["wt", "pv", "bess"]);
    step = "Ts";
    if asset, step = "HPP_Ts"; end
    set_param(mdl, "SolverType", "Fixed-step", "Solver", "FixedStepDiscrete", ...
        "FixedStep", step, "StopTime", "inf", "Description", desc);
    ws = get_param(mdl, "ModelWorkspace");
    ws.DataSource = "MATLAB Code";
    code = [
        "% Defaults for standalone use and code generation, from HPP_parameters."
        "% In HPP.slx the Model block passes p.ctrl." + c + ".par as the argument ""par""."
        "pDefault = HPP_parameters();"];
    if ~asset
        code(end+1) = "Ts  = pDefault.ctrl." + c + ".Ts;    % [s] fixed sample time";
    end
    code(end+1) = "par = pDefault.ctrl." + c + ".par;   % tunable parameters (model argument)";
    if withN
        code(end+1) = "N   = numel(par.share);   % asset instances (fixed per build)";
    end
    code(end+1) = "clear pDefault";
    ws.MATLABCode = char(strjoin(code, newline));
    reload(ws);
    set_param(mdl, "ParameterArgumentNames", "par");
end
