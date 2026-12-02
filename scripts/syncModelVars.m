function syncModelVars(p, delayCode)
%SYNCMODELVARS  Leave a run's variant choices and compile-time values in HPP.
%
%   syncModelVars(p, delayCode) writes the HPP model-workspace variables of
%   variantVars(p, delayCode) (HPP_network, HPP_simscape, HPP_delays,
%   HPP_Tnet, HPP_f0) into HPP.slx's model workspace and leaves them there,
%   so the model in Simulink shows what the last run used (e.g. HPP_Tnet =
%   p.net.emtTs after an EMT run), and a run started from the editor uses
%   the same values. Called by runCase, runSweep and rapidTarget.
%
%   Only changed values are written. The model is not marked as modified
%   (Dirty stays as it was): these values are per run, not part of the saved
%   model, and saving HPP.slx would change its file time and so trigger a
%   Rapid Accelerator rebuild (rapidTarget's fingerprint). buildHPP stores
%   the defaults. The globals (HPP_pll, HPP_Ts, HPP_Tconv) are not written there.

    load_system("HPP");
    dirty = get_param("HPP", "Dirty");
    ws = get_param("HPP", "ModelWorkspace");
    for v = variantVars(p, delayCode)
        if v.where == "global"
            % a copy left in the model workspace (older build) would shadow
            % the run's global value inside HPP
            if hasVariable(ws, v.name)
                if get_param("HPP", "SimulationStatus") ~= "stopped", fastRestartOff(); end
                evalin(ws, "clear " + v.name);
            end
            continue
        end
        if hasVariable(ws, v.name) && isequal(getVariable(ws, v.name), v.value), continue, end
        % a changed compile-time value: a model still compiled in Fast
        % Restart must be recompiled anyway
        if get_param("HPP", "SimulationStatus") ~= "stopped", fastRestartOff(); end
        assignin(ws, v.name, v.value);
    end
    if dirty == "off", set_param("HPP", "Dirty", "off"); end
end
