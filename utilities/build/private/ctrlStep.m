function ts = ctrlStep(sys)
    % name of the sample time of a controller model: the asset controllers
    % (WT_ctrl, PV_ctrl, BESS_ctrl) run at the run's simulation step, the
    % global HPP_Ts (variantVars), so a case may change sim.Ts; the plant
    % controllers and the HPPC at their own Ts (model workspace, ctrlHeader)
    ts = "Ts";
    if any(string(bdroot(sys)) == ["WT_ctrl", "PV_ctrl", "BESS_ctrl"]), ts = "HPP_Ts"; end
end
