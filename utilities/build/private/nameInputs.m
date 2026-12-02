function nameInputs(blk, names)
    ph = get_param(blk, "PortHandles");
    for k = 1:numel(names)
        set_param(get_param(ph.Inport(k), "Line"), "Name", names(k));
    end
end

% ---------------------------------------------------------------------
