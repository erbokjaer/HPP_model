function hideStructuralNames(sys)
    % Bus Selectors / Creators, Muxes and Selectors carry no information in
    % their names (the signal labels say it); hiding them removes clutter
    types = ["BusSelector", "BusCreator", "Mux", "Demux", "Selector", "Terminator"];
    b = find_system(sys, "SearchDepth", 1, "Type", "Block");
    for i = 2:numel(b)   % 1 is the system itself
        if any(string(get_param(b{i}, "BlockType")) == types)
            set_param(b{i}, "ShowName", "off");
        end
    end
end
