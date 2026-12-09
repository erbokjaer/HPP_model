function markStartup(blk, text)
    % Label a block as start-up logic: orange background and a description
    % that starts with "START-UP LOGIC:". Start-up logic only acts at the
    % start of a run, to start the model in steady state (convention since
    % 2026-12-09; see startupNote for the note in the parent system).
    set_param(blk, "BackgroundColor", "orange", "Description", "START-UP LOGIC: " + text);
end
