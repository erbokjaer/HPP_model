function startupNote(sys, xy, what)
    % A note in system sys at xy = [left top]: the orange blocks are
    % start-up logic (markStartup); what: one line on what they do.
    txt = "Orange blocks: start-up logic (acts only at the start of a run). " + what;
    try
        h = add_block("built-in/Note", sys + "/" + strrep(txt, "/", " or "), "Position", [xy xy + [420 30]]);
        set_param(h, "ForegroundColor", "orange", "FontWeight", "bold");
    catch e
        warning("startupNote:failed", "No start-up note in %s: %s", sys, e.message);
    end
end
