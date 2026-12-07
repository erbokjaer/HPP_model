function [summary, n] = modelDiff(fileA, fileB)
%MODELDIFF  What differs between two versions of a Simulink model, in short.
%   [summary, n] = modelDiff(fileA, fileB) compares the saved files (A: the
%   reference, e.g. as generated; B: e.g. as edited by hand) block by block:
%   blocks added / removed, block parameters, connections, MATLAB Function
%   code and moved blocks (position only). summary: one string per kind of
%   difference, for a message; n: the number of differences (0: the same
%   apart from things not compared, e.g. a re-save).
%
%   The files are loaded as copies under other names, so a model open in
%   the session (same name) is not touched; referenced models are not
%   loaded.

    tmp = fullfile(tempdir, "hpp_modeldiff");
    if ~isfolder(tmp), mkdir(tmp); end
    a = describeCopy(fileA, tmp, "hppdiff_a");
    b = describeCopy(fileB, tmp, "hppdiff_b");

    added = setdiff(b.blocks, a.blocks);  removed = setdiff(a.blocks, b.blocks);
    both = intersect(a.blocks, b.blocks);
    pars = strings(0);  moved = 0;
    for k = 1:numel(both)
        ia = a.blocks == both(k);  ib = b.blocks == both(k);
        if ~isequal(a.pos{ia}, b.pos{ib}), moved = moved + 1; end
        pa = a.par{ia};  pb = b.par{ib};
        for f = union(string(fieldnames(pa)), string(fieldnames(pb)))'
            va = "";  vb = "";
            if isfield(pa, f), va = pa.(f); end
            if isfield(pb, f), vb = pb.(f); end
            if va ~= vb, pars(end+1) = both(k) + "." + f + " '" + va + "' -> '" + vb + "'"; end %#ok<AGROW>
        end
    end
    connAdded = setdiff(b.lines, a.lines);  connRemoved = setdiff(a.lines, b.lines);
    code = strings(0);
    for c = union(string(fieldnames(a.code)), string(fieldnames(b.code)))'
        ca = "";  cb = "";
        if isfield(a.code, c), ca = a.code.(c); end
        if isfield(b.code, c), cb = b.code.(c); end
        if ca ~= cb, code(end+1) = c; end %#ok<AGROW>
    end

    summary = strings(0, 1);
    summary = item(summary, "blocks added", added);
    summary = item(summary, "blocks removed", removed);
    summary = item(summary, "parameters changed", pars);
    summary = item(summary, "connections added", connAdded);
    summary = item(summary, "connections removed", connRemoved);
    summary = item(summary, "MATLAB Function code changed", code);
    if moved > 0, summary(end+1) = sprintf("%d block(s) moved (layout only)", moved); end
    n = numel(added) + numel(removed) + numel(pars) + numel(connAdded) + numel(connRemoved) + numel(code) + moved;
end

function s = item(s, what, list)
    if isempty(list), return, end
    shown = list(1:min(end, 4));
    more = "";
    if numel(list) > 4, more = sprintf(", ... (%d more)", numel(list) - 4); end
    s(end+1) = sprintf("%d %s: %s%s", numel(list), what, strjoin(shown, ", "), more);
end

function d = describeCopy(file, tmp, m)
    f = fullfile(tmp, m + ".slx");
    if bdIsLoaded(m), close_system(m, 0); end
    copyfile(file, f, "f");
    ws = warning("off", "all");  restoreWarn = onCleanup(@() warning(ws));
    load_system(f);
    closeIt = onCleanup(@() close_system(m, 0));
    d = describe(m);
end

function d = describe(m)
    bl = string(find_system(m, "LookUnderMasks", "all", "FollowLinks", "off", ...
        "MatchFilter", @Simulink.match.allVariants, "Type", "Block"));
    bl = bl(bl ~= m);
    d.blocks = replace(extractAfter(bl, strlength(m) + 1), newline, " ");
    d.pos = cell(numel(bl), 1);  d.par = cell(numel(bl), 1);
    skip = ["Position", "Name", "Description", "Tag", "Priority", "ContentPreviewEnabled", "ZoomFactor", ...
            "Location", "ScrollbarOffset", "BackgroundColor", "ForegroundColor", "FontSize", "ShowName", ...
            "Orientation", "NamePlacement", "BlockMirror", "BlockRotation", "DropShadow"];
    for k = 1:numel(bl)
        d.pos{k} = get_param(bl(k), "Position");
        s = struct();  s.BlockType = string(get_param(bl(k), "BlockType"));
        try
            dp = get_param(bl(k), "DialogParameters");
        catch
            dp = [];
        end
        if isstruct(dp)
            for f = string(fieldnames(dp))'
                if any(f == skip), continue, end
                try
                    v = get_param(bl(k), f);
                    if ischar(v) || isstring(v), s.(f) = string(v);
                    elseif isnumeric(v) || islogical(v), s.(f) = string(mat2str(v)); end
                catch
                end
            end
        end
        d.par{k} = s;
    end
    % connections: source block/port -> destination block/port type
    c = strings(0, 1);
    for b = bl'
        pc = get_param(b, "PortConnectivity");
        for q = pc'
            if isempty(q.SrcBlock), continue, end
            for s = q.SrcBlock(:)'
                if s < 0, continue, end
                src = replace(string(getfullname(s)), newline, " ");
                c(end+1, 1) = extractAfter(src, strlength(m) + 1) + " -> " + ...
                    replace(extractAfter(b, strlength(m) + 1), newline, " ") + ":" + q.Type; %#ok<AGROW>
            end
        end
    end
    d.lines = unique(c);
    d.code = struct();
    for x = find(sfroot, "-isa", "Stateflow.EMChart")'
        if startsWith(string(x.Path), m + "/")
            d.code.(matlab.lang.makeValidName(extractAfter(string(x.Path), strlength(m) + 1))) = string(x.Script);
        end
    end
end
