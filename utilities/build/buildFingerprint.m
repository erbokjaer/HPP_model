function varargout = buildFingerprint(action, name)
%BUILDFINGERPRINT  What a generated model was built from, so unchanged
%   models are not rebuilt (buildHPP) and an outdated top model is noticed
%   (checkModelBuild).
%
%   [upToDate, why] = buildFingerprint("check", name)
%       true when models/build_fingerprints.json holds a fingerprint for
%       the model name ("HPP_RMS", "WPPC", "PLL", ...) that matches its sources
%       now; why says what differs (for the message)
%   buildFingerprint("record", name)
%       after a build: find the model's sources and store their fingerprint
%   [edited, copy] = buildFingerprint("edited", name)
%       controller / asset models: true when the model file differs from
%       the one the builder saved (edited, re-saved, or generated before
%       model hashes were recorded); copy: the file as generated, kept in
%       models/.generated (git-ignored), or "" if there is none
%   tf = buildFingerprint("codeChanged", "HPP_RMS")
%       true when the build code or layout files of HPP_RMS.slx changed since
%       it was built (parameters not compared: runs set their own)
%
%   The sources of a model: the code files of its builder
%   (requiredFilesAndProducts; slow, ~3-15 s, so only after a build), the
%   layout files that code reads (models/layout, found by its
%   "layout", "<name>" references) and the MATLAB release; for the top models also
%   the default parameters HPP_parameters(), whose values it stores (the
%   variant defaults; HPP_Network_<TIER>.slx: its structure follows p). The file list is stored with the fingerprint, so a
%   check only hashes those files: a new dependency can only come from a
%   changed file, and a changed file already means "rebuild". Line endings
%   are ignored (git on Windows). The controller and asset models read
%   their parameters from HPP_parameters() when they load, so parameters
%   are not part of their fingerprint.

    root = string(currentProject().RootFolder);
    store = fullfile(root, "models", "build_fingerprints.json");
    switch action
        case "check"
            S = readStore(store);
            if ~isfield(S, name)
                out = {false, "no fingerprint yet"};
            else
                e = S.(name);
                [code, pars] = sources(root, name, string(e.files));
                why = strings(0);
                if code ~= e.code, why(end+1) = "build code or layout changed"; end
                if pars ~= e.params, why(end+1) = "default parameters changed"; end
                out = {isempty(why), strjoin(why, " and ")};
            end
            varargout = out(1:max(1, nargout));
        case "codeChanged"
            S = readStore(store);
            if ~isfield(S, name), varargout = {true}; return, end
            e = S.(name);
            varargout = {sources(root, name, string(e.files)) ~= e.code};
        case "edited"
            S = readStore(store);
            mf = modelFiles(root, name);
            copy = fullfile(root, "models", ".generated", name + ".slx");
            if ~isfile(copy), copy = ""; end
            edited = ~isfield(S, name) || ~isfield(S.(name), "model") || modelHash(mf) ~= S.(name).model;
            varargout = {edited, string(copy)};
        case "record"
            files = dependencies(root, name);
            [code, pars] = sources(root, name, files);
            mf = modelFiles(root, name);
            S = readStore(store);
            S.(name) = struct("code", code, "params", pars, "model", modelHash(mf), ...
                "built", string(datetime("now", "Format", "yyyy-MM-dd HH:mm")), "files", {cellstr(files)});
            if ~isempty(mf)   % the model as generated, to show hand edits later (modelDiff)
                g = fullfile(root, "models", ".generated");
                if ~isfolder(g), mkdir(g); end
                copyfile(mf(1), fullfile(g, name + ".slx"), "f");
            end
            S = orderfields(S);
            fid = fopen(store, "w");  fprintf(fid, "%s\n", jsonencode(S, "PrettyPrint", true));  fclose(fid);
        otherwise
            error("buildFingerprint:action", "Unknown action ""%s"".", action);
    end
end

function S = readStore(f)
    S = struct();
    if isfile(f)
        S = jsondecode(fileread(f));
    end
end

function f = modelFiles(root, name)
    % the files a controller / asset builder writes (none for the top models)
    if startsWith(name, "HPP_"), f = strings(0); return, end
    if contains(name, "_asset_"), d = "assets"; else, d = "ctrl"; end
    f = string(fullfile(root, "models", d, name + ".slx"));
    if name == "PLL", f(2) = fullfile(root, "models", "ctrl", "PLL_asset.slx"); end
end

function h = modelHash(files)
    % hash of the saved model file(s); "" for none, "missing" if one is missing
    h = "";
    if isempty(files), return, end
    parts = strings(0);
    for f = files(:)'
        if ~isfile(f), h = "missing"; return, end
        fid = fopen(f, "r");  b = fread(fid, Inf, "*uint8");  fclose(fid);
        parts(end+1) = sha(b); %#ok<AGROW>
    end
    h = sha(unicode2native(char(strjoin(parts, " ")), "UTF-8"));
end

function b = builderOf(name)
    switch name
        case {"HPP_RMS", "HPP_EMT"},                 b = "buildTop";
        case {"HPP_Network_RMS", "HPP_Network_EMT"}, b = "buildNetworkModel";
        case "PLL",        b = "buildPllModel";
        case "FreqMeter",  b = "buildFreqMeterModel";
        case "HPPC",       b = "buildHppcCtrl";
        case "WT_ctrl",    b = "buildWTCtrlType4A";
        case {"WPPC", "SPPC", "BESSC"},  b = "buildPlantCtrlRepc";
        case {"PV_ctrl", "BESS_ctrl"},   b = "buildReecCtrl";
        otherwise,         b = "buildAsset";
    end
end

function files = dependencies(root, name)
    % code files of the builder (project-relative, "/"), then the layout
    % files that code reads
    f = string(matlab.codetools.requiredFilesAndProducts(builderOf(name)))';
    f = f(startsWith(f, root + filesep));
    code = sort(replace(extractAfter(f, strlength(root) + 1), "\", "/"));
    lay = strings(0);
    for c = code'
        t = string(fileread(fullfile(root, c)));
        refs = extract(t, """layout"", """ + wildcardPattern("Except", """") + """");
        for r = refs'
            nm = extractBetween(r, """layout"", """, """");
            p = fullfile(root, "models", "layout", nm);
            if isfolder(p)
                d = dir(fullfile(p, "**", "*.json"));
                lay = [lay, string(fullfile({d.folder}, {d.name}))]; %#ok<AGROW>
            elseif isfile(p)
                lay(end+1) = string(p); %#ok<AGROW>
            end
        end
    end
    lay = replace(extractAfter(lay, strlength(root) + 1), "\", "/");
    files = [code(:); unique(lay(:))]';
end

function [code, pars] = sources(root, name, files)
    % hash of the files' contents (a missing file counts as changed) and
    % of the default parameters (top models and networks only)
    parts = "release " + version("-release");
    for f = files(:)'
        p = fullfile(root, f);
        if isfile(p)
            t = replace(string(fileread(p)), char(13), "");
            parts(end+1) = f + " " + sha(unicode2native(char(t), "UTF-8")); %#ok<AGROW>
        else
            parts(end+1) = f + " missing"; %#ok<AGROW>
        end
    end
    code = sha(unicode2native(char(strjoin(parts, newline)), "UTF-8"));
    pars = "";
    if startsWith(name, "HPP_")
        q = HPP_parameters();
        q.meta = rmfield(q.meta, intersect(fieldnames(q.meta), "created"));   % time stamp of the call
        pars = sha(getByteStreamFromArray(q));
    end
end

function h = sha(bytes)
    md = java.security.MessageDigest.getInstance("SHA-256");
    md.update(typecast(uint8(bytes(:)), "int8"));
    h = string(lower(reshape(dec2hex(typecast(md.digest(), "uint8"))', 1, [])));
end
