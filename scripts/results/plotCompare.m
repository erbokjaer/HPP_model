function [figs, files] = plotCompare(setName, opts)
%PLOTCOMPARE  Overlay the models of a comparison case set, one figure per case.
%
%   plotCompare("cmp_nodal_phasor")
%   plotCompare(..., Signals=["P_poc", "Q_poc"], Cases=[1 3])
%   plotCompare(..., Export=true)   PNG to results/figures/compare/<set>/ (light
%                                   theme); files: the saved PNGs
%   plotCompare(..., Folder="...")  export folder (default as above)
%
%   Reads results/<set>_<model>/ (runCompare); cases are matched by label,
%   so a model with only some cases saved plots those. One axis per signal, one
%   line per model; by default from 0.5 s before the earliest event time
%   (the case set's *.t0 columns) to the end.

    arguments
        setName (1,1) string
        opts.Signals (1,:) string = ["P_poc", "Q_poc", "V_poc", "f"]
        opts.Cases = []
        opts.Export (1,1) logical = false
        opts.XLim double = []
        opts.Theme (1,1) string {mustBeMember(opts.Theme, ["auto", "light", "dark"])} = "auto"
        opts.Folder (1,1) string = ""
        opts.Visible (1,1) logical = true
    end
    models = compareModels(setName);
    cases = defineCases(setName);
    res = struct();  resLab = struct();
    for m = models
        [res.(m), c] = loadResults(setName + "_" + m);
        resLab.(m) = caseLabels(c);
    end
    if isempty(opts.Cases)
        ids = 1:height(cases);
    else
        ids = opts.Cases;
        if ~iscell(ids), ids = num2cell(ids); end
        ids = cellfun(@(c) selectCase(cases, c, setName), ids);
    end
    names = caseLabels(cases);
    xl = opts.XLim;
    if isempty(xl)
        v = cases{:, endsWith(string(cases.Properties.VariableNames), ".t0")};
        xl = [0 Inf];
        if ~isempty(v), xl(1) = max(0, min(v(:), [], "omitnan") - 0.5); end
    end
    figs = gobjects(1, numel(ids));
    files = strings(0);
    for i = 1:numel(ids)
        k = ids(i);
        figs(i) = figure("Name", setName + ": " + names(k), "Visible", opts.Visible);
        if opts.Export, theme(figs(i), "light"); elseif opts.Theme ~= "auto", theme(figs(i), opts.Theme); end
        tl = tiledlayout(figs(i), numel(opts.Signals), 1, "TileSpacing", "compact");
        title(tl, setName + ": " + names(k), "Interpreter", "none");
        style = "light";
        try
            style = string(figs(i).Theme.BaseColorStyle);
        catch
            % no theme object: light
        end
        C = dtuColors(style);
        for s = 1:numel(opts.Signals)
            ax = nexttile(tl);  hold(ax, "on");  grid(ax, "on");
            for j = 1:numel(models)
                r = find(resLab.(models(j)) == names(k), 1);
                if isempty(r), continue, end                    % not saved for this model
                [t, v] = resultSignal(res.(models(j))(r), opts.Signals(s));
                if isempty(t), continue, end
                plot(ax, t, v(:, 1), "Color", C(j, :), "LineWidth", 1, "DisplayName", models(j));
            end
            ylabel(ax, opts.Signals(s) + " [" + signalUnit(opts.Signals(s)) + "]", "Interpreter", "none");
            xlim(ax, xl);
            if s == 1, legend(ax, "Location", "best"); end
        end
        xlabel(ax, "t [s]");
        if opts.Export
            d = opts.Folder;
            if d == "", d = fullfile(currentProject().RootFolder, "results", "figures", "compare", setName); end
            if ~isfolder(d), mkdir(d); end
            files(end+1) = fullfile(d, sprintf("case_%02d.png", k)); %#ok<AGROW>
            exportgraphics(figs(i), files(end), "Resolution", 150);
        end
    end
end
