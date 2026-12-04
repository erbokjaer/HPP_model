function figs = plotCompare(setName, opts)
%PLOTCOMPARE  Overlay the models of a comparison case set, one figure per case.
%
%   plotCompare("cmp_nodal_phasor")
%   plotCompare(..., Signals=["P_poc", "Q_poc"], Cases=[1 3])
%   plotCompare(..., Export=true)   PNG to results/figures/compare/<set>/ (light theme)
%
%   Reads results/<set>_<model>/ (runCompare). One axis per signal, one
%   line per model; by default from 0.5 s before the earliest event time
%   (the case set's *.t0 columns) to the end.

    arguments
        setName (1,1) string
        opts.Signals (1,:) string = ["P_poc", "Q_poc", "V_poc", "f"]
        opts.Cases (1,:) double = []
        opts.Export (1,1) logical = false
        opts.XLim double = []
        opts.Theme (1,1) string {mustBeMember(opts.Theme, ["auto", "light", "dark"])} = "auto"
    end
    models = compareModels(setName);
    cases = defineCases(setName);
    res = struct();
    for m = models
        res.(m) = loadResults(setName + "_" + m);
    end
    ids = opts.Cases;
    if isempty(ids), ids = 1:height(cases); end
    names = caseLabels(cases);
    xl = opts.XLim;
    if isempty(xl)
        v = cases{:, endsWith(string(cases.Properties.VariableNames), ".t0")};
        xl = [0 Inf];
        if ~isempty(v), xl(1) = max(0, min(v(:), [], "omitnan") - 0.5); end
    end
    figs = gobjects(1, numel(ids));
    for i = 1:numel(ids)
        k = ids(i);
        figs(i) = figure("Name", setName + ": " + names(k));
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
                [t, v] = resultSignal(res.(models(j))(k), opts.Signals(s));
                if isempty(t), continue, end
                plot(ax, t, v(:, 1), "Color", C(j, :), "LineWidth", 1, "DisplayName", models(j));
            end
            ylabel(ax, opts.Signals(s) + " [" + signalUnit(opts.Signals(s)) + "]", "Interpreter", "none");
            xlim(ax, xl);
            if s == 1, legend(ax, "Location", "best"); end
        end
        xlabel(ax, "t [s]");
        if opts.Export
            d = fullfile(currentProject().RootFolder, "results", "figures", "compare", setName);
            if ~isfolder(d), mkdir(d); end
            exportgraphics(figs(i), fullfile(d, sprintf("case_%02d.png", k)), "Resolution", 150);
        end
    end
end
