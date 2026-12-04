function out = runCompare(setName, opts)
%RUNCOMPARE  Run a comparison case set on each of its models.
%
%   out = runCompare("cmp_nodal_phasor")
%   out = runCompare("cmp_phasor_emt", Models="emt")   only one model
%   out = runCompare(..., Cases=[2 4])                 only these cases (numbers
%                                                      or names); the other
%                                                      saved cases stay
%   out = runCompare(..., Mode="normal")               default "rapid"
%   out = runCompare(..., Mode="normal", FastRestart=true)
%
%   The set lists its models in cases.Properties.UserData.compare:
%     "nodal"   RMS tier, nodal network
%     "phasor"  RMS tier, Simscape phasor network
%     "emt"     EMT tier, Simscape EMT network
%   Each model runs all cases (runSweep) and saves to
%   results/<set>_<model>/. out.(model) is that model's output array.
%   plotCompare(setName) overlays the models per case.

    arguments
        setName (1,1) string
        opts.Models (1,:) string = strings(1, 0)
        opts.Mode (1,1) string {mustBeMember(opts.Mode, ["normal", "rapid"])} = "rapid"
        opts.FastRestart (1,1) logical = false
        opts.Cases = []
    end
    models = compareModels(setName);
    if ~isempty(opts.Models), models = intersect(models, opts.Models, "stable"); end
    out = struct();
    for m = models
        [tier, net] = modelRun(m);
        t0 = tic;
        out.(m) = runSweep(setName, Tier=tier, Network=net, Mode=opts.Mode, FastRestart=opts.FastRestart, Cases=opts.Cases, ResultsName=setName + "_" + m);
        fprintf("[%s] %s: %.0f s\n", setName, m, toc(t0));
    end
end

function [tier, net] = modelRun(m)
    switch m
        case "nodal",  tier = "rms";  net = "nodal";
        case "phasor", tier = "rms";  net = "simscape";
        case "emt",    tier = "emt";  net = "";
        otherwise
            error("runCompare:model", "Unknown model ""%s"": use ""nodal"", ""phasor"" or ""emt"".", m);
    end
end
