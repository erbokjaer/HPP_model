function m = topModel(p)
%TOPMODEL  Name of the top model of a run's tier.
%   m = topModel(p)      "HPP_RMS" or "HPP_EMT" for p.sim.tier = "rms" / "emt"
%   m = topModel(tier)   the same from the tier name
%   The two top models (models/HPP_RMS.slx, models/HPP_EMT.slx, buildTop)
%   share the controllers and the plant structure; the assets
%   (<type>_asset_RMS / _EMT) and the network (HPP_Network_RMS / _EMT) are
%   the tier's own.
    if isstruct(p), tier = string(p.sim.tier); else, tier = string(p); end
    if ~any(tier == ["rms", "emt"])
        error("topModel:tier", "The tier must be ""rms"" or ""emt"", not ""%s"".", tier);
    end
    m = "HPP_" + upper(tier);
end
