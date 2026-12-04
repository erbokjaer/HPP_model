function [tier, resultsName] = caseTier(cases, setName, override, pDefault)
%CASETIER  The tier (RMS / EMT model) of a case set run and its results name.
%
%   [tier, resultsName] = caseTier(cases, setName, override, pDefault)
%     tier         override if given ("rms" / "emt"), else the set's own
%                  tier (cases.Properties.UserData.tier, set by the case set
%                  function: case values are numeric), else pDefault.sim.tier
%     resultsName  setName for the set's own tier; setName + "_" + tier
%                  when the run overrides it (results/<resultsName>/, so the
%                  two tiers' results do not overwrite each other)
%   The tier is fixed at compile time: it selects the top model (topModel),
%   so all cases of one run share it.
    own = string(pDefault.sim.tier);
    ud = cases.Properties.UserData;
    if isstruct(ud) && isfield(ud, "tier"), own = string(ud.tier); end
    tier = own;
    if nargin >= 3 && string(override) ~= "", tier = string(override); end
    if ~any(tier == ["rms", "emt"])
        error("caseTier:tier", "The tier must be ""rms"" or ""emt"", not ""%s"".", tier);
    end
    resultsName = string(setName);
    if tier ~= own, resultsName = resultsName + "_" + tier; end
end
