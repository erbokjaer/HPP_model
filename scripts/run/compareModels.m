function models = compareModels(setName)
%COMPAREMODELS  The models a comparison case set runs on
%   (cases.Properties.UserData.compare; runCompare, plotCompare).
    ud = defineCases(setName).Properties.UserData;
    if ~isstruct(ud) || ~isfield(ud, "compare")
        error("compareModels:noCompare", "Case set ""%s"" lists no models to compare " + ...
            "(cases.Properties.UserData.compare).", setName);
    end
    models = string(ud.compare);
end
