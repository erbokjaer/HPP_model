function code = gridSourceCode(p)
%GRIDSOURCECODE  Grid source of the Simscape network.
%   code = gridSourceCode(p): p.grid.source, 1 ideal (E behind Zg) or 2
%   synchronous machine with exciter and governor (gridParameters; the
%   names "ideal" / "machine" are accepted too). The variant control variable HPP_gridSource in
%   HPP.slx (variantVars) and part of compileSignature. The nodal network
%   always uses the ideal source.
    s = p.grid.source;
    if isstring(s) || ischar(s)
        s = find(string(s) == ["ideal", "machine"]);
        if isempty(s), s = 0; end
    end
    if ~any(s == [1 2])
        error("gridSourceCode:value", "p.grid.source must be 1 (ideal) or 2 (machine).");
    end
    code = s;
end
