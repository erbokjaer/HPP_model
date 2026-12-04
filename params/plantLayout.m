function [hasPlantTr, hasExport, nPi] = plantLayout(p)
%PLANTLAYOUT  Structure of each plant's connection (wind, PV, BESS):
%   a plant transformer (net.<type>.plant.S > 0), an export line or cable
%   (export.len > 0, in nPi pi sections), and checks that the connection
%   bus (connect = 1: 33 kV HPP busbar, 2: POC) fits the transformer's HV
%   voltage plant.V2. Used by networkSolverData, buildNetworkSimscape and
%   compileSignature (the structure is fixed at compile time).
    types = ["wt", "pv", "bess"];
    n = p.net;
    hasPlantTr = arrayfun(@(t) n.(t).plant.S > 0, types);
    hasExport  = arrayfun(@(t) n.(t).export.len > 0, types);
    nPi = arrayfun(@(t) n.(t).export.nPi, types) .* hasExport;
    for t = 1:3
        d = n.(types(t));
        if d.connect == 2 && ~(hasPlantTr(t) && d.plant.V2 == p.grid.Vpoc)
            error("plantLayout:connect", "Plant %s connects to the POC (connect = 2): it needs a plant " + ...
                "transformer to p.grid.Vpoc (plant.S > 0, plant.V2 = %g V).", types(t), p.grid.Vpoc);
        end
        if d.connect == 1 && hasPlantTr(t) && d.plant.V2 ~= n.Vhpp
            error("plantLayout:connect", "Plant %s connects to the HPP busbar: plant.V2 must be net.Vhpp.", types(t));
        end
        if hasExport(t) && ~hasPlantTr(t)
            error("plantLayout:export", "Plant %s: an export (export.len > 0) needs a plant transformer.", types(t));
        end
    end
end
