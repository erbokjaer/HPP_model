function s = networkSolverData(p)
%NETWORKSOLVERDATA  Nodal model of collector systems, transformers and grid.
%
%   Positive-sequence phasor model in per unit on the system base
%   p.grid.Pbase (VA) and the nominal voltage of each level (ideal
%   transformer ratios). Layout from p.<type>.nFeeders / nPerFeeder and
%   networkParameters.
%
%   Asset order (global index k): wind, PV, BESS; within a plant feeder by
%   feeder, and along each feeder from the collector bus outwards.
%   Nodes: asset terminals 1..nA (the converter filter node, behind L2),
%   feeder taps nA+1..2nA (MV side of each unit transformer), then per
%   plant its collector bus (with a plant transformer), the HV side of
%   that transformer and the nodes between export pi sections (with an
%   export line or cable); then the 33 kV HPP busbar (s.bus) and the POC
%   (s.poc, last; the HV busbar where plants with connect = 2 end).
%   Plant branches (s.br*): the branches through which each plant feeds
%   its connection bus (s.brTo: HPP busbar or POC); P_plant / Q_plant are
%   the sums of their flows at that end (the plant measurement points),
%   with the shunts there that belong to the plant (cable charging, the
%   export's shunt reactor).
%
%   The network solves V = Z * (I_assets + I_norton) with Z = inv(Y).
%   Returned as real arrays so it can be a block parameter.

    Sb = p.grid.Pbase;
    w  = 2*pi*p.grid.f0;
    n  = p.net;
    types = ["wt", "pv", "bess"];
    N  = arrayfun(@(t) p.(t).N, types);
    nA = sum(N);
    % nodes of each plant's own buses: collector (plant transformer), HV
    % side of it when an export follows, and between export sections
    [hasPlantTr, hasExport, nPi] = plantLayout(p);
    nOwn = hasPlantTr + max(nPi - 1, 0) + (hasPlantTr & hasExport);
    nNodes = 2*nA + sum(nOwn) + 2;
    bus = nNodes - 1;
    poc = nNodes;

    Y = zeros(nNodes);
    plantOf = zeros(nA, 1);
    brFrom = zeros(0, 1);  brTo = zeros(0, 1);  brZ = zeros(0, 1);  brB = zeros(0, 1);
    brG = zeros(0, 1);  brPlant = zeros(0, 1);
    nextBus = 2*nA;
    k0 = 0;
    for t = 1:3
        d = n.(types(t));  q = p.(types(t));
        Zb = d.Vcol^2 / Sb;                                   % [ohm] base at the collector voltage
        if d.connect == 2, to = poc; else, to = bus; end      % connection bus of the plant
        if hasPlantTr(t)
            nextBus = nextBus + 1;  col = nextBus;
            Zp = impedance(d.plant.uk, d.plant.XR) * Sb / d.plant.S;
            Y(col, col) = Y(col, col) + magnetizing(d.plant, Sb, n.magnetizing);   % at the collector side
            if hasExport(t)
                nextBus = nextBus + 1;  hv = nextBus;               % HV side, start of the export
                Y = addSeries(Y, col, hv, Zp);
                % export: nPi pi sections, hv -> ... -> connection bus; the
                % last one is the plant branch, with the bus-end charging
                % and the shunt reactor at the connection bus
                e = d.export;  ZbE = d.plant.V2^2 / Sb;  L = e.len / e.nPi;
                Zs = complex(e.R, e.X) * L / e.nPar / ZbE;
                Bs = w * e.C * L * e.nPar / 2 * ZbE;
                ysh = shuntReactor(e, Sb);
                a = hv;
                for j = 1:e.nPi
                    if j < e.nPi, nextBus = nextBus + 1;  b = nextBus; else, b = to; end
                    Y = addSeries(Y, a, b, Zs);
                    Y(a, a) = Y(a, a) + 1i*Bs;  Y(b, b) = Y(b, b) + 1i*Bs;
                    if j == e.nPi
                        Y(b, b) = Y(b, b) + ysh;
                        brFrom(end+1, 1) = a;  brTo(end+1, 1) = b;  brZ(end+1, 1) = Zs; %#ok<AGROW>
                        brB(end+1, 1) = Bs + imag(ysh);  brG(end+1, 1) = real(ysh); %#ok<AGROW>
                        brPlant(end+1, 1) = t; %#ok<AGROW>
                    end
                    a = b;
                end
            else
                Y = addSeries(Y, col, to, Zp);
                brFrom(end+1, 1) = col;  brTo(end+1, 1) = to;  brZ(end+1, 1) = Zp; %#ok<AGROW>
                brB(end+1, 1) = 0;  brG(end+1, 1) = 0;  brPlant(end+1, 1) = t; %#ok<AGROW>
            end
        else
            col = to;
        end
        Zt = impedance(d.unit.uk, d.unit.XR) * Sb / (d.unit.S * q.nAgg);
        % + the grid-side filter inductance L2, R2 of the converter (asset pu,
        % rating nAgg Pn), as in the Simscape networks: the asset terminal
        % node is then the filter node, where those measure v. Cf is left
        % out: the current loop compensates its current (i1* = i* + j Cf v)
        Zt = Zt + complex(p.conv.R2, p.conv.L2) * Sb / (q.nAgg * q.Pn);
        for f = 1:q.nFeeders
            prev = col;
            for i = 1:q.nPerFeeder
                k = k0 + (f-1)*q.nPerFeeder + i;
                plantOf(k) = t;
                Y = addSeries(Y, k, nA + k, Zt);                 % unit transformer
                if i == 1, L = d.cable.len1; else, L = d.cable.len; end
                Zc = complex(d.cable.R, d.cable.X) * L / d.cable.nPar / Zb;
                Bh = w * d.cable.C * L * d.cable.nPar / 2 * Zb;
                Y = addSeries(Y, prev, nA + k, Zc);              % feeder segment (pi)
                Y(prev, prev) = Y(prev, prev) + 1i*Bh;
                Y(nA+k, nA+k) = Y(nA+k, nA+k) + 1i*Bh;
                if i == 1 && ~hasPlantTr(t)                      % feeder ends on the connection bus
                    brFrom(end+1, 1) = nA + k;  brTo(end+1, 1) = col;  brZ(end+1, 1) = Zc; %#ok<AGROW>
                    brB(end+1, 1) = Bh;  brG(end+1, 1) = 0;  brPlant(end+1, 1) = t; %#ok<AGROW>
                end
                prev = nA + k;
            end
        end
        k0 = k0 + N(t);
    end
    % HPP transformer and grid (Ssc = SCR * Pmax_poc)
    Zm = impedance(n.main.uk, n.main.XR) * Sb / n.main.S;
    Y = addSeries(Y, bus, poc, Zm);
    Y(bus, bus) = Y(bus, bus) + magnetizing(n.main, Sb, n.magnetizing);   % at the 33 kV side
    Zg = impedance(1, p.grid.XR) * Sb / (p.grid.SCR * p.grid.Pmax_poc);
    Y(poc, poc) = Y(poc, poc) + 1/Zg;

    Z = inv(Y);
    s.nA      = nA;
    s.nNodes  = nNodes;
    s.bus     = bus;
    s.poc     = poc;
    s.plantOf = plantOf;              % plant (1 wind, 2 PV, 3 BESS) of each asset
    s.Zre = real(Z);   s.Zim = imag(Z);
    s.brFrom  = brFrom;               % plant branches into their connection bus
    s.brTo    = brTo;                 % that bus (HPP busbar or POC)
    s.brZre   = real(brZ);  s.brZim = imag(brZ);
    s.brB     = brB;                  % shunt susceptance at the bus end (charging, reactor)
    s.brG     = brG;                  % shunt conductance there (the reactor's losses)
    s.brPlant = brPlant;
    s.Zg_re = real(Zg); s.Zg_im = imag(Zg);
    s.E     = p.grid.E;
    s.Sb    = Sb;
end

function Z = impedance(zmag, XR)
    % complex impedance with magnitude zmag and ratio X/R
    R = zmag / sqrt(1 + XR^2);
    Z = complex(R, R * XR);
end

function y = shuntReactor(e, Sb)
    % admittance [pu on Sb] of the export's shunt reactor (Qsh at nominal
    % voltage, X/R XRsh); 0 without one
    y = 0;
    if e.Qsh > 0, y = 1 / ((Sb / e.Qsh) * complex(1 / e.XRsh, 1)); end
end

function y = magnetizing(d, Sb, on)
    % shunt admittance of a magnetizing branch (Rm, Xm in pu on the
    % transformer rating d.S) in pu on the system base Sb; when the
    % branches are off (p.net.magnetizing) Xm = Rm = 1e6 pu, as the
    % Simscape phasor model (it needs a finite branch)
    if on, y = (1/d.Rm - 1i/d.Xm) * d.S / Sb; else, y = (1e-6 - 1e-6i) * d.S / Sb; end
end

function Y = addSeries(Y, a, b, Z)
    y = 1 / Z;
    Y(a, a) = Y(a, a) + y;  Y(b, b) = Y(b, b) + y;
    Y(a, b) = Y(a, b) - y;  Y(b, a) = Y(b, a) - y;
end
