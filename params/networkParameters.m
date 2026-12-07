function net = networkParameters()
%NETWORKPARAMETERS  Collector systems and transformers (typical values).
%
%   Per plant (wt, pv, bess), every unit (asset instance) has its own
%   unit transformer and is tapped off a radial feeder:
%     unit terminal (LV) -- unit transformer -- tap on the feeder
%     plant collector bus -- segment 1 -- tap 1 -- segment 2 -- tap 2 ...
%   The collector bus is the 33 kV HPP busbar itself or, for a plant with
%   a plant transformer (plant.S > 0), its own collector busbar behind
%   that transformer. A plant may also have an export line or cable
%   (export.len > 0, export.nPi pi sections, a shunt reactor export.Qsh at
%   its connection end) and connect to the 33 kV HPP busbar (connect = 1)
%   or to the HV busbar at the POC (connect = 2, plant transformer to
%   p.grid.Vpoc). Then
%     33 kV HPP busbar -- HPP transformer 33/132 kV -- HV busbar = POC -- grid.
%   Wind layout (net.wt.layout, windLayout below): "onshore" (default,
%   as PV: 33 kV feeders to the HPP busbar), "remote" (an onshore wind
%   farm away from the PV/BESS site: 33/132 kV wind transformer and a
%   132 kV overhead line to the POC) or "offshore" (66 kV array, offshore
%   66/132 kV substation, 132 kV export cable with an onshore shunt
%   reactor, to the POC). Changing it rebuilds the network (buildHPP).
%   Aggregation: a unit stands for p.<type>.nAgg real units (its transformer
%   rating is scaled with nAgg); a modelled feeder stands for cable.nPar
%   identical parallel feeders (cable impedance / nPar, charging * nPar).
%   The grid equivalent is in gridParameters; the solver data are built by
%   networkSolverData. See docs/design.md, section 5.

    net.Vhpp = 33e3;          % [V]  HPP collector busbar (POC voltage: p.grid.Vpoc)

    % Network model of the RMS tier (p.sim.tier = "rms") when a run does
    % not choose one (default). Both are variants of the Network block of
    % HPP_RMS.slx; the choice is made per run (runCase/runSweep option
    % Network, main.m setting network), no rebuild needed:
    %   "simscape": Simscape Electrical blocks in frequency-and-time
    %               (phasor) mode (buildNetworkSimscape), step net.phasorTs
    %   "nodal":    the nodal solver Z = inv(Y) (networkSolverData, buildNetwork)
    % The EMT tier always uses the Simscape network in time mode (step
    % net.emtTs; deriveParameters sets "simscape").
    net.solverType = "nodal";

    net.phasorTs = 1e-3;      % [s]  local solver step in phasor mode (p.sim.Ts must be a multiple);
                              %      also the step of the converters' current loops there
    net.emtTs = 10e-6;        % [s]  local solver step in EMT mode (p.sim.Ts must be a multiple)
    % local solver in EMT mode (compile-time; phasor mode always uses 1):
    %   1 backward Euler: robust, but damps oscillations numerically (at
    %     50 us noticeably above a few hundred Hz)
    %   2 trapezoidal rule: second order, no numerical damping (as PSCAD /
    %     EMTP), may ring after abrupt changes
    %   3 partitioning solver: splits the network equations into smaller
    %     sets; same results as 1 (backward Euler integration) and about 3x
    %     faster (emt_test case 1, 2026-12-07, docs/design.md 14.13)
    net.emtSolver = 1;

    % ---- wind: see windLayout ----
    net.wt.layout = "onshore";
    net.wt = windLayout(net.wt, net.wt.layout);

    % ---- PV: 0.6/33 kV inverter stations on 33 kV feeders to the HPP busbar ----
    net.pv.Vcol  = 33e3;
    net.pv.unit  = struct("S", 5.5e6, "uk", 0.06, "XR", 7);         % per station
    net.pv.cable = struct("R", 0.10, "X", 0.12, "C", 0.25e-6, ...   % 33 kV, 240 mm2 Al
        "len1", 2.0, "len", 0.5, "nPar", 1);
    net.pv.plant = noPlantTransformer();                            % feeders end on the HPP busbar
    net.pv.export = noExport();
    net.pv.connect = 1;

    % ---- BESS: one 0.69/33 kV unit with a short cable to the HPP busbar ----
    net.bess.Vcol  = 33e3;
    net.bess.unit  = struct("S", 33e6, "uk", 0.08, "XR", 8);
    net.bess.cable = struct("R", 0.05, "X", 0.10, "C", 0.35e-6, ... % 33 kV, 630 mm2 Al
        "len1", 0.3, "len", 0.3, "nPar", 1);
    net.bess.plant = noPlantTransformer();
    net.bess.export = noExport();
    net.bess.connect = 1;

    % ---- HPP transformer 33/132 kV (tap changer: later) ----
    % Magnetizing branch (Rm = 1000 pu: 0.1 % no-load loss, Xm = 500 pu:
    % 0.2 % magnetizing current, typical for large power transformers) of
    % the HPP and plant transformers, in all network models (nodal, Simscape
    % phasor and EMT) or in none: net.magnetizing. Off by default: in EMT a
    % linear lossless core keeps the DC flux of a voltage step (dip, phase
    % jump) for minutes (tau = Xm/(w R) ~ 100 s, a 50 Hz ripple of ~0.5 MW
    % in P_poc, Q_poc after a 0.5 dip); RMS cannot show it. Its steady
    % effect is 0.5 Mvar and 0.25 MW at the HPP transformer. Off: none in
    % EMT, Xm = Rm = 1e6 pu (250 W, 250 var) in the nodal and phasor models
    % (Simscape phasor mode does not initialize without a branch).
    net.magnetizing = false;
    net.main = struct("S", 250e6, "uk", 0.12, "XR", 40, "Rm", 1000, "Xm", 500);
end

function w = windLayout(w, layout)
%WINDLAYOUT  Collector, transformer and export data of the wind plant.
%   (75 MW: p.wt Pn 5 MW x nAgg 15.) Typical values.
    w.layout = string(layout);
    switch w.layout
        case {"onshore", "remote"}
            % 0.69/33 kV turbine transformers, 33 kV feeders (630 mm2 Al,
            % about 25-30 MW each: one modelled feeder stands for 3)
            w.Vcol  = 33e3;
            w.unit  = struct("S", 5.6e6, "uk", 0.07, "XR", 7);
            w.cable = struct("R", 0.05, "X", 0.10, "C", 0.35e-6, "len1", 2.0, "len", 1.0, "nPar", 3);
            if w.layout == "onshore"
                % on the HPP site: feeders end on the HPP busbar
                w.plant = noPlantTransformer();
                w.export = noExport();
                w.connect = 1;
            else
                % away from the PV / BESS site: its own 33/132 kV
                % substation and a 132 kV overhead line to the POC
                w.plant = struct("S", 90e6, "uk", 0.11, "XR", 35, "Rm", 1000, "Xm", 500, "V2", 132e3);
                w.export = struct("len", 15, "R", 0.06, "X", 0.40, "C", 9e-9, "nPar", 1, "nPi", 1, ...
                    "Qsh", 0, "XRsh", 100);
                w.connect = 2;
            end
        case "offshore"
            % 0.69/66 kV turbine transformers, 66 kV array cables
            % (630 mm2 Cu, one modelled string stands for 2), offshore
            % substation 66/132 kV, 132 kV three-core export cable (30 km,
            % about 33 Mvar charging at 132 kV) in 6 pi sections, an
            % onshore shunt reactor for most of it; to the POC
            w.Vcol  = 66e3;
            w.unit  = struct("S", 5.6e6, "uk", 0.08, "XR", 8);
            w.cable = struct("R", 0.04, "X", 0.12, "C", 0.25e-6, "len1", 5.0, "len", 1.5, "nPar", 2);
            w.plant = struct("S", 90e6, "uk", 0.12, "XR", 40, "Rm", 1000, "Xm", 500, "V2", 132e3);
            w.export = struct("len", 30, "R", 0.03, "X", 0.12, "C", 0.20e-6, "nPar", 1, "nPi", 6, ...
                "Qsh", 25e6, "XRsh", 300);
            w.connect = 2;
        otherwise
            error("networkParameters:windLayout", "net.wt.layout must be ""onshore"", ""remote"" or ""offshore"".");
    end
end

function d = noPlantTransformer()
    % S = 0: none (the other fields keep the struct the same for all plants)
    d = struct("S", 0, "uk", 0, "XR", 1, "Rm", 1, "Xm", 1, "V2", 33e3);
end

function e = noExport()
    % len = 0: none. Else: R, X [ohm/km], C [F/km], nPar parallel circuits,
    % nPi pi sections, shunt reactor Qsh [var at nominal voltage] with X/R
    % XRsh at the connection end
    e = struct("len", 0, "R", 0, "X", 0, "C", 0, "nPar", 1, "nPi", 1, "Qsh", 0, "XRsh", 100);
end
