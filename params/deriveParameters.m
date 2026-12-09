function p = deriveParameters(p)
%DERIVEPARAMETERS  Recompute everything that depends on other parameters.
%
%   Called at the end of HPP_parameters and by applyCase after case values
%   are applied, so derived values always follow the component values:
%     p.<type>.N, .Prated  asset instances (nFeeders * nPerFeeder) and plant
%                          rating (N * nAgg * Pn) for wt, pv, bess
%     p.ctrl               all controller parameters (controllerParameters)
%     p.wt.ap, p.pv.ap, p.bess.ap   per-instance arguments of the asset
%                          models (N-by-1 struct arrays); HPP.slx passes
%                          p.<type>.ap(k) to asset instance k
%     p.pll.asset, .hppc, .wppc, .sppc, .bessc   PLL gains kp, ki and
%                          window lengths in steps
%     p.conv               converter current-loop gains, LCL damping (converterGains)

    % the EMT tier has the Simscape network only (time mode)
    tier = string(p.sim.tier);
    if ~any(tier == ["rms", "emt"])
        error("deriveParameters:tier", "p.sim.tier must be ""rms"" or ""emt"", not ""%s"".", tier);
    end
    if tier == "emt", p.net.solverType = "simscape"; end
    % the swing equation (an aggregate RMS model of system inertia) is RMS
    % only; in EMT the ideal grid source has an imposed frequency, and the
    % synchronous-machine grid source gives inertia
    if tier == "emt" && p.grid.sys.swing ~= 0
        error("deriveParameters:emtSwing", "grid.sys.swing = 1 (swing equation) is RMS only. In the EMT " + ...
            "tier use the imposed frequency (grid.fev, grid.fprof) or the machine grid source (grid.source).");
    end

    for t = ["wt", "pv", "bess"]
        p.(t).N      = p.(t).nFeeders * p.(t).nPerFeeder;
        p.(t).Prated = p.(t).N * p.(t).nAgg * p.(t).Pn;
    end

    % communication delays in whole simulation steps (delay lengths of the
    % link blocks; with comm.delays = "variable" the buffers hold up to maxDelay)
    nMax = round(p.comm.maxDelay / p.sim.Ts);
    p.comm.steps = struct();
    for f = setdiff(string(fieldnames(p.comm))', ["maxDelay", "steps", "delays"])
        n = round(p.comm.(f) / p.sim.Ts);
        assert(n >= 0 && n <= nMax, "comm.%s = %g s is outside 0 ... comm.maxDelay = %g s", f, p.comm.(f), p.comm.maxDelay);
        p.comm.steps.(f) = n;
    end

    p.ctrl = controllerParameters(p);

    % PLL gains and window lengths in steps (pllParameters): kp = 2 zeta wn,
    % ki = wn^2; windows as whole steps, within the fixed buffer sizes of
    % the meter (FreqMeter: 50 steps, RoCoF 1000 steps)
    assert(p.pll.type == 1, "pll.type = %g: the only PLL is the SRF-PLL, pll.type = 1", p.pll.type);
    for g = ["asset", "hppc", "wppc", "sppc", "bessc"]
        q = p.pll.(g);
        wn = 2 * pi * q.fBW;
        q.kp = 2 * q.zeta * wn;
        q.ki = wn^2;
        if g ~= "asset"
            q.Navg = max(1, round(q.Tavg / p.sim.Ts));
            q.Nroc = max(1, round(q.Trocof / p.sim.Ts));
        else
            q.Navg = 1;  q.Nroc = 1;
        end
        q.f0 = p.grid.f0;
        q.Ts = p.sim.Ts;
        q.w0 = 2 * pi * q.f0;          % [rad/s] for f = 1 + dw / w0 (block expressions: no pi)
        q.wlim = 2 * pi * 5;           % [rad/s] frequency limit of the PLL, +-5 Hz
        assert(q.Navg <= 50 && q.Nroc <= 1000, "pll.%s: Tavg must be at most 50 steps, Trocof at most 1000 steps", g);
        p.pll.(g) = q;
    end

    % the asset PLL belongs to the asset's converter control (ap.pll,
    % PLL_asset; EMT tier only), at the converter-control rate
    Tconv = netSolverStep(p);
    pllA = struct();
    for t = ["wt", "pv", "bess"]
        pllA.(t) = p.pll.asset;
        pllA.(t).Ts = Tconv;
    end

    % grid-side converter (converterParameters, EMT tier): current-loop
    % gains and the damping resistor of the LCL filter
    p.conv = converterGains(p.conv);
    % the converter control's measurement filter (converterParameters):
    % y = y[k-1] + aMeas (u - y[k-1]) at the converter-control rate; none
    % (aMeas = 1) when that rate is the asset controller's
    p.conv.aMeas = 1;
    if Tconv < p.sim.Ts, p.conv.aMeas = Tconv / (Tconv + p.conv.Tmeas); end

    % the asset controllers run at the simulation step: set here, after a
    % case may have changed sim.Ts (controllerParameters uses the default);
    % every controller rate must be a multiple of sim.Ts
    for t = ["wt", "pv", "bess"]
        p.ctrl.(t).Ts = p.sim.Ts;
    end
    for c = string(fieldnames(p.ctrl))'
        if ~isstruct(p.ctrl.(c)) || ~isfield(p.ctrl.(c), "Ts"), continue, end
        r = p.ctrl.(c).Ts / p.sim.Ts;
        assert(abs(r - round(r)) < 1e-9, "deriveParameters:rate", ...
            "ctrl.%s.Ts (%g s) must be an integer multiple of sim.Ts (%g s)", c, p.ctrl.(c).Ts, p.sim.Ts);
    end

    % Asset model arguments, one per instance (identical for now)
    % (conv: the converter control of the asset, converterControl)
    p.wt.ap = repmat(struct("ctrl", p.ctrl.wt.par, "gen", p.wt.iec.gen, "pll", pllA.wt, "conv", p.conv), p.wt.N, 1);
    p.pv.ap = repmat(struct("ctrl", p.ctrl.pv.par, "gen", p.pv.wecc.gen, "pll", pllA.pv, "conv", p.conv), p.pv.N, 1);

    Eunit = p.bess.E / p.bess.N;                       % [J] per instance
    p.bess.ap = repmat(struct( ...
        "ctrl", p.ctrl.bess.par, ...
        "gen", p.bess.wecc.gen, ...
        "pll", pllA.bess, ...
        "conv", p.conv, ...
        "SOC0", p.bess.SOC0, ...
        "kSOC", p.ctrl.bess.Pbase / Eunit), ...        % [1/s] dSOC/dt per pu power
        p.bess.N, 1);

    % Grid machine (p.grid.source = "machine", Simscape network): the line
    % to the POC so that the short-circuit power at the POC (with the
    % machine's subtransient reactance) stays SCR * Pmax_poc; initial
    % values; the fault impedance for the dip depth
    p.grid.sm = gridMachine(p.grid);

    % Network solver data (Z matrix etc.), depends on N and ratings
    p.net.solver = networkSolverData(p);
end

function sm = gridMachine(g)
    sm = g.sm;
    sm.S  = g.sys.Ssys;
    Zb = g.Vpoc^2 / sm.S;                                % [ohm] machine base
    Xs = sm.Xddd * Zb;                                   % subtransient reactance [ohm]
    Zsc = g.Vpoc^2 / (g.SCR * g.Pmax_poc);
    Zsc = Zsc * complex(1, g.XR) / sqrt(1 + g.XR^2);
    Zl = Zsc - 1i * Xs;                                  % line: SCR at the POC unchanged
    assert(real(Zl) > 0 && imag(Zl) > 0, "gridMachine: Xddd too large for the SCR");
    sm.Rl = real(Zl);  sm.Ll = imag(Zl) / (2*pi*g.f0);   % [ohm], [H]
    % the line as one pi section (piBlock: per km values, len km, nPar 1)
    len = imag(Zl) / sm.xkm;                             % [km]
    sm.line = struct("R", real(Zl) / len, "X", sm.xkm, "C", sm.ckm, "nPar", 1, "len", len);
    sm.P0 = sm.Pload;  sm.Q0 = sm.Qload;  sm.Vref = sm.V0;
    sm.Efd0 = abs(sm.V0 + 1i * sm.Xd * sm.P0 / sm.V0);  % field voltage [pu], steady state (approx.)
    % three-phase fault at the POC side of the line through Zf = Zsc (1 - d)
    % / d (R-L, the grid's angle): Zf / (Zf + Zsc) = 1 - d, real, so the POC
    % voltage drops in magnitude only (no phase jump); depth 1: a bolted
    % fault (R, L floored at 1 mOhm, 1 uH); faultOn: a dip at all (the
    % fault control's trigger)
    d = g.dip.depth;
    sm.faultOn = double(d > 0);
    if d > 0, Zf = Zsc * (1 - d) / d; else, Zf = Zsc; end
    sm.Rfault = max(1e-3, real(Zf));                         % [ohm]
    sm.Lfault = max(1e-6, imag(Zf) / (2*pi*g.f0));           % [H]
end

function c = converterGains(c)
    % derived values of the grid-side converter (converterParameters): LCL
    % resonance, damping resistor, PI gains of the current loop
    w0 = 2 * pi * 50;
    c.fres = 50 * sqrt((c.L1 + c.L2) / (c.L1 * c.L2 * c.Cf));
    if isnan(c.Rd), c.RdUsed = 1 / (3 * (c.fres / 50) * c.Cf); else, c.RdUsed = c.Rd; end
    aC = 2 * pi * c.fBW;
    c.kp = aC * c.L1 / w0;
    c.ki = aC * c.R1;
end
