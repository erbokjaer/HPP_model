function ok = startupCheck(out, p, label)
%STARTUPCHECK  Warn when a run's start-up ends too early (runCase, runSweep).
%
%   ok = startupCheck(out, p, label) for a Simulink.SimulationOutput out and
%   the run's parameters p. Until p.grid.sys.tStartupEnd the HPPC's ramp
%   limit is off (every run), and with the swing equation (grid.sys.swing
%   = 1) or the grid machine (grid.source = 2, Simscape network) the grid
%   frequency is held while the HPP ramps up; there the balance is frozen.
%   One warning (ID runCase:startupEndEarly, one line) if
%     - a TSO set-point step (Pstep.t0) comes before tStartupEnd (it is
%       not ramped), or with the swing equation or the grid machine:
%     - the HPP is still moving at tStartupEnd: P_poc differs by more than
%       0.5 % of Pmax_poc from its value there within 0.25 s before (what
%       it changes after the freeze makes the frequency drift), or
%     - an event (dist.t0, sm.step.t0, dip.t0) comes before tStartupEnd
%       (the start-up balance partly cancels it).
%   Switch it off with warning("off", "runCase:startupEndEarly").
%   ok: false if it warned.

    ok = true;
    g = p.grid;
    machine = g.source == 2 && string(p.net.solverType) == "simscape";
    gridSU = g.sys.swing == 1 || machine;              % the grid's start-up acts too
    tSE = g.sys.tStartupEnd;  Tstop = p.sim.Tstop;
    why = strings(0);

    % events before the end of the start-up (and inside the run)
    ev = ["Pstep.t0", g.Pstep.t0, g.Pstep.dP ~= 0];   % HPPC: not ramped in the start-up
    if gridSU
        ev = [ev; "dist.t0", g.sys.dist.t0, g.sys.dist.dP ~= 0
                  "dip.t0", g.dip.t0, g.dip.depth > 0];
    end
    if machine
        ev = [ev; "sm.step.t0", g.sm.step.t0, g.sm.step.dP ~= 0 || g.sm.step.dQ ~= 0];
    end
    for k = 1:size(ev, 1)
        t0 = double(ev(k, 2));
        if ev(k, 3) == "true" && t0 < tSE && t0 < Tstop
            why(end + 1) = sprintf("%s %g s before it", ev(k, 1), t0);   %#ok<AGROW>
        end
    end

    % HPP still moving at the end of the start-up: P_poc changed by more
    % than tol in the last Tw before it (what the HPP changes after the
    % freeze moves the frequency; with the frozen offset the turbine needs
    % no extra time)
    Tw = 0.25;                                                  % [s]
    if gridSU && tSE < Tstop
        [t, P] = resultSignal(out, "P_poc");
        if ~isempty(t) && t(1) < tSE
            P = P(:, 1);  k = t >= max(t(1), tSE - Tw) & t <= tSE;
            tol = 0.005 * g.Pmax_poc / 1e6;                     % [MW]
            Pe = P(find(k, 1, "last"));
            moved = find(t <= tSE & abs(P - Pe) > tol, 1, "last");
            if ~isempty(moved) && t(moved) >= tSE - Tw
                why(end + 1) = sprintf("HPP still moving (P_poc changed %.1f MW in the last %.2f s)", ...
                    max(P(k)) - min(P(k)), tSE - t(find(k, 1)));   %#ok<AGROW>
            end
        end
    end

    if isempty(why), return, end
    ok = false;
    warning("runCase:startupEndEarly", "%s: start-up ends early (tStartupEnd %g s): %s; expect a frequency drift " + ...
        "or a weaker event. Set grid.sys.tStartupEnd later.", label, tSE, strjoin(why, ", "));
end
