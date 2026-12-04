function stopper = liveProgress(mdl, opts)
%LIVEPROGRESS  A line every few seconds while a simulation runs.
%
%   stopper = liveProgress(mdl, TStart=0, TStop=60, Mode="normal", Expected=12)
%   ... sim(in) ...
%   clear stopper            (or let it go out of scope: the timer stops)
%
%   Normal mode: the model's own simulation time (get_param SimulationTime),
%   as Simulink's progress bar, with the time left from the rate so far:
%       t = 13.0 of 30 s (43 %), 0:21 elapsed, about 0:28 left
%   and "compiling" while Simulink compiles the model.
%   Rapid Accelerator: the run is a separate program, its time cannot be
%   read; the line gives the elapsed time against Expected (the duration
%   estimate of Progress), if known.
%   The first line comes after Period seconds, so short runs print nothing.
%   A MATLAB timer runs the callback; it fires during sim in both modes
%   (tested 2026-12-04). Not for parsim (the runs are on workers).

    arguments
        mdl (1,1) string
        opts.TStart (1,1) double = 0
        opts.TStop (1,1) double = NaN
        opts.Mode (1,1) string {mustBeMember(opts.Mode, ["normal", "rapid"])} = "normal"
        opts.Expected (1,1) double = NaN      % [s] expected duration (rapid)
        opts.Period (1,1) double {mustBePositive} = 10
    end
    t0 = tic;
    tm = timer("ExecutionMode", "fixedSpacing", "Period", opts.Period, "StartDelay", opts.Period, ...
        "BusyMode", "drop", "Name", "liveProgress", "TimerFcn", @(tm, ~) report(tm, mdl, opts, t0));
    start(tm);
    stopper = onCleanup(@() stopTimer(tm));
end

function report(tm, mdl, o, t0)
    el = toc(t0);
    try
        if o.Mode == "rapid"
            msg = fmt(el) + " elapsed (Rapid Accelerator)";
            if ~isnan(o.Expected) && o.Expected > el
                msg = msg + ", about " + fmt(o.Expected - el) + " left";
            end
        else
            st = string(get_param(mdl, "SimulationStatus"));
            if st == "running" || st == "paused"
                t = get_param(mdl, "SimulationTime");
                span = o.TStop - o.TStart;
                msg = sprintf("t = %.1f of %g s", t, o.TStop);
                if span > 0 && t > o.TStart
                    frac = min((t - o.TStart) / span, 1);
                    msg = msg + sprintf(" (%d %%)", round(100 * frac));
                end
                msg = msg + ", " + fmt(el) + " elapsed";
                % wall time when the run started (the rate leaves compiling out)
                tRun = tm.UserData;
                if isempty(tRun) || t <= o.TStart + eps, tRun = el;  tm.UserData = tRun; end
                if span > 0 && t > o.TStart && el > tRun
                    rate = (t - o.TStart) / (el - tRun);  % sim s per wall s, since running
                    msg = msg + ", about " + fmt((o.TStop - t) / rate) + " left";
                end
            elseif st == "initializing" || st == "updating" || st == "compiled"
                msg = "compiling, " + fmt(el) + " elapsed";
            else
                return
            end
        end
        fprintf("      %s\n", msg);
    catch
        % model not loaded yet / closing: nothing to show this time
    end
end

function stopTimer(tm)
    if isvalid(tm)
        stop(tm);  delete(tm);
    end
end

function s = fmt(t)
    t = max(round(t), 0);
    if t >= 3600
        s = sprintf("%d:%02d:%02d", floor(t / 3600), floor(mod(t, 3600) / 60), mod(t, 60));
    else
        s = sprintf("%d:%02d", floor(t / 60), mod(t, 60));
    end
end
