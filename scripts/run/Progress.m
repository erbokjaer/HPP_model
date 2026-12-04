classdef Progress < handle
%PROGRESS  Progress of the long jobs in the Command Window: building the
%   models, the Rapid Accelerator target, the runs of a case set.
%
%   pr = Progress("Building 13 HPP model(s)", n)   a job of n steps
%   pr = Progress("Rapid Accelerator build", 0)    one step of unknown length
%   pr.step("WT_ctrl")                             the next step starts
%   pr.endStep()                                   the current step ends (optional:
%                                                  time until the next step, such as
%                                                  a Rapid Accelerator build, is
%                                                  then left out of the estimates)
%   pr.done()                                      the job is finished
%   pr = Progress(title, n, Key="...")             estimates kept under Key
%                                                  instead of the title (e.g. with
%                                                  the tier, network and mode, so
%                                                  a normal-mode run does not set
%                                                  the estimate of a rapid one)
%
%   Each step is one line: a bar of the share done, the step, the elapsed
%   time and an estimate of the time left. The estimate comes from the
%   steps done so far, or, before the first step is done (and for a job of
%   one step, such as the Rapid Accelerator build), from the duration of the
%   same job last time. Durations are kept per job title in the Simulink
%   cache folder (hpp_progress.mat).
%
%   Simulink has no progress callback during compilation and code
%   generation; during the Rapid Accelerator build it prints a line per
%   referenced model itself ("###"), and rapidTarget(..., Verbose=true)
%   prints its full build log.

    properties (SetAccess = private)
        Title (1,1) string
        N (1,1) double                 % number of steps (0: unknown)
        K (1,1) double = 0             % steps started
        Last (1,1) double = NaN        % duration of this job last time [s]
        StepEst (1,1) double = NaN     % expected duration of the current step [s] (liveProgress)
        LastStep (1,1) double = NaN    % duration of one step last time [s] (a job of N > 0 steps)
    end
    properties (Access = private)
        T0
        Key (1,1) string               % name of the stored estimates
        Busy (1,1) double = 0          % time in ended steps [s] (endStep)
        KDone (1,1) double = 0         % steps ended with endStep
        TStep                          % tic of the current step
    end

    methods
        function obj = Progress(title, n, opts)
            arguments
                title
                n
                opts.Key (1,1) string = ""
            end
            obj.Title = string(title);  obj.N = n;  obj.T0 = tic;
            obj.Key = opts.Key;  if obj.Key == "", obj.Key = obj.Title; end
            obj.Last = Progress.lastDuration(obj.Key);
            if n > 0, obj.LastStep = Progress.lastDuration(obj.Key + " (per step)"); end
            msg = obj.Title;
            if ~isnan(obj.Last), msg = msg + " (last time " + Progress.fmt(obj.Last) + ")"; end   % the whole job
            fprintf("%s\n", msg);
        end

        function step(obj, label)
            % the next step (label) starts
            if obj.KDone < obj.K, obj.endStep(); end    % no endStep: the step ran until now
            obj.K = obj.K + 1;
            el = toc(obj.T0);
            obj.TStep = tic;
            if obj.N > 0
                % per step: from the steps done (their own time, endStep),
                % else from last time (per step, so a run of fewer cases than
                % last time is estimated right)
                if obj.KDone > 0, obj.StepEst = obj.Busy / obj.KDone; else, obj.StepEst = obj.LastStep; end
                frac = (obj.K - 1) / obj.N;
                if obj.KDone > 0
                    left = obj.StepEst * (obj.N - obj.K + 1);
                else
                    left = obj.LastStep * obj.N;          % NaN without an earlier run
                end
                info = sprintf("step %d of %d, %s elapsed", obj.K, obj.N, Progress.fmt(el));
            else
                frac = 0;  left = obj.Last - el;  obj.StepEst = obj.Last;
                info = Progress.fmt(el) + " elapsed";
            end
            if ~isnan(left) && left > 0, info = info + ", about " + Progress.fmt(left) + " left"; end
            fprintf("  [%s] %s (%s)\n", Progress.barText(frac), string(label), info);
        end

        function endStep(obj)
            % the current step ends; time until the next step is not a step's
            if obj.K == 0 || obj.KDone >= obj.K, return, end
            obj.Busy = obj.Busy + toc(obj.TStep);
            obj.KDone = obj.K;
        end

        function done(obj)
            % finished: keep the duration for next time
            el = toc(obj.T0);
            obj.endStep();
            Progress.saveDuration(obj.Key, el);
            if obj.N > 0 && obj.KDone > 0, Progress.saveDuration(obj.Key + " (per step)", obj.Busy / obj.KDone); end
            fprintf("%s: done in %s\n", obj.Title, Progress.fmt(el));
        end
    end

    methods (Static, Access = private)
        function s = fmt(t)
            t = max(round(t), 0);
            if t >= 3600
                s = sprintf("%d:%02d:%02d", floor(t / 3600), floor(mod(t, 3600) / 60), mod(t, 60));
            else
                s = sprintf("%d:%02d", floor(t / 60), mod(t, 60));
            end
        end

        function s = barText(frac)
            n = round(20 * frac);
            s = string(repmat('#', 1, n)) + string(repmat('-', 1, 20 - n));
        end

        function f = file()
            f = fullfile(Simulink.fileGenControl("get", "CacheFolder"), "hpp_progress.mat");
        end

        function t = lastDuration(title)
            t = NaN;
            try
                S = load(Progress.file(), "D");
                if isKey(S.D, title), t = S.D(title); end
            catch
            end
        end

        function saveDuration(title, t)
            try
                D = dictionary(string.empty, double.empty);
                if isfile(Progress.file())
                    S = load(Progress.file(), "D");  D = S.D;
                end
                D(title) = t;
                save(Progress.file(), "D");
            catch
                % no cache folder or no write access: no estimate next time
            end
        end
    end
end
