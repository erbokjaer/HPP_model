function code = emtSolverCode(p)
%EMTSOLVERCODE  Local solver of the Simscape network in EMT mode.
%
%   code = emtSolverCode(p): p.net.emtSolver (1 backward Euler, 2
%   trapezoidal rule, 3 partitioning solver, networkParameters) with the
%   Simscape network in EMT
%   mode; 1 otherwise (phasor mode and the nodal network always use
%   backward Euler or no solver). The variant control variable
%   HPP_emtSolver of the Solver Configuration in HPP.slx (variantVars), and
%   part of compileSignature: each solver has its own Rapid Accelerator
%   target.
    code = p.net.emtSolver;
    if ~any(code == [1 2 3])
        error("emtSolverCode:value", "p.net.emtSolver must be 1 (backward Euler), 2 (trapezoidal) or 3 (partitioning), not %g.", code);
    end
    if simscapeMode(p) ~= 2, code = 1; end
end
