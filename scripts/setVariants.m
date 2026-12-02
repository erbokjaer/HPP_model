function in = setVariants(in, p, delayCode)
%SETVARIANTS  The variant control variables (variantVars) on a SimulationInput,
%   and the simulation mode of the referenced models (p.sim.refMode, normal
%   and accelerator runs only; Rapid Accelerator compiles everything):
%     "normal"       compiled with HPP at every run's start (no target)
%     "accelerator"  each compiled once into a cached simulation target,
%                    rebuilt when that model changes (a few minutes after an
%                    edit of an asset or controller model); warm runs start
%                    ~3 s faster and simulate ~25 % faster (measured
%                    2026-12-01, results/perf)
%   Set on the SimulationInput only: HPP.slx is not changed.
    for v = variantVars(p, delayCode)
        if v.where == "global"
            in = in.setVariable(v.name, v.value);
        else
            in = in.setVariable(v.name, v.value, "Workspace", v.where);
        end
    end
    if string(p.sim.refMode) == "accelerator"
        for b = refModelBlocks()
            in = in.setBlockParameter(b, "SimulationMode", "Accelerator");
        end
    end
end

function B = refModelBlocks()
    % the Model blocks of HPP (all variant choices), found once per session
    persistent blocks
    if isempty(blocks) || ~bdIsLoaded("HPP")
        load_system("HPP");
        blocks = string(find_system("HPP", "MatchFilter", @Simulink.match.allVariants, "LookUnderMasks", "all", ...
            "FollowLinks", "on", "BlockType", "ModelReference"))';
    end
    B = blocks;
end
