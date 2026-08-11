classdef (Abstract) SystemDynamicsInputPolicy
    methods (Abstract)
        baselineCommand = baseline_command(obj, cfg)
        stepCommand = step_command(obj, cfg, baselineCommand)
    end
end
