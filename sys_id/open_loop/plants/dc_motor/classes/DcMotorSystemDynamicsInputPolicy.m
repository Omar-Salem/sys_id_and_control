classdef DcMotorSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, ~)
        baselineCommand = 0;
        end

        function stepCommand = step_command(~, cfg, ~, ~)
        stepCommand = cfg.actuator.upperLimit;
        end
    end
end
