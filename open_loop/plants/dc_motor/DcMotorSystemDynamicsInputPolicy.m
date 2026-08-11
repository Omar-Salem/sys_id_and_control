classdef DcMotorSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function stepCommand = step_command(~, cfg, ~, ~)
        stepCommand = cfg.actuator.upperLimit;
        end
    end
end
