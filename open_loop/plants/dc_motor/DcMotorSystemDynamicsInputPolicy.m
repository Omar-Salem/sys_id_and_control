classdef DcMotorSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function [stepCommand, stepMetadata] = step_command(~, cfg, ~, ~, ~)
        stepCommand = cfg.actuator.upperLimit;
        stepMetadata = struct( ...
            "Method", "actuator upper limit");
        end
    end
end
