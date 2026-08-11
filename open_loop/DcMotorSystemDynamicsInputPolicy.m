
classdef DcMotorSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function stepCommand = step_command(~, cfg, ~)
        stepCommand = cfg.actuator.upperLimit;
        end

        % TODO: Make the step baseline an explicit rest-command config value. The
% actuator lower limit is not necessarily the physical rest command.
    end
end
