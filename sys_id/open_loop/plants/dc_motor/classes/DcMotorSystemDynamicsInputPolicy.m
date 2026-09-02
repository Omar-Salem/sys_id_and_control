classdef DcMotorSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, ~)
        baselineCommand = 0;
        end

        function stepCommand = step_command(~, cfg, ~, ~)
        maximumInputFraction = 0.90;
        inputSpan = core.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        stepCommand = core.ActuatorInput.lower_limit(cfg.actuators) + ...
            maximumInputFraction * inputSpan;
        stepCommand = core.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, ...
            stepCommand);
        end
    end
end
