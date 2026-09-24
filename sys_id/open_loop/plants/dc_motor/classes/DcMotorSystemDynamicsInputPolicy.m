classdef DcMotorSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, ~)
        baselineCommand = 0;
        end

        function stepCommand = step_command(~, cfg, ~, ~)
        maximumInputFraction = 0.90;
        inputSpan = signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        stepCommand = signals.ActuatorInput.lower_limit(cfg.actuators) + ...
            maximumInputFraction * inputSpan;
        stepCommand = signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, ...
            stepCommand);
        end
    end
end
