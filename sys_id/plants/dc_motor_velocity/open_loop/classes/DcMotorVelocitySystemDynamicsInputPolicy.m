classdef DcMotorVelocitySystemDynamicsInputPolicy
    methods
        function plan = plan(~, cfg, ~)
        maximumInputFraction = 0.90;
        inputSpan = signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        stepCommand = signals.ActuatorInput.lower_limit(cfg.actuators) + ...
            maximumInputFraction * inputSpan;
        stepCommand = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, stepCommand);
        plan = SystemDynamicsPlanner.step_plan(cfg, 0, stepCommand);
        end
    end
end
