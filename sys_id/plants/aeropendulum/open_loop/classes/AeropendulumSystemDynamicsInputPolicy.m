classdef AeropendulumSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    properties (Access = private)
        StepCommandUs
    end

    methods
        function obj = AeropendulumSystemDynamicsInputPolicy(stepCommandUs)
        if isnumeric(stepCommandUs) && isscalar(stepCommandUs) && ...
                isfinite(stepCommandUs)
            obj.StepCommandUs = double(stepCommandUs);
            return
        end

        error("AeropendulumStep:InvalidStepCommand", ...
            "The preselected aeropendulum step command must be a finite scalar.");
        end

        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = signals.ActuatorInput.lower_limit(cfg.actuators);
        end

        function stepCommand = step_command(obj, cfg, ~, ~)
        stepCommand = signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, ...
            obj.StepCommandUs);
        end
    end
end
