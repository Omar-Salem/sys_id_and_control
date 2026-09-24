classdef DcMotorNoiseProfilePolicy < NoiseProfilePolicy
    methods
        function inputLevels = build_input_levels(~, cfg)
        inputLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        inputSpan = signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        inputFractions = [0, 0.30, 0.60, 0.90];
        rawInputLevels = inputLimits(1) + inputFractions * inputSpan;
        inputLevels = signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, ...
            rawInputLevels);
        inputLevels = unique(inputLevels(:), "stable");
        end
    end
end
