classdef DcMotorNoiseProfilePolicy < NoiseProfilePolicy
    methods
        function inputLevels = build_input_levels(~, cfg)
        inputLimits = core.ActuatorInput.configured_input_limits(cfg.actuator);
        inputSpan = core.ActuatorInput.calculate_actuator_input_span(cfg.actuator);
        inputFractions = [0, 0.30, 0.60, 0.90];
        rawInputLevels = inputLimits(1) + inputFractions * inputSpan;
        inputLevels = core.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuator, ...
            rawInputLevels);
        inputLevels = unique(inputLevels(:), "stable");
        end
    end
end
