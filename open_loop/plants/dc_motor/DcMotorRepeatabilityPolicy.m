classdef DcMotorRepeatabilityPolicy < RepeatabilityPolicy
    methods
        function activeInput = active_input(~, cfg, tSeconds, systemDynamics, sampleRateHz)
        inputLower = double(cfg.actuator.lowerLimit);
        inputUpper = double(cfg.actuator.upperLimit);
        inputCenter = 0.5 * (inputLower + inputUpper);
        inputAmplitude = 0.5 * (inputUpper - inputLower);
        usefulBandwidthHz = systemDynamics.BandwidthHz;
        firstFrequencyHz = min(max(0.10, 0.25 * usefulBandwidthHz), 0.20 * sampleRateHz);
        secondFrequencyHz = min(max(0.25, 0.70 * usefulBandwidthHz), 0.35 * sampleRateHz);
        shape = 0.65 * sin(2 * pi * firstFrequencyHz * tSeconds) + ...
            0.35 * sin(2 * pi * secondFrequencyHz * tSeconds + pi / 4);
        shapeMinimum = min(shape);
        shapeSpan = max(shape) - shapeMinimum;

        if ~isfinite(shapeSpan) || shapeSpan <= 0
            error("Repeatability:InvalidCommandShape", ...
                "Repeatability command shape must have positive finite span.");
        end

        shape = 2 * (shape - shapeMinimum) / shapeSpan - 1;
        rawInput = inputCenter + inputAmplitude * shape;
        rawInput = min(max(rawInput, inputLower), inputUpper);
        activeInput = core.ActuatorInput.cast_actuator_input_values(cfg.actuator, rawInput);
        end

        function resetCommand = reset_command(~, cfg)
        resetCommand = cfg.actuator.lowerLimit;
        end
    end
end
