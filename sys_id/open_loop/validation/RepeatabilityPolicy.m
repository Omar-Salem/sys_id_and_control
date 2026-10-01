classdef (Abstract) RepeatabilityPolicy
    methods (Abstract)
        activeInput = active_input(obj, cfg, tSeconds, systemDynamics, sampleRateHz)
        resetCommand = reset_command(obj, cfg)
        name = profile_name(obj)
        description = profile_description(obj)
    end

    methods (Access = protected)
        function activeInput = bounded_two_tone_input(~, ...
                cfg, tSeconds, systemDynamics, sampleRateHz, inputLower, inputUpper)
        if inputUpper <= inputLower
            error("Repeatability:InvalidCommandRange", ...
                "Repeatability input upper limit must exceed the lower limit.");
        end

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
        activeInput = signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, ...
            rawInput);
        end
    end
end
