classdef TwoToneInput
    methods (Static)
        function frequencies = frequencies(bandwidthHz, sampleRateHz)
        frequencies = [min(max(.10, .25*bandwidthHz), .20*sampleRateHz), ...
            min(max(.25, .70*bandwidthHz), .35*sampleRateHz)];
        end

        function activeInput = bounded(cfg, tSeconds, frequencyReferenceHz, sampleRateHz, inputLower, inputUpper)
        if inputUpper <= inputLower
            error("Signals:InvalidCommandRange", ...
                "Two-tone input upper limit must exceed the lower limit.");
        end

        inputCenter = 0.5 * (inputLower + inputUpper);
        inputAmplitude = 0.5 * (inputUpper - inputLower);
        frequencies = signals.TwoToneInput.frequencies(frequencyReferenceHz, sampleRateHz);
        firstFrequencyHz = frequencies(1);
        secondFrequencyHz = frequencies(2);
        shape = 0.65 * sin(2 * pi * firstFrequencyHz * tSeconds) + ...
            0.35 * sin(2 * pi * secondFrequencyHz * tSeconds + pi / 4);
        shapeMinimum = min(shape);
        shapeSpan = max(shape) - shapeMinimum;

        if ~isfinite(shapeSpan) || shapeSpan <= 0
            error("Signals:InvalidCommandShape", ...
                "Two-tone command shape must have positive finite span.");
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
