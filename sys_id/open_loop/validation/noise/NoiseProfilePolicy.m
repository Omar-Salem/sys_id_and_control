classdef NoiseProfilePolicy
    properties (Constant)
        MinimumWindowSamples = 8
        MinimumWindowCycles = 3
    end
    methods (Static)
        function count = window_sample_count(sampleRateHz, bandHz)
        count = max(NoiseProfilePolicy.MinimumWindowSamples, ...
            ceil(NoiseProfilePolicy.MinimumWindowCycles * sampleRateHz / bandHz));
        end
    end
    methods
        function inputLevels = build_input_levels(~,cfg)
        inputLimits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        inputSpan=signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        inputFractions=[0,0.30,0.60,0.90];
        inputLevels=unique(signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators,inputLimits(1)+inputFractions*inputSpan),'stable');
        inputLevels=inputLevels(:);
        end
    end
end
