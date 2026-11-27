classdef (Abstract) NoiseProfilePolicy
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
    methods (Abstract)
        inputLevels = build_input_levels(obj, cfg)
    end
end
