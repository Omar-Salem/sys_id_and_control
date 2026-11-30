classdef (Abstract) RepeatabilityPolicy
    methods (Abstract)
        output = prepare_output(obj, output)
        activeInput = active_input(obj, cfg, tSeconds, timing, sampleRateHz)
        resetCommand = reset_command(obj, cfg)
        name = profile_name(obj)
        description = profile_description(obj)
    end

    methods (Access = protected)
        function activeInput = bounded_two_tone_input(~, ...
                cfg, tSeconds, timing, sampleRateHz, inputLower, inputUpper)
        activeInput = signals.TwoToneInput.bounded( ...
            cfg, tSeconds, timing.FrequencyReferenceHz, sampleRateHz, inputLower, inputUpper);
        end
    end
end
