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
        activeInput = signals.TwoToneInput.bounded( ...
            cfg, tSeconds, systemDynamics, sampleRateHz, inputLower, inputUpper);
        end
    end
end
