classdef (Abstract, HandleCompatible) DeadzonePolicy
    properties (Constant)
        RepeatCount = 5
        ConfirmationCount = 3
    end
    methods (Abstract)
        profile = discovery_profile(obj, cfg)
        handle_result(obj, cfg, result)
        seconds = recovery_seconds(obj, dynamics)
        gain = response_gain(obj, dynamics)
        output = motion_output(obj, raw, windowSamples)
        cfg = measurement_config(obj, cfg)
    end
end
