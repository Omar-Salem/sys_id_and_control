classdef (Abstract, HandleCompatible) DeadzonePolicy
    properties (Constant)
        RepeatCount = 5
        ConfirmationCount = 3
    end
    methods (Abstract)
        profile = discovery_profile(obj, cfg)
        handle_result(obj, cfg, result)
    end
end
