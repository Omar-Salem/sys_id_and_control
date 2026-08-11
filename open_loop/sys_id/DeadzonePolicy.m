classdef (Abstract) DeadzonePolicy
    methods (Abstract)
        profile = discovery_profile(obj, cfg)
        handle_result(obj, cfg, result)
    end
end
