classdef (Abstract) DeadzonePolicy
    methods (Abstract)
        profile = discovery_profile(obj, cfg, systemDynamics)
        handle_result(obj, cfg, result)
    end
end
