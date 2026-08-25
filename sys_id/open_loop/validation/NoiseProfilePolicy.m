classdef (Abstract) NoiseProfilePolicy
    methods (Abstract)
        inputLevels = build_input_levels(obj, cfg)
    end
end
