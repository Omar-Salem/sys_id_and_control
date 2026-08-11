classdef (Abstract) IdentificationPolicy
    methods (Abstract)
        operatingInputBounds = operating_envelope_limits(obj, cfg)
    end
end
