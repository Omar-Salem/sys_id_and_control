classdef (Abstract) IdentificationPolicy
    methods (Abstract)
        operatingInputBounds = operating_envelope_limits(obj, cfg, systemDynamics)
    end

    methods
        function extrapolationInputBounds = extrapolation_envelope_limits(~, cfg, ~)
        extrapolationInputBounds = core.ActuatorInput.configured_input_limits( ...
            cfg.actuators);
        end
    end
end
