classdef (Abstract) IdentificationPolicy
    methods (Abstract)
        profile = plan(obj, cfg, protocol, systemDynamics)
        operatingInputBounds = operating_envelope_limits(obj, cfg, systemDynamics)
    end

    methods
        function extrapolationInputBounds = extrapolation_envelope_limits(~, cfg, ~)
        extrapolationInputBounds = signals.ActuatorInput.configured_input_limits( ...
            cfg.actuators);
        end
    end
end
