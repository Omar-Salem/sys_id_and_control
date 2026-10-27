classdef (Abstract) IdentificationPolicy
    methods (Abstract)
        operatingInputBounds = operating_envelope_limits(obj, cfg, systemDynamics)
    end

    methods
        function profile = prepare_profile(~,profile,~,~)
        % Optional experiment shaping; the default preserves shared profiles.
        end

        function extrapolationInputBounds = extrapolation_envelope_limits(~, cfg, ~)
        extrapolationInputBounds = signals.ActuatorInput.configured_input_limits( ...
            cfg.actuators);
        end
    end
end
