classdef DcMotorIdentificationPolicy < IdentificationPolicy
    methods
        function operatingInputBounds = operating_envelope_limits(~, cfg)
        inputSpan = core.ActuatorInput.calculate_actuator_input_span(cfg.actuator);
        operatingInputBounds = [ ...
            double(cfg.actuator.lowerLimit) + 0.25 * inputSpan, ...
            double(cfg.actuator.lowerLimit) + 0.85 * inputSpan];
        end
    end
end
