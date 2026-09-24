classdef DcMotorIdentificationPolicy < IdentificationPolicy
    methods
        function operatingInputBounds = operating_envelope_limits(~, cfg, ~)
        inputLower = signals.ActuatorInput.lower_limit(cfg.actuators);
        inputSpan = signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        operatingInputBounds = [ ...
            inputLower + 0.25 * inputSpan, ...
            inputLower + 0.85 * inputSpan];
        end
    end
end
