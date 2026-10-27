classdef AeropendulumIdentificationPolicy < IdentificationPolicy
    methods
        function bounds = operating_envelope_limits(~, cfg, ~)
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        bounds = limits(1) + [.25 .85]*diff(limits);
        end
    end
end
