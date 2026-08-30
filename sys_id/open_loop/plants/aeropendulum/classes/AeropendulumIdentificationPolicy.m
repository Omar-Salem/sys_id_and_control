classdef AeropendulumIdentificationPolicy < IdentificationPolicy
    properties (Access = private)
        CommandLimit
    end

    methods
        function obj = AeropendulumIdentificationPolicy(commandLimit)
        arguments
            commandLimit
        end

        obj.CommandLimit = commandLimit;
        end

        function operatingInputBounds = operating_envelope_limits( ...
                obj, cfg, systemDynamics)
        operatingInputBounds = AeropendulumCommandEnvelope.operating_bounds( ...
            cfg, ...
            systemDynamics, ...
            obj.CommandLimit);
        end

        function extrapolationInputBounds = extrapolation_envelope_limits( ...
                obj, cfg, systemDynamics)
        extrapolationInputBounds = AeropendulumCommandEnvelope.extrapolation_bounds( ...
            cfg, ...
            systemDynamics, ...
            obj.CommandLimit);
        end
    end
end
