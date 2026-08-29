classdef AeropendulumIdentificationPolicy < IdentificationPolicy
    properties (Access = private)
        HorizonTriggerCommand
    end

    methods
        function obj = AeropendulumIdentificationPolicy(horizonTriggerCommand)
        arguments
            horizonTriggerCommand
        end

        obj.HorizonTriggerCommand = horizonTriggerCommand;
        end

        function operatingInputBounds = operating_envelope_limits( ...
                obj, cfg, systemDynamics)
        operatingInputBounds = AeropendulumCommandEnvelope.operating_bounds( ...
            cfg, ...
            systemDynamics, ...
            obj.HorizonTriggerCommand);
        end

        function extrapolationInputBounds = extrapolation_envelope_limits( ...
                obj, cfg, systemDynamics)
        extrapolationInputBounds = AeropendulumCommandEnvelope.extrapolation_bounds( ...
            cfg, ...
            systemDynamics, ...
            obj.HorizonTriggerCommand);
        end
    end
end
