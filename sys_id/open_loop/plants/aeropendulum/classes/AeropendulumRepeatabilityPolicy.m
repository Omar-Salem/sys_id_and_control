classdef AeropendulumRepeatabilityPolicy < RepeatabilityPolicy
    properties (Access = private)
        HorizonTriggerCommand
    end

    methods
        function obj = AeropendulumRepeatabilityPolicy(horizonTriggerCommand)
        arguments
            horizonTriggerCommand
        end

        obj.HorizonTriggerCommand = horizonTriggerCommand;
        end

        function activeInput = active_input(obj, cfg, tSeconds, systemDynamics, sampleRateHz)
        inputBounds = AeropendulumCommandEnvelope.operating_bounds( ...
            cfg, ...
            systemDynamics, ...
            obj.HorizonTriggerCommand);
        activeInput = obj.bounded_two_tone_input( ...
            cfg, ...
            tSeconds, ...
            systemDynamics, ...
            sampleRateHz, ...
            inputBounds(1), ...
            inputBounds(2));
        end

        function resetCommand = reset_command(~, cfg)
        resetCommand = cfg.actuator.lowerLimit;
        end
    end
end
