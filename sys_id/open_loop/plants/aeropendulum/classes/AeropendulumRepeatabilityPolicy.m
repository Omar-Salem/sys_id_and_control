classdef AeropendulumRepeatabilityPolicy < RepeatabilityPolicy
    properties (Access = private)
        CommandLimit
    end

    methods
        function obj = AeropendulumRepeatabilityPolicy(commandLimit)
        arguments
            commandLimit
        end

        obj.CommandLimit = commandLimit;
        end

        function activeInput = active_input(obj, cfg, tSeconds, systemDynamics, sampleRateHz)
        inputBounds = AeropendulumCommandEnvelope.operating_bounds( ...
            cfg, ...
            systemDynamics, ...
            obj.CommandLimit);
        activeInput = obj.bounded_two_tone_input( ...
            cfg, ...
            tSeconds, ...
            systemDynamics, ...
            sampleRateHz, ...
            inputBounds(1), ...
            inputBounds(2));
        end

        function resetCommand = reset_command(~, cfg)
        resetCommand = core.SignalConfig.primary_input_lower_limit(cfg);
        end
    end
end
