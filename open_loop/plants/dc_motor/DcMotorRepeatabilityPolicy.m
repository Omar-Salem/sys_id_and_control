classdef DcMotorRepeatabilityPolicy < RepeatabilityPolicy
    methods
        function activeInput = active_input(obj, cfg, tSeconds, systemDynamics, sampleRateHz)
        inputLimits = core.ActuatorInput.configured_input_limits(cfg.actuator);
        inputLower = inputLimits(1);
        inputUpper = inputLimits(2);
        activeInput = obj.bounded_two_tone_input( ...
            cfg, ...
            tSeconds, ...
            systemDynamics, ...
            sampleRateHz, ...
            inputLower, ...
            inputUpper);
        end

        function resetCommand = reset_command(~, cfg)
        resetCommand = cfg.actuator.lowerLimit;
        end
    end
end
