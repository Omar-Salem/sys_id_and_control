classdef AeropendulumRepeatabilityPolicy < RepeatabilityPolicy
    properties (Constant, Access = private)
        HorizonSpanFraction = 0.35
    end

    properties (Access = private)
        HorizonTriggerCommand
    end

    methods
        function obj = AeropendulumRepeatabilityPolicy(horizonTriggerCommand)
        arguments
            horizonTriggerCommand
        end

        obj.HorizonTriggerCommand = core.RunData.convert_to_numeric_scalar( ...
            horizonTriggerCommand);
        end

        function activeInput = active_input(obj, cfg, tSeconds, systemDynamics, sampleRateHz)
        inputLower = core.ActuatorInput.lower_limit(cfg.actuator);
        inputUpper = obj.repeatability_upper_command(cfg, inputLower);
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

    methods (Access = private)
        function inputUpper = repeatability_upper_command(obj, cfg, inputLower)
        horizonTriggerCommand = core.RunData.convert_to_numeric_scalar( ...
            obj.HorizonTriggerCommand);

        if horizonTriggerCommand <= inputLower
            error("Aeropendulum:InvalidHorizonTriggerCommand", ...
                "Aeropendulum horizon trigger %.0f must exceed baseline %.0f.", ...
                horizonTriggerCommand, ...
                inputLower);
        end

        safeSpan = AeropendulumRepeatabilityPolicy.HorizonSpanFraction * ...
            (horizonTriggerCommand - inputLower);
        inputUpper = core.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuator, ...
            inputLower + safeSpan);
        inputUpper = core.RunData.convert_to_numeric_scalar(inputUpper(1));

        if inputUpper > inputLower && inputUpper < horizonTriggerCommand
            return
        end

        error("Aeropendulum:InvalidRepeatabilityCommandRange", ...
            "No repeatability command range found below horizon trigger %.0f.", ...
            horizonTriggerCommand);
        end
    end
end
