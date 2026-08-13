classdef AeropendulumIdentificationPolicy < IdentificationPolicy
    properties (Constant, Access = private)
        OperatingHorizonSpanFraction = 0.35
        ExtrapolationHorizonSpanFraction = 0.70
    end

    properties (Access = private)
        HorizonTriggerCommand
    end

    methods
        function obj = AeropendulumIdentificationPolicy(horizonTriggerCommand)
        arguments
            horizonTriggerCommand
        end

        obj.HorizonTriggerCommand = core.RunData.convert_to_numeric_scalar( ...
            horizonTriggerCommand);
        end

        function operatingInputBounds = operating_envelope_limits(obj, cfg)
        operatingInputBounds = obj.horizon_bounded_limits( ...
            cfg, ...
            AeropendulumIdentificationPolicy.OperatingHorizonSpanFraction);
        end

        function extrapolationInputBounds = extrapolation_envelope_limits(obj, cfg)
        extrapolationInputBounds = obj.horizon_bounded_limits( ...
            cfg, ...
            AeropendulumIdentificationPolicy.ExtrapolationHorizonSpanFraction);
        end
    end

    methods (Access = private)
        function inputBounds = horizon_bounded_limits(obj, cfg, horizonSpanFraction)
        inputLower = core.ActuatorInput.lower_limit(cfg.actuator);
        horizonTriggerCommand = core.RunData.convert_to_numeric_scalar( ...
            obj.HorizonTriggerCommand);

        if horizonTriggerCommand <= inputLower
            error("Aeropendulum:InvalidHorizonTriggerCommand", ...
                "Aeropendulum horizon trigger %.0f must exceed baseline %.0f.", ...
                horizonTriggerCommand, ...
                inputLower);
        end

        inputUpper = inputLower + horizonSpanFraction * ...
            (horizonTriggerCommand - inputLower);
        inputBounds = core.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuator, ...
            [inputLower, inputUpper]);
        inputBounds = core.RunData.convert_to_numeric_row(inputBounds);

        if inputBounds(2) > inputBounds(1) && ...
                inputBounds(2) < horizonTriggerCommand
            return
        end

        error("Aeropendulum:InvalidIdentificationInputBounds", ...
            "No identification input range found below horizon trigger %.0f.", ...
            horizonTriggerCommand);
        end
    end
end
