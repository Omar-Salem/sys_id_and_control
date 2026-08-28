classdef ActuatorInput
    methods (Static)
        function inputSpan = calculate_actuator_input_span(actuatorCfg)
        inputLimits = core.ActuatorInput.configured_input_limits(actuatorCfg);
        inputSpan = inputLimits(2) - inputLimits(1);
        end

        function inputLimits = configured_input_limits(actuatorCfg)
        inputLimits = [ ...
            core.ActuatorInput.lower_limit(actuatorCfg), ...
            core.ActuatorInput.upper_limit(actuatorCfg)];
        end

        function inputLower = lower_limit(actuatorCfg)
        inputLower = actuatorCfg.lowerLimit;
        end

        function inputUpper = upper_limit(actuatorCfg)
        inputUpper = actuatorCfg.upperLimit;
        end

        function inputValues = cast_actuator_input_values(actuatorCfg, inputValues)
        inputDataType = core.InputDataType.canonical_input_data_type(actuatorCfg.dataType);

        if any(~isfinite(inputValues(:)))
            error("SYSID:InvalidInputValue", ...
                "Input values must be finite before casting to the firmware command data type.");
        end

        switch inputDataType
            case "uint8"
                inputValues = core.ActuatorInput.cast_integer_input_values( ...
                    inputValues, 0, 255, "uint8");
            case "uint16"
                inputValues = core.ActuatorInput.cast_integer_input_values( ...
                    inputValues, 0, 65535, "uint16");
            case "uint32"
                inputValues = core.ActuatorInput.cast_integer_input_values( ...
                    inputValues, 0, 4294967295, "uint32");
            case "int8"
                inputValues = core.ActuatorInput.cast_integer_input_values( ...
                    inputValues, ...
                    -128, ...
                    127, ...
                    "int8");
            case "int16"
                inputValues = core.ActuatorInput.cast_integer_input_values( ...
                    inputValues, ...
                    -32768, ...
                    32767, ...
                    "int16");
            case "int32"
                inputValues = core.ActuatorInput.cast_integer_input_values( ...
                    inputValues, ...
                    -2147483648, ...
                    2147483647, ...
                    "int32");
            case "single"
                inputValues = cast(single(inputValues), "double");
        end

        core.ActuatorInput.enforce_configured_input_range(actuatorCfg, inputValues);
        end
    end

    methods (Static, Access = private)
        function enforce_configured_input_range(actuatorCfg, inputValues)
        lowerLimit = core.ActuatorInput.lower_limit(actuatorCfg);
        upperLimit = core.ActuatorInput.upper_limit(actuatorCfg);
        numericInputValues = inputValues(:);

        if any(numericInputValues < lowerLimit) || any(numericInputValues > upperLimit)
            error("SYSID:InputValueOutsideConfiguredRange", ...
                "Input values %.2f -> %.2f exceed configured actuator limits %.2f -> %.2f.", ...
                min(numericInputValues), ...
                max(numericInputValues), ...
                lowerLimit, ...
                upperLimit);
        end
        end

        function inputValues = cast_integer_input_values( ...
            inputValues, lowerLimit, upperLimit, inputDataType)
        inputValues = round(inputValues);
        numericInputValues = inputValues(:);

        if any(numericInputValues < lowerLimit) || any(numericInputValues > upperLimit)
            error("SYSID:InputValueOutsideWireType", ...
                "Input values %.2f -> %.2f cannot be represented as %s.", ...
                min(numericInputValues), ...
                max(numericInputValues), ...
                inputDataType);
        end

        end
    end
end
