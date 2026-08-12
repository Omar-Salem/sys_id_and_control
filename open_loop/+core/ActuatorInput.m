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
        inputLower = double(actuatorCfg.lowerLimit);
        end

        function inputUpper = upper_limit(actuatorCfg)
        inputUpper = double(actuatorCfg.upperLimit);
        end

        function inputValues = cast_actuator_input_values(actuatorCfg, inputValues)
        inputDataType = core.InputDataType.canonical_input_data_type(actuatorCfg.dataType);
        inputValues = double(inputValues(:));

        if any(~isfinite(inputValues))
            error("SYSID:InvalidInputValue", ...
                "Input values must be finite before casting to the firmware command data type.");
        end

        switch inputDataType
            case "uint8"
                inputValues = core.ActuatorInput.cast_integer_input_values(inputValues, 0, double(intmax('uint8')), "uint8");
            case "uint16"
                inputValues = core.ActuatorInput.cast_integer_input_values(inputValues, 0, double(intmax('uint16')), "uint16");
            case "uint32"
                inputValues = core.ActuatorInput.cast_integer_input_values(inputValues, 0, double(intmax('uint32')), "uint32");
            case "int8"
                inputValues = core.ActuatorInput.cast_integer_input_values(inputValues, double(intmin('int8')), double(intmax('int8')), "int8");
            case "int16"
                inputValues = core.ActuatorInput.cast_integer_input_values(inputValues, double(intmin('int16')), double(intmax('int16')), "int16");
            case "int32"
                inputValues = core.ActuatorInput.cast_integer_input_values(inputValues, double(intmin('int32')), double(intmax('int32')), "int32");
            case "single"
                inputValues = single(inputValues);
            case "double"
                inputValues = double(inputValues);
        end

        core.ActuatorInput.enforce_configured_input_range(actuatorCfg, inputValues);
        end
    end

    methods (Static, Access = private)
        function enforce_configured_input_range(actuatorCfg, inputValues)
        lowerLimit = core.ActuatorInput.lower_limit(actuatorCfg);
        upperLimit = core.ActuatorInput.upper_limit(actuatorCfg);
        numericInputValues = double(inputValues(:));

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

        if any(inputValues < lowerLimit) || any(inputValues > upperLimit)
            error("SYSID:InputValueOutsideWireType", ...
                "Input values %.2f -> %.2f cannot be represented as %s.", ...
                min(inputValues), ...
                max(inputValues), ...
                inputDataType);
        end

        switch inputDataType
            case "uint8"
                inputValues = uint8(inputValues);
            case "uint16"
                inputValues = uint16(inputValues);
            case "uint32"
                inputValues = uint32(inputValues);
            case "int8"
                inputValues = int8(inputValues);
            case "int16"
                inputValues = int16(inputValues);
            case "int32"
                inputValues = int32(inputValues);
        end
        end
    end
end
