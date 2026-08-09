classdef ActuatorCommand
    methods (Static)
        function commandSpan = calculate_actuator_command_span(actuatorCfg)
        commandSpan = actuatorCfg.upperLimit - actuatorCfg.lowerLimit;
        end

        function commandValues = cast_actuator_command_values(actuatorCfg, commandValues)
        commandDataType = core.CommandDataType.canonical_command_data_type(actuatorCfg.dataType);
        commandValues = double(commandValues(:));

        if any(~isfinite(commandValues))
            error("SYSID:InvalidCommandValue", ...
                "Command values must be finite before casting to the firmware command data type.");
        end

        switch commandDataType
            case "uint8"
                commandValues = core.ActuatorCommand.cast_integer_command_values(commandValues, 0, double(intmax('uint8')), "uint8");
            case "uint16"
                commandValues = core.ActuatorCommand.cast_integer_command_values(commandValues, 0, double(intmax('uint16')), "uint16");
            case "uint32"
                commandValues = core.ActuatorCommand.cast_integer_command_values(commandValues, 0, double(intmax('uint32')), "uint32");
            case "int8"
                commandValues = core.ActuatorCommand.cast_integer_command_values(commandValues, double(intmin('int8')), double(intmax('int8')), "int8");
            case "int16"
                commandValues = core.ActuatorCommand.cast_integer_command_values(commandValues, double(intmin('int16')), double(intmax('int16')), "int16");
            case "int32"
                commandValues = core.ActuatorCommand.cast_integer_command_values(commandValues, double(intmin('int32')), double(intmax('int32')), "int32");
            case "single"
                commandValues = single(commandValues);
            case "double"
                commandValues = double(commandValues);
        end
        end
    end

    methods (Static, Access = private)
        function commandValues = cast_integer_command_values( ...
            commandValues, lowerLimit, upperLimit, commandDataType)
        commandValues = round(commandValues);

        if any(commandValues < lowerLimit) || any(commandValues > upperLimit)
            error("SYSID:CommandValueOutsideWireType", ...
                "Command values %.2f -> %.2f cannot be represented as %s.", ...
                min(commandValues), ...
                max(commandValues), ...
                commandDataType);
        end

        switch commandDataType
            case "uint8"
                commandValues = uint8(commandValues);
            case "uint16"
                commandValues = uint16(commandValues);
            case "uint32"
                commandValues = uint32(commandValues);
            case "int8"
                commandValues = int8(commandValues);
            case "int16"
                commandValues = int16(commandValues);
            case "int32"
                commandValues = int32(commandValues);
        end
        end
    end
end
