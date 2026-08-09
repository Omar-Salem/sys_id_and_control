classdef CommandDataType
    methods (Static)
        function commandDataType = canonical_command_data_type(commandDataType)
        commandDataType = lower(string(commandDataType));

        switch commandDataType
            case {"uint8", "uint16", "uint32", "int8", "int16", "int32", "single", "double"}
                return
            case {"float", "float32"}
                commandDataType = "single";
                return
        end

        error("SYSID:UnsupportedCommandDataType", ...
            "Unsupported command data type '%s'.", ...
            commandDataType);
        end

        function byteCount = command_data_type_byte_count(commandDataType)
        switch string(commandDataType)
            case {"uint8", "int8"}
                byteCount = 1;
            case {"uint16", "int16"}
                byteCount = 2;
            case {"uint32", "int32", "single"}
                byteCount = 4;
            case "double"
                byteCount = 8;
        end
        end
    end
end
