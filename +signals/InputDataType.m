classdef InputDataType
    methods (Static)
        function inputDataType = canonical_input_data_type(inputDataType)
        inputDataType = lower(string(inputDataType));

        switch inputDataType
            case {"uint8", "uint16", "uint32", "int8", "int16", "int32", "single", "double"}
                return
            case {"float", "float32"}
                inputDataType = "single";
                return
        end

        error("SYSID:UnsupportedInputDataType", ...
            "Unsupported input data type '%s'.", ...
            inputDataType);
        end

        function byteCount = input_data_type_byte_count(inputDataType)
        switch string(inputDataType)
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
