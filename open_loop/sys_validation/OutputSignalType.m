classdef OutputSignalType
    enumeration
        Direct
        Differentiated
    end

    methods (Static)
        function signalType = from_config_value(configValue)
        normalizedValue = lower(strtrim(char(configValue)));

        switch normalizedValue
            case 'direct'
                signalType = OutputSignalType.Direct;
            case 'differentiated'
                signalType = OutputSignalType.Differentiated;
            otherwise
                error("SampleRate:InvalidSignalType", ...
                    "Output signalType must be 'direct' or 'differentiated'.");
        end
        end

        function text = display_text(signalType)
        if signalType == OutputSignalType.Direct
            text = 'direct';
            return
        end

        text = 'differentiated';
        end
    end
end
