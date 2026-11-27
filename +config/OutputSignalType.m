classdef OutputSignalType
    enumeration
        Direct
        Differentiated
        Fused
    end

    methods (Static)
        function signalType = from_config_value(configValue)
        switch lower(strtrim(string(configValue)))
            case "direct"
                signalType = config.OutputSignalType.Direct;
            case "differentiated"
                signalType = config.OutputSignalType.Differentiated;
            case "fused"
                signalType = config.OutputSignalType.Fused;
            otherwise
                error('SYSID:InvalidSignalType','Unknown configured output signal type: %s.',string(configValue));
        end
        end

        function text = display_text(signalType)
        text=lower(string(signalType));
        end
    end
end
