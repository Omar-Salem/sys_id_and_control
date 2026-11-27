classdef OutputSignalRole
    enumeration
        Operational
        Diagnostic
        Disturbance
        Auxiliary
    end

    methods (Static)
        function role = from_config_value(configValue)
        switch lower(strtrim(string(configValue)))
            case "operational"
                role = config.OutputSignalRole.Operational;
            case "diagnostic"
                role = config.OutputSignalRole.Diagnostic;
            case "disturbance"
                role = config.OutputSignalRole.Disturbance;
            case "auxiliary"
                role = config.OutputSignalRole.Auxiliary;
            otherwise
                error('SYSID:InvalidSignalRole','Unknown configured output signal role: %s.',string(configValue));
        end
        end

        function text = display_text(role)
        text=lower(string(role));
        end
    end
end
