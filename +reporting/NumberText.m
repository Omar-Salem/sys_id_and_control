classdef NumberText
    methods (Static)
        function text = format_readably(value)
        value = double(value);

        if ~isscalar(value)
            error("Reporting:ExpectedScalarNumber", ...
                "Readable number formatting requires a scalar value.");
        end

        if ~isfinite(value) || value == 0 || abs(value) >= 1e-4
            text = sprintf("%.4g", value);
            return
        end

        decimalPlaces = 3 - floor(log10(abs(value)));
        formatSpec = sprintf("%%.%df", decimalPlaces);
        text = sprintf(formatSpec, value);
        end
    end
end
