classdef NumberText
    methods (Static)
        function text = format_readably(value)
        value = double(value);

        if ~isscalar(value)
            error("Reporting:ExpectedScalarNumber", ...
                "Readable number formatting requires a scalar value.");
        end

        if isfinite(value) && abs(value) < 1e-4
            value = 0;
        end
        text = sprintf("%.4g", value);
        end
    end
end
