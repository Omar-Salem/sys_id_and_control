classdef RunData
    methods (Static)
        function values = convert_to_numeric_column(values)
        values = cast(values(:), "double");
        end

        function values = convert_to_numeric_row(values)
        values = cast(values(:).', "double");
        end

        function value = convert_to_numeric_scalar(value)
        value = cast(value, "double");
        end

        function tSeconds = elapsed_time_seconds(tRaw)
        tRaw = core.RunData.convert_to_numeric_column(tRaw);
        if isempty(tRaw)
            error("SYSID:EmptyTimestampVector", ...
                "Hardware run returned no timestamp samples.");
        end

        tSeconds = (tRaw - tRaw(1)) * 1e-6;
        end

        function ratio = calculate_safe_ratio(numerator, denominator)
        ratio = nan(size(numerator));
        validMask = isfinite(numerator) & isfinite(denominator) & denominator ~= 0;
        ratio(validMask) = numerator(validMask) ./ denominator(validMask);
        end
    end
end
