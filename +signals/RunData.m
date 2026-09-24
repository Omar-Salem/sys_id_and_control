classdef RunData
    methods (Static)
        function tSeconds = elapsed_time_seconds(tRaw)
        tRaw = tRaw(:);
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

        function output = primary_output(rawRun)
        outputMatrix = rawRun.y;
        if isvector(outputMatrix)
            output = outputMatrix(:);
            return
        end

        output = outputMatrix(:, 1);
        end
    end
end
