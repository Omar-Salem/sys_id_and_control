classdef StatusText
    methods (Static)
        function text = pass_fail(passed)
        if passed
            text = reporting.StatusText.format("PASS");
            return
        end

        text = reporting.StatusText.format("FAIL");
        end

        function text = format(label)
        label = string(label);
        normalizedLabel = upper(strtrim(label));

        if reporting.StatusText.is_failure(normalizedLabel)
            marker = "❌";
        elseif reporting.StatusText.is_marginal(normalizedLabel)
            marker = "⚠️";
        else
            marker = "✅";
        end

        text = marker + " " + label;
        end
    end

    methods (Static, Access = private)
        function tf = is_failure(normalizedLabel)
        tf = contains(normalizedLabel, "FAIL") || ...
            contains(normalizedLabel, "ERROR");
        end

        function tf = is_marginal(normalizedLabel)
        tf = contains(normalizedLabel, "MARGINAL") || ...
            contains(normalizedLabel, "WARN") || ...
            contains(normalizedLabel, "WATCH") || ...
            contains(normalizedLabel, "ADVISORY") || ...
            contains(normalizedLabel, "REVIEW");
        end
    end
end
