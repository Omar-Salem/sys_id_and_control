classdef OperationalNoiseAnalysis
    % Time-local variation between noise-profiling trials, without alignment.
    methods (Static)
        function metrics = measure(responses)
        center = median(responses, 2);
        residual = responses-center;
        spread = signals.robust_standard_deviation(responses, 2);
        span = range(center);
        p95 = NaN;
        worstRunP95=NaN;
        if all(isfinite(responses), 'all')
            p95 = prctile(spread, 95, Method="inclusive");
            worstRunP95=max(prctile(abs(residual),95,1,Method="inclusive"));
        end
        metrics = struct('ResponseSpan', span, 'ResidualP95', p95, ...
            'WorstRunResidualP95',worstRunP95, ...
            'NoiseRatio', signals.RunData.calculate_safe_ratio(max(p95,worstRunP95), span), ...
            'Residual', residual);
        end
    end
end
