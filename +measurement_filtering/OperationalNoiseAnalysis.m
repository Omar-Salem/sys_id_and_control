classdef OperationalNoiseAnalysis
    % Time-local variation between noise-profiling trials, without alignment.
    methods (Static)
        function metrics = measure(responses)
        center = median(responses, 2);
        residual = responses-center;
        spread = 1.4826*mad(responses, 1, 2);
        span = range(center);
        p95 = NaN;
        if all(isfinite(responses), 'all')
            p95 = prctile(spread, 95, Method="inclusive");
        end
        metrics = struct('ResponseSpan', span, 'ResidualP95', p95, ...
            'NoiseRatio', signals.RunData.calculate_safe_ratio(p95, span), ...
            'Residual', residual);
        end
    end
end
