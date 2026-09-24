classdef ModelFitMetrics
    methods (Static)
        function [fit, worstResidualLag, fitValues] = evaluate(data, model)
        [~, fitOutput] = compare(data, model);
        if iscell(fitOutput)
            fitValues = cell2mat(fitOutput(:));
        else
            fitValues = fitOutput(:);
        end
        fitValues = fitValues(isfinite(fitValues));
        if isempty(fitValues)
            error("SYSID:EmptyModelFit", ...
                "Model validation returned no finite fit values.");
        end
        fit = min(fitValues);
        worstResidualLag = ModelFitMetrics.worst_lag_one_correlation( ...
            resid(data, model));
        end

        function score = score(validationFit, extrapolationFit, ...
                validationLag, extrapolationLag)
        score = min(validationFit, extrapolationFit) - ...
            10 * max(validationLag, extrapolationLag);
        end
    end

    methods (Static, Access = private)
        function worstLag = worst_lag_one_correlation(residualData)
        experiments = residualData.OutputData;
        if ~iscell(experiments)
            experiments = {experiments};
        end
        worstLag = 0;
        for experimentIndex = 1:numel(experiments)
            residual = experiments{experimentIndex};
            if isvector(residual)
                residual = residual(:);
            end
            for outputIndex = 1:size(residual, 2)
                values = residual(:, outputIndex);
                if numel(values) < 2
                    continue
                end
                correlation = corrcoef(values(1:end - 1), values(2:end));
                if numel(correlation) == 4 && isfinite(correlation(1, 2))
                    worstLag = max(worstLag, abs(correlation(1, 2)));
                end
            end
        end
        end
    end
end
