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

        function criterion = information_criterion(model, criterionName)
        try
            criterion = aic(model, char(criterionName));
        catch
            criterion = nan;
        end
        end

        function candidateRows = assign_ranking_scores(candidateRows)
        if isempty(candidateRows)
            return
        end

        fitScores = [candidateRows.fitScore].';
        aicValues = [candidateRows.aic].';
        bicValues = [candidateRows.bic].';
        fitQuality = ModelFitMetrics.rank_quality(fitScores, false);
        aicQuality = ModelFitMetrics.rank_quality(aicValues, true);
        bicQuality = ModelFitMetrics.rank_quality(bicValues, true);
        rankingScores = 100 * ( ...
            0.50 * fitQuality + 0.25 * aicQuality + 0.25 * bicQuality);

        for candidateIndex = 1:numel(candidateRows)
            candidateRows(candidateIndex).score = rankingScores(candidateIndex);
        end
        end
    end

    methods (Static, Access = private)
        function quality = rank_quality(values, lowerIsBetter)
        values = values(:);
        quality = 0.5 * ones(size(values));
        finiteValues = values(isfinite(values));
        finiteCount = numel(finiteValues);
        if finiteCount < 2
            return
        end

        finiteQuality = zeros(finiteCount, 1);
        for valueIndex = 1:finiteCount
            if lowerIsBetter
                betterCount = sum(finiteValues < finiteValues(valueIndex));
            else
                betterCount = sum(finiteValues > finiteValues(valueIndex));
            end
            tieCount = sum(finiteValues == finiteValues(valueIndex));
            averageRank = betterCount + (tieCount + 1) / 2;
            finiteQuality(valueIndex) = ...
                1 - (averageRank - 1) / (finiteCount - 1);
        end
        quality(isfinite(values)) = finiteQuality;
        end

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
