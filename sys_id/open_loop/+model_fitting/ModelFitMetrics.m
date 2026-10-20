classdef ModelFitMetrics
    methods (Static)
        function metrics = evaluate_dataset(data, model, comparisonOptions)
        [~, fitOutput] = compare(data, model, Inf, comparisonOptions);
        fitByExperiment = model_fitting.ModelFitMetrics.fit_by_experiment(fitOutput);
        nrmseByExperiment = 1 - fitByExperiment / 100;
        experimentCount = numel(nrmseByExperiment);
        nrmseStandardError = 0;
        if experimentCount > 1 && all(isfinite(nrmseByExperiment))
            nrmseStandardError = std(nrmseByExperiment, 0) / sqrt(experimentCount);
        end

        metrics = struct( ...
            "Available", true, ...
            "FailureReason", "", ...
            "FitPercentByExperiment", fitByExperiment, ...
            "MinimumFitPercent", min(fitByExperiment), ...
            "MeanFitPercent", mean(fitByExperiment), ...
            "NrmseByExperiment", nrmseByExperiment, ...
            "MeanNrmse", mean(nrmseByExperiment), ...
            "NrmseStandardError", nrmseStandardError);
        end

        function metrics = unavailable_dataset_metrics(failureReason)
        metrics = struct( ...
            "Available", false, ...
            "FailureReason", string(failureReason), ...
            "FitPercentByExperiment", nan, ...
            "MinimumFitPercent", nan, ...
            "MeanFitPercent", nan, ...
            "NrmseByExperiment", nan, ...
            "MeanNrmse", nan, ...
            "NrmseStandardError", nan);
        end

        function diagnostics = residual_diagnostics(data, model, maximumLag)
        autocorrelationValues = zeros(0, 1);
        autocorrelationSampleCounts = zeros(0, 1);
        crossCorrelationValues = zeros(0, 1);
        crossCorrelationSampleCounts = zeros(0, 1);
        normalizedResidualBias = zeros(0, 1);
        experimentCount = numel(data.OutputData);
        if ~iscell(data.OutputData)
            experimentCount = 1;
        end

        options = residOptions( ...
            "MaxLag", maximumLag, "InitialCondition", "z");
        for experimentIndex = 1:experimentCount
            experimentData = getexp(data, experimentIndex);
            sampleCount = size(experimentData.OutputData, 1);
            outputCount = numel(experimentData.OutputName);
            inputCount = numel(experimentData.InputName);
            [residualData, correlations] = resid(experimentData, model, options);
            residualValues = residualData.OutputData;
            for outputIndex = 1:outputCount
                residualSignal = residualValues(:, outputIndex);
                measuredOutput = experimentData.OutputData(:, outputIndex);
                outputScale = max([std(measuredOutput), max(abs(measuredOutput)), eps]);
                normalizedResidualBias(end + 1, 1) = ...
                    abs(mean(residualSignal)) / outputScale; %#ok<AGROW>
                residualScale = max(abs(residualSignal));
                zeroVarianceTolerance = eps * max(1, residualScale);
                if max(abs(residualSignal - residualSignal(1))) <= ...
                        zeroVarianceTolerance
                    correlations(:, outputIndex, :) = 0;
                    correlations(:, :, outputIndex) = 0;
                end
            end
            lagCount = min(maximumLag, size(correlations, 1) - 1);

            for outputIndex = 1:outputCount
                residualAutocorrelation = correlations( ...
                    2:(lagCount + 1), outputIndex, outputIndex);
                autocorrelationValues = [ ...
                    autocorrelationValues; residualAutocorrelation(:)]; %#ok<AGROW>
                autocorrelationSampleCounts = [ ...
                    autocorrelationSampleCounts; ...
                    sampleCount * ones(numel(residualAutocorrelation), 1)]; %#ok<AGROW>

                for inputIndex = 1:inputCount
                    inputColumn = outputCount + inputIndex;
                    zeroLag = correlations(1, outputIndex, inputColumn);
                    positiveLags = correlations( ...
                        2:(lagCount + 1), outputIndex, inputColumn);
                    reverseLags = correlations( ...
                        2:(lagCount + 1), inputColumn, outputIndex);
                    crossCorrelations = [zeroLag; positiveLags(:); reverseLags(:)];
                    crossCorrelationValues = [ ...
                        crossCorrelationValues; crossCorrelations]; %#ok<AGROW>
                    crossCorrelationSampleCounts = [ ...
                        crossCorrelationSampleCounts; ...
                        sampleCount * ones(numel(crossCorrelations), 1)]; %#ok<AGROW>
                end
            end
        end

        if any(~isfinite(autocorrelationValues)) || ...
                any(~isfinite(crossCorrelationValues)) || ...
                any(~isfinite(normalizedResidualBias))
            error("SYSID:NonfiniteResidualDiagnostics", ...
                "Residual analysis returned nonfinite diagnostics.");
        end

        diagnostics = struct( ...
            "Available", true, ...
            "FailureReason", "", ...
            "AutocorrelationValues", autocorrelationValues, ...
            "AutocorrelationSampleCounts", autocorrelationSampleCounts, ...
            "InputResidualCrossCorrelationValues", crossCorrelationValues, ...
            "InputResidualSampleCounts", crossCorrelationSampleCounts, ...
            "MaximumNormalizedResidualBias", max(normalizedResidualBias), ...
            "MaximumAutocorrelation", ...
                model_fitting.ModelFitMetrics.maximum_absolute(autocorrelationValues), ...
            "MaximumInputResidualCrossCorrelation", ...
                model_fitting.ModelFitMetrics.maximum_absolute(crossCorrelationValues), ...
            "AutocorrelationSignificantCount", nan, ...
            "InputResidualSignificantCount", nan, ...
            "FamilywiseCriticalLimit", nan, ...
            "FamilywiseTestCount", 0, ...
            "SignificanceLevel", nan);
        end

        function diagnostics = unavailable_residual_diagnostics(failureReason)
        diagnostics = struct( ...
            "Available", false, ...
            "FailureReason", string(failureReason), ...
            "AutocorrelationValues", zeros(0, 1), ...
            "AutocorrelationSampleCounts", zeros(0, 1), ...
            "InputResidualCrossCorrelationValues", zeros(0, 1), ...
            "InputResidualSampleCounts", zeros(0, 1), ...
            "MaximumNormalizedResidualBias", Inf, ...
            "MaximumAutocorrelation", Inf, ...
            "MaximumInputResidualCrossCorrelation", Inf, ...
            "AutocorrelationSignificantCount", Inf, ...
            "InputResidualSignificantCount", Inf, ...
            "FamilywiseCriticalLimit", nan, ...
            "FamilywiseTestCount", 0, ...
            "SignificanceLevel", nan);
        end

        function complexity = model_complexity(model)
        complexity = struct("StateOrder", Inf, "FreeParameterCount", Inf);
        try
            complexity.StateOrder = order(ss(model));
        catch
            complexity.StateOrder = Inf;
        end
        try
            complexity.FreeParameterCount = nparams(model, "free");
        catch
            complexity.FreeParameterCount = Inf;
        end
        end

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
        worstResidualLag = model_fitting.ModelFitMetrics.worst_lag_one_correlation( ...
            resid(data, model));
        end

        function criterion = information_criterion(model, criterionName)
        try
            if strcmpi(string(criterionName), "AIC")
                criterionName = "aic";
            end
            criterion = aic(model, char(criterionName));
        catch
            criterion = nan;
        end
        end
    end

    methods (Static, Access = private)
        function fitByExperiment = fit_by_experiment(fitOutput)
        if iscell(fitOutput)
            fitByExperiment = nan(numel(fitOutput), 1);
            for experimentIndex = 1:numel(fitOutput)
                outputFits = fitOutput{experimentIndex}(:);
                if ~isempty(outputFits) && all(isfinite(outputFits))
                    fitByExperiment(experimentIndex) = min(outputFits);
                end
            end
            return
        end

        outputFits = fitOutput(:);
        fitByExperiment = nan;
        if ~isempty(outputFits) && all(isfinite(outputFits))
            fitByExperiment = min(outputFits);
        end
        end

        function maximum = maximum_absolute(values)
        if isempty(values) || any(~isfinite(values))
            maximum = Inf;
            return
        end
        maximum = max(abs(values));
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
