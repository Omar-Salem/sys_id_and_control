classdef ModelFitMetrics
    methods (Static)
        function metrics = evaluate_dataset(data, model, comparisonOptions)
        [~, fitOutput] = compare(data, model, Inf, comparisonOptions);
        fitByExperiment = model_fitting.ModelFitMetrics.fit_by_experiment(fitOutput);
        if isempty(fitByExperiment) || any(~isfinite(fitByExperiment))
            error("SYSID:InvalidModelFit", ...
                "Every acquired experiment must have finite simulation fit.");
        end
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

        % resid's R has dimensions (MaxLag+1)-by-(ny+nu)-by-(ny+nu).
        % R(k+1,i,j) is <Z_i(t) Z_j(t+k)>, not a Pearson coefficient.
        % Use E only. Positive cross lags below mean corr(e(t),u(t+lag)).
        options = residOptions( ...
            "MaxLag", maximumLag, "InitialCondition", "z");
        for experimentIndex = 1:experimentCount
            experimentData = getexp(data, experimentIndex);
            residualData = resid(experimentData, model, options);
            residualValues = residualData.OutputData;
            inputValues = residualData.InputData;
            if size(residualValues, 1) ~= size(inputValues, 1)
                error("SYSID:ResidualInputLengthMismatch", ...
                    "resid returned residual and input records with different sample counts.");
            end
            outputCount = size(residualValues, 2);
            inputCount = size(inputValues, 2);
            for outputIndex = 1:outputCount
                residualSignal = residualValues(:, outputIndex);
                measuredOutput = experimentData.OutputData(:, outputIndex);
                outputScale = max(std(measuredOutput), eps);
                normalizedResidualBias(end + 1, 1) = ...
                    abs(mean(residualSignal)) / outputScale; %#ok<AGROW>
                [residualAutocorrelation, autocorrelationCounts] = ...
                    model_fitting.ModelFitMetrics.normalized_autocorrelation( ...
                        residualSignal, maximumLag);
                autocorrelationValues = [ ...
                    autocorrelationValues; residualAutocorrelation(:)]; %#ok<AGROW>
                autocorrelationSampleCounts = [ ...
                    autocorrelationSampleCounts; autocorrelationCounts(:)]; %#ok<AGROW>

                for inputIndex = 1:inputCount
                    inputSignal = inputValues(:, inputIndex);
                    [crossCorrelations, crossCorrelationCounts] = ...
                        model_fitting.ModelFitMetrics.normalized_cross_correlation( ...
                            residualSignal, inputSignal, maximumLag);
                    crossCorrelationValues = [ ...
                        crossCorrelationValues; crossCorrelations]; %#ok<AGROW>
                    crossCorrelationSampleCounts = [ ...
                        crossCorrelationSampleCounts; ...
                        crossCorrelationCounts]; %#ok<AGROW>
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
            "AutocorrelationCriticalLimits", zeros(0, 1), ...
            "InputResidualCriticalLimits", zeros(0, 1), ...
            "ResidualStructureEnergy", nan, ...
            "MaximumSignificantResidualCorrelation", nan, ...
            "FamilywiseTestCount", 0, ...
            "SignificanceLevel", nan);
        end

        function [values, sampleCounts] = normalized_autocorrelation(signal, maximumLag)
        signal = signal(:);
        model_fitting.ModelFitMetrics.validate_correlation_signal(signal, ...
            "residual");
        lagCount = min(maximumLag, numel(signal) - 3);
        values = zeros(lagCount, 1);
        sampleCounts = zeros(lagCount, 1);
        for lag = 1:lagCount
            values(lag) = model_fitting.ModelFitMetrics.pearson_correlation( ...
                signal(1:end - lag), signal((lag + 1):end));
            sampleCounts(lag) = numel(signal) - lag;
        end
        end

        function [values, sampleCounts] = normalized_cross_correlation( ...
                residual, input, maximumLag)
        residual = residual(:);
        input = input(:);
        model_fitting.ModelFitMetrics.validate_correlation_signal(residual, ...
            "residual");
        model_fitting.ModelFitMetrics.validate_correlation_signal(input, "input");
        if numel(residual) ~= numel(input)
            error("SYSID:ResidualInputLengthMismatch", ...
                "Residual and input vectors must have the same number of samples.");
        end
        lagCount = min(maximumLag, numel(residual) - 3);
        lags = (-lagCount:lagCount).';
        values = zeros(numel(lags), 1);
        sampleCounts = zeros(numel(lags), 1);
        for lagIndex = 1:numel(lags)
            lag = lags(lagIndex);
            if lag < 0
                residualSegment = residual((1 - lag):end);
                inputSegment = input(1:(end + lag));
            else
                residualSegment = residual(1:(end - lag));
                inputSegment = input((1 + lag):end);
            end
            values(lagIndex) = ...
                model_fitting.ModelFitMetrics.pearson_correlation( ...
                    residualSegment, inputSegment);
            sampleCounts(lagIndex) = numel(residualSegment);
        end
        end

        function diagnostics = direct_feedthrough_diagnostics(model, tolerance)
        stateSpace = ss(model);
        if stateSpace.Ts <= 0
            error("SYSID:ContinuousCandidateModel", ...
                "Candidate model must be discrete-time for MCU deployment.");
        end
        [stateMatrix, inputMatrix, outputMatrix, directMatrix] = ssdata(stateSpace);
        [outputCount, inputCount] = size(directMatrix);
        stateOrder = size(stateMatrix, 1);
        inputDelays = model_fitting.ModelFitMetrics.expand_input_delays( ...
            stateSpace.InputDelay, inputCount);
        ioDelays = model_fitting.ModelFitMetrics.expand_io_delays( ...
            stateSpace.IODelay, outputCount, inputCount);
        explicitDelaySamples = ioDelays + repmat(inputDelays(:).', outputCount, 1) + ...
            repmat(stateSpace.OutputDelay(:), 1, inputCount);

        pathDelaySamples = inf(outputCount, inputCount);
        for lag = 0:stateOrder
            markovParameter = model_fitting.ModelFitMetrics.markov_parameter( ...
                stateMatrix, inputMatrix, outputMatrix, directMatrix, lag);
            newlyObservedPaths = isinf(pathDelaySamples) & ...
                abs(markovParameter) > tolerance;
            pathDelaySamples(newlyObservedPaths) = ...
                explicitDelaySamples(newlyObservedPaths) + lag;
        end

        sameSamplePaths = abs(directMatrix) > tolerance & ...
            explicitDelaySamples == 0;
        sameSampleMagnitudes = abs(directMatrix(sameSamplePaths));
        sameSampleFeedthroughMagnitude = 0;
        if ~isempty(sameSampleMagnitudes)
            sameSampleFeedthroughMagnitude = max(sameSampleMagnitudes);
        end
        finitePathDelays = pathDelaySamples(isfinite(pathDelaySamples));
        effectiveDelaySamples = Inf;
        if ~isempty(finitePathDelays)
            effectiveDelaySamples = min(finitePathDelays);
        end

        diagnostics = struct( ...
            "Available", true, ...
            "FailureReason", "", ...
            "HasSameSampleFeedthrough", any(sameSamplePaths(:)), ...
            "MaximumDirectFeedthroughMagnitude", max(abs(directMatrix(:))), ...
            "SameSampleFeedthroughMagnitude", sameSampleFeedthroughMagnitude, ...
            "EffectiveInputDelaySamples", effectiveDelaySamples, ...
            "InputDelaySamples", inputDelays, ...
            "IODelaySamples", ioDelays, ...
            "Tolerance", tolerance, ...
            "SampleTimeSeconds", stateSpace.Ts);
        end

        function repeatability = validation_repeatability(data)
        outputRuns = data.OutputData;
        inputRuns = data.InputData;
        if ~iscell(outputRuns)
            outputRuns = {outputRuns};
        end
        if ~iscell(inputRuns)
            inputRuns = {inputRuns};
        end
        repeatability = struct( ...
            "Available", false, ...
            "NormalizedOutputSpread", 0, ...
            "RunCount", numel(outputRuns), ...
            "FailureReason", "At least two aligned validation runs are required.");
        if numel(outputRuns) < 2
            return
        end
        if numel(inputRuns) ~= numel(outputRuns)
            repeatability.FailureReason = ...
                "Validation input and output run counts do not match.";
            return
        end

        sampleCounts = cellfun(@(run) size(run, 1), outputRuns);
        outputCounts = cellfun(@(run) size(run, 2), outputRuns);
        if any(sampleCounts ~= sampleCounts(1)) || ...
                any(outputCounts ~= outputCounts(1))
            repeatability.FailureReason = ...
                "Validation runs have different lengths or output channel counts.";
            return
        end
        referenceInput = inputRuns{1};
        alignedInputs = numel(inputRuns) == numel(outputRuns);
        for runIndex = 1:numel(inputRuns)
            alignedInputs = alignedInputs && isequal(inputRuns{runIndex}, referenceInput);
        end
        if ~alignedInputs
            repeatability.FailureReason = ...
                "Validation input runs are not identical aligned repetitions.";
            return
        end

        outputStack = cat(3, outputRuns{:});
        meanOutput = mean(outputStack, 3);
        repeatabilitySpread = sqrt(mean(var(outputStack, 0, 3), "all"));
        responseSpread = sqrt(mean(var(meanOutput, 0, 1), "all"));
        if ~isfinite(repeatabilitySpread) || ~isfinite(responseSpread) || ...
                responseSpread <= eps
            repeatability.FailureReason = ...
                "Output variation is insufficient to normalize run-to-run spread.";
            return
        end

        repeatability.Available = true;
        repeatability.NormalizedOutputSpread = repeatabilitySpread / responseSpread;
        repeatability.FailureReason = "";
        end

        function diagnostics = frequency_support_diagnostics(model, maximumExcitationHz)
        sampleTime = model.Ts;
        if sampleTime <= 0 || ~isscalar(maximumExcitationHz) || ...
                ~isfinite(maximumExcitationHz) || maximumExcitationHz <= 0
            error("SYSID:InvalidFrequencySupport", ...
                "Frequency diagnostics require a discrete model and a positive excitation-band limit.");
        end
        nyquistHz = 1 / (2 * sampleTime);
        supportedMaximumHz = min(maximumExcitationHz, nyquistHz);
        edgeResponse = freqresp(model, 2 * pi * supportedMaximumHz);
        edgeGain = max(abs(edgeResponse(:)));
        diagnostics = struct( ...
            "SupportedBandMaximumHz", supportedMaximumHz, ...
            "NyquistFrequencyHz", nyquistHz, ...
            "BandEdgeGain", edgeGain, ...
            "OutOfBandPeakGain", nan, ...
            "OutOfBandPeakFrequencyHz", nan, ...
            "OutOfBandPeakToEdgeGainRatio", nan, ...
            "OutOfBandBehavior", "No unsupported frequency interval.");
        if supportedMaximumHz >= nyquistHz
            return
        end

        frequencyHz = logspace( ...
            log10(supportedMaximumHz), log10(nyquistHz), 256).';
        response = freqresp(model, 2 * pi * frequencyHz);
        frequencyCount = numel(frequencyHz);
        gainByFrequency = max(reshape(abs(response), [], frequencyCount), [], 1);
        [peakGain, peakIndex] = max(gainByFrequency, [], 2);
        diagnostics.OutOfBandPeakGain = peakGain;
        diagnostics.OutOfBandPeakFrequencyHz = frequencyHz(peakIndex);
        diagnostics.OutOfBandPeakToEdgeGainRatio = peakGain / max(edgeGain, eps);
        if peakGain > edgeGain
            diagnostics.OutOfBandBehavior = ...
                "Out-of-band model gain rises above its identified-band edge gain.";
        else
            diagnostics.OutOfBandBehavior = ...
                "Out-of-band model gain does not exceed its identified-band edge gain.";
        end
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
            "AutocorrelationCriticalLimits", zeros(0, 1), ...
            "InputResidualCriticalLimits", zeros(0, 1), ...
            "FamilywiseCriticalLimit", nan, ...
            "ResidualStructureEnergy", Inf, ...
            "MaximumSignificantResidualCorrelation", Inf, ...
            "FamilywiseTestCount", 0, ...
            "SignificanceLevel", nan);
        end

        function complexity = model_complexity(model)
        complexity = struct( ...
            "StateOrder", Inf, ...
            "FreeParameterCount", Inf, ...
            "MinimumPoleZeroRelativeDistance", nan, ...
            "MinrealStateOrder", Inf, ...
            "MinrealRemovedStateCount", Inf, ...
            "StabilityMargin", nan, ...
            "StabilityMarginUnits", "unavailable");
        try
            stateSpace = ss(model);
            complexity.StateOrder = order(stateSpace);
            poles = pole(stateSpace);
            zeros = zero(stateSpace);
            if ~isempty(poles) && ~isempty(zeros)
                distance = abs(poles(:) - zeros(:).');
                scale = max(1, max(abs(poles(:)), abs(zeros(:).')));
                relativeDistance = distance ./ scale;
                complexity.MinimumPoleZeroRelativeDistance = min(relativeDistance(:));
            end
            if ~isempty(poles)
                if stateSpace.Ts > 0
                    complexity.StabilityMargin = 1 - max(abs(poles));
                    complexity.StabilityMarginUnits = "distance to unit circle";
                else
                    complexity.StabilityMargin = -max(real(poles));
                    complexity.StabilityMarginUnits = "inverse time to imaginary axis";
                end
            end
            reducedModel = minreal(stateSpace);
            complexity.MinrealStateOrder = order(reducedModel);
            complexity.MinrealRemovedStateCount = ...
                complexity.StateOrder - complexity.MinrealStateOrder;
        catch
            complexity.MinrealStateOrder = Inf;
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
        function validate_correlation_signal(signal, signalName)
        if numel(signal) < 4 || ~isreal(signal) || any(~isfinite(signal))
            error("SYSID:InvalidResidualCorrelationSignal", ...
                "The %s signal must contain at least four finite real samples.", signalName);
        end
        end

        function value = pearson_correlation(firstSignal, secondSignal)
        firstSignal = firstSignal(:) - mean(firstSignal);
        secondSignal = secondSignal(:) - mean(secondSignal);
        denominator = sqrt(sum(firstSignal .^ 2) * sum(secondSignal .^ 2));
        if numel(firstSignal) < 3 || denominator == 0
            error("SYSID:UndefinedResidualCorrelation", ...
                "Pearson correlation requires at least three samples and nonzero segment variance.");
        end
        value = sum(firstSignal .* secondSignal) / denominator;
        if ~isfinite(value) || abs(value) > 1 + 1e-12
            error("SYSID:InvalidNormalizedCorrelation", ...
                "Computed Pearson correlation is outside its numerical tolerance.");
        end
        end

        function delays = expand_input_delays(inputDelays, inputCount)
        delays = inputDelays(:).';
        if isempty(delays)
            delays = zeros(1, inputCount);
        elseif isscalar(delays)
            delays = repmat(delays, 1, inputCount);
        elseif numel(delays) ~= inputCount
            error("SYSID:InvalidInputDelayShape", ...
                "Input-delay vector does not match the model input count.");
        end
        end

        function delays = expand_io_delays(ioDelays, outputCount, inputCount)
        delays = ioDelays;
        if isempty(delays)
            delays = zeros(outputCount, inputCount);
        elseif isscalar(delays)
            delays = repmat(delays, outputCount, inputCount);
        elseif ~isequal(size(delays), [outputCount, inputCount])
            error("SYSID:InvalidIODelayShape", ...
                "I/O-delay matrix does not match the model channel counts.");
        end
        end

        function markov = markov_parameter(A, B, C, D, lag)
        if lag == 0
            markov = D;
        else
            markov = C * A ^ (lag - 1) * B;
        end
        end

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
