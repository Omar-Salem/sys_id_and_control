classdef OutputSanityAnalysis
    properties (Constant)
        SteadyWindowFraction = 0.30
    end
    properties (Access = private)
        Config
    end

    methods (Static)
        function policy = validation_policy(deltaPolicy)
        policy = struct('Plan', @(cfg) OutputSanityAnalysis(cfg).plan(), ...
            'Analyze', @(cfg,raw) OutputSanityAnalysis(cfg).analyze(raw,deltaPolicy), ...
            'Report', @OutputSanityAnalysis.report_validation);
        end

        function report_validation(cfg, outputIndices, actuatorIndices, results)
        channelCount = numel(outputIndices);
        fprintf('\n===================================================\n');
        fprintf('    OUTPUT SANITY RESULTS\n');
        fprintf('===================================================\n');
        rowNames = {'Status', 'Finite samples', 'Signal not stuck', 'Plausible sample delta', ...
            'Follows input', 'Gain', 'R squared', 'Steady noise band / response', 'Minimum steady coverage'};
        comparison = strings(numel(rowNames), channelCount);
        for channel = 1:channelCount
            result = results(channel);
            checks = result.Checks;
            metrics = result.Metrics;
            comparison(:, channel) = [string(reporting.StatusText.pass_fail(result.Passed)); ...
                compose('%d/%d', metrics.FiniteOutputCount, metrics.OutputSampleCount); ...
                string(reporting.StatusText.pass_fail(checks.SignalNotStuck)); ...
                string(reporting.StatusText.pass_fail(checks.DeltaPlausible)); ...
                string(reporting.StatusText.pass_fail(checks.ProportionalResponse)); ...
                compose('%.4g %s/%s', metrics.Gain, string(cfg.outputs(outputIndices(channel)).units), ...
                    string(cfg.actuators(actuatorIndices(channel)).units)); ...
                compose('%.3f', metrics.ResponseRSquared); ...
                compose('%.2f%%', 100 * metrics.SteadyNoiseBandRatio); ...
                compose('%.2f%%', 100 * metrics.MinimumSteadyThreeSigmaCoverage)];
        end
        disp(array2table(comparison, 'RowNames', rowNames, ...
            'VariableNames', cellstr(string({cfg.outputs(outputIndices).name}))));
        end
    end

    methods
        function obj = OutputSanityAnalysis(cfg)
        obj.Config = cfg;
        end

        function plan = plan(obj)
        cfg = obj.Config;
        sampleRateHz = cfg.mcu.sampleRateHz;
        sampleTimeSeconds = 1 / sampleRateHz;
        steadyWindowFraction = obj.SteadyWindowFraction;

        plateauDurationSeconds = ...
            OutputSanityAnalysis.calculate_conservative_plateau_duration_seconds( ...
                sampleTimeSeconds);
        plateauSampleCount = max(8, ceil(plateauDurationSeconds * sampleRateHz));
        maximumInputFraction = 0.90;
        inputStepFraction = 0.10;
        ascendingInputFractions = (0:inputStepFraction:maximumInputFraction).';
        descendingInputFractions = flipud(ascendingInputFractions(1:end - 1));
        inputFractions = [ascendingInputFractions; descendingInputFractions];
        inputLevels = signals.ActuatorInput.lower_limit(cfg.actuators) + ...
            inputFractions * signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        [appliedInput, inputLevels, plateauStarts, plateauEnds] = ...
            signals.StaircaseInput.build( ...
                cfg.actuators, ...
                inputLevels, ...
                plateauSampleCount);

        plan = struct('InputVector', appliedInput, 'InputLevels', inputLevels, ...
            'PlateauStarts', plateauStarts, 'PlateauEnds', plateauEnds, ...
            'SteadyWindowFraction', steadyWindowFraction, ...
            'PlateauDurationSeconds', plateauDurationSeconds);
        end

        function result = analyze(obj, rawRun, deltaPolicy)
        result = obj.analyze_plateaus(rawRun, obj.plan(), deltaPolicy);
        end

        function result = analyze_observed(obj, rawRun, deltaPolicy)
        [levels, starts, ends] = signals.StaircaseInput.observed(rawRun.u, 2);
        plan = struct('InputLevels', levels, 'PlateauStarts', starts, ...
            'PlateauEnds', ends, 'SteadyWindowFraction', obj.SteadyWindowFraction);
        result = obj.analyze_plateaus(rawRun, plan, deltaPolicy);
        end
    end

    methods (Access = private)
        function result = analyze_plateaus(obj, rawRun, plan, deltaPolicy)
        cfg = obj.Config;

        sampleRateHz = cfg.mcu.sampleRateHz;
        sampleTimeSeconds = 1 / sampleRateHz;
        steadyWindowFraction = plan.SteadyWindowFraction;
        inputLevels = plan.InputLevels;
        plateauStarts = plan.PlateauStarts;
        plateauEnds = plan.PlateauEnds;

        acquisition.RunValidator.validate_output_sanity( ...
            rawRun, ...
            "output sanity staircase", ...
            cfg,1);

        tSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
        uMeasured = rawRun.u(:);
        yMeasured = signals.RunData.primary_output(rawRun);

        [steadyMedians, steadyRobustSigmas, steadyThreeSigmaCoverage, steadyStarts, steadyEnds] = ...
            OutputSanityAnalysis.calculate_steady_plateau_stats( ...
                yMeasured, ...
                plateauStarts, ...
                plateauEnds, ...
                steadyWindowFraction);
        [uniqueInputs, outputByInput] = OutputSanityAnalysis.calculate_input_level_response( ...
            inputLevels, ...
            steadyMedians);
        [gain, ~, responseRSquared] = OutputSanityAnalysis.calculate_line_fit( ...
            uniqueInputs, ...
            outputByInput);

        finiteOutput = yMeasured(isfinite(yMeasured));
        responseSpan = range(outputByInput(isfinite(outputByInput)));
        overallOutputSpan = range(finiteOutput);
        observedOutputStep = ...
            OutputSanityAnalysis.calculate_smallest_nonzero_observed_step( ...
                finiteOutput);
        numericalFloor = ...
            OutputSanityAnalysis.calculate_output_numerical_floor(finiteOutput);
        finiteSigmas = steadyRobustSigmas(isfinite(steadyRobustSigmas));
        finiteCoverage = steadyThreeSigmaCoverage( ...
            isfinite(steadyThreeSigmaCoverage));
        typicalSteadyRobustSigma = median(finiteSigmas);
        worstSteadyRobustSigma = max(finiteSigmas);
        worstSteadyNoiseBand = 3 * worstSteadyRobustSigma;
        responseFloor = max([ ...
            9 * typicalSteadyRobustSigma, ...
            5 * observedOutputStep, ...
            numericalFloor]);
        stuckFloor = max(2 * observedOutputStep, numericalFloor);
        sampleDeltas = abs(diff(yMeasured));
        [largestDelta, largestDeltaIndex] = max(sampleDeltas);
        deltaLimit = OutputSanityAnalysis.calculate_conservative_delta_limit( ...
            responseSpan, observedOutputStep, numericalFloor);
        deltaEvidence = struct('Output', yMeasured, 'InputLevels', inputLevels, ...
            'PlateauStarts', plateauStarts, 'SteadyStarts', steadyStarts, ...
            'SteadyEnds', steadyEnds, 'SteadyMedians', steadyMedians, ...
            'NoiseBand', worstSteadyNoiseBand, 'ObservedOutputStep', observedOutputStep, ...
            'RestCommand', signals.ActuatorInput.lower_limit(cfg.actuators), 'DeltaLimit', deltaLimit);
        deltaAssessment = deltaPolicy(deltaEvidence);
        observedResponseDirection = sign(gain);
        directedGain = observedResponseDirection * gain;
        checks = struct( ...
            "OutputFinite", all(isfinite(yMeasured)), ...
            "SignalNotStuck", overallOutputSpan > stuckFloor, ...
            "DeltaPlausible", deltaAssessment.Passed, ...
            "ProportionalResponse", directedGain > 0 && ...
                responseRSquared >= 0.70 && responseSpan > responseFloor);
        allChecksPassed = checks.OutputFinite && checks.SignalNotStuck && ...
            checks.DeltaPlausible && checks.ProportionalResponse;
        metrics = struct( ...
            "OutputSampleCount", numel(yMeasured), ...
            "FiniteOutputCount", numel(finiteOutput), ...
            "ResponseSpan", responseSpan, ...
            "OverallOutputSpan", overallOutputSpan, ...
            "Gain", gain, ...
            "DirectedGain", directedGain, ...
            "ObservedResponseDirection", observedResponseDirection, ...
            "ResponseRSquared", responseRSquared, ...
            "ResponseFloor", responseFloor, ...
            "StuckFloor", stuckFloor, ...
            "LargestDelta", largestDelta, ...
            "LargestDeltaIndex", largestDeltaIndex, ...
            "DeltaLimit", deltaLimit, ...
            "DeltaLimitPerSecond", deltaLimit / sampleTimeSeconds, ...
            "WorstSteadyRobustSigma", worstSteadyRobustSigma, ...
            "WorstSteadyNoiseBand", worstSteadyNoiseBand, ...
            "SteadyNoiseBandRatio", signals.RunData.calculate_safe_ratio( ...
                worstSteadyNoiseBand, responseSpan), ...
            "EquivalentInputNoiseBand", signals.RunData.calculate_safe_ratio( ...
                worstSteadyNoiseBand, abs(gain)), ...
            "MinimumSteadyThreeSigmaCoverage", min(finiteCoverage));
        result = struct( ...
            "DeltaAssessment", deltaAssessment, ...
            "RawRun", rawRun, ...
            "TimeSeconds", tSeconds, ...
            "MeasuredInput", uMeasured, ...
            "MeasuredOutput", yMeasured, ...
            "InputLevels", inputLevels, ...
            "PlateauStarts", plateauStarts, ...
            "PlateauEnds", plateauEnds, ...
            "SteadyMedians", steadyMedians, ...
            "SteadyRobustSigmas", steadyRobustSigmas, ...
            "SteadyThreeSigmaCoverage", steadyThreeSigmaCoverage, ...
            "SteadyStarts", steadyStarts, ...
            "SteadyEnds", steadyEnds, ...
            "UniqueInputs", uniqueInputs, ...
            "OutputByInput", outputByInput, ...
            "Checks", checks, ...
            "Passed", allChecksPassed, ...
            "Metrics", metrics);

        OutputSanityAnalysis.warn_if_negative_response_polarity(result, cfg);
        OutputSanityAnalysis.plot_output_sanity( ...
            tSeconds, ...
            uMeasured, ...
            yMeasured, ...
            steadyMedians, ...
            steadyStarts, ...
            steadyEnds, ...
            config.SignalConfig.primary_input_units(cfg), ...
            config.SignalConfig.primary_output_units(cfg));

        end
    end

    methods (Static)
        function result = assess_deltas(evidence)
        rejected = find(abs(diff(evidence.Output)) > evidence.DeltaLimit);
        result = struct('Passed', isempty(rejected), ...
            'AcceptedTransitionIndices', zeros(0,1), 'RejectedDeltaIndices', rejected);
        end
    end

    methods (Static, Access = private)
        function plateauDurationSeconds = ...
                calculate_conservative_plateau_duration_seconds(sampleTimeSeconds)
        plateauDurationSeconds = max([ ...
            SystemDynamicsPlanner.DefaultStepDurationSeconds, ...
            25 * sampleTimeSeconds]);
        end

        function [steadyMedians, steadyRobustSigmas, steadyThreeSigmaCoverage, ...
                steadyStarts, steadyEnds] = calculate_steady_plateau_stats( ...
                yMeasured, plateauStarts, plateauEnds, steadyWindowFraction)
        plateauCount = numel(plateauStarts);
        steadyMedians = nan(plateauCount, 1);
        steadyRobustSigmas = nan(plateauCount, 1);
        steadyThreeSigmaCoverage = nan(plateauCount, 1);
        steadyStarts = nan(plateauCount, 1);
        steadyEnds = nan(plateauCount, 1);

        for plateauIndex = 1:plateauCount
            plateauSampleCount = plateauEnds(plateauIndex) - plateauStarts(plateauIndex) + 1;
            steadySampleCount = max(2, round(plateauSampleCount * steadyWindowFraction));
            steadyStarts(plateauIndex) = plateauEnds(plateauIndex) - steadySampleCount + 1;
            steadyEnds(plateauIndex) = plateauEnds(plateauIndex);
            steadyValues = OutputSanityAnalysis.select_finite_values( ...
                yMeasured(steadyStarts(plateauIndex):steadyEnds(plateauIndex)));

            stats=PlateauAnalysis.summarize(steadyValues);
            steadyMedians(plateauIndex)=stats.Median;
            steadyRobustSigmas(plateauIndex)=stats.RobustSigma;
            steadyThreeSigmaCoverage(plateauIndex) = ...
                OutputSanityAnalysis.calculate_three_sigma_coverage( ...
                    steadyValues, ...
                    steadyMedians(plateauIndex), ...
                    steadyRobustSigmas(plateauIndex));
        end
        end

        function [uniqueInputs, outputByInput] = calculate_input_level_response( ...
                inputLevels, steadyMedians)
        uniqueInputs = unique(inputLevels(:), "sorted");
        outputByInput = nan(size(uniqueInputs));

        for inputIndex = 1:numel(uniqueInputs)
            matchingOutputs = OutputSanityAnalysis.select_finite_values( ...
                steadyMedians(inputLevels == uniqueInputs(inputIndex)));
            outputByInput(inputIndex) = median(matchingOutputs);
        end
        end

        function [gain, intercept, rSquared] = calculate_line_fit(inputValues, outputValues)
        validMask = isfinite(inputValues) & isfinite(outputValues);
        x = inputValues(validMask);
        y = outputValues(validMask);

        if numel(x) < 2 || range(x) <= 0
            gain = nan;
            intercept = nan;
            rSquared = nan;
            return
        end

        coefficients = polyfit(x, y, 1);
        gain = coefficients(1);
        intercept = coefficients(2);
        residual = y - polyval(coefficients, x);
        totalSumSquares = sum((y - mean(y)) .^ 2);

        if totalSumSquares <= eps
            rSquared = nan;
            return
        end

        rSquared = 1 - sum(residual .^ 2) / totalSumSquares;
        end

        function deltaLimit = calculate_conservative_delta_limit( ...
                responseSpan, observedOutputStep, numericalFloor)
        if ~(isfinite(responseSpan) && responseSpan > 0)
            deltaLimit = max([10 * observedOutputStep, numericalFloor]);
            return
        end

        rawLimit = max([ ...
            0.50 * responseSpan, ...
            10 * observedOutputStep, ...
            numericalFloor]);
        deltaLimit = min(rawLimit, 1.25 * responseSpan);
        end

        function text = format_observed_polarity(observedResponseDirection)
        if observedResponseDirection > 0
            text = "positive";
            return
        end

        if observedResponseDirection < 0
            text = "negative";
            return
        end

        text = "flat";
        end

        function warn_if_negative_response_polarity(result, cfg)
        if ~result.Passed || result.Metrics.ObservedResponseDirection >= 0
            return
        end

        fprintf("\n===================================================\n");
        fprintf("    REVERSE POLARITY WARNING                         \n");
        fprintf("===================================================\n");
        fprintf("Output sanity PASSED, but polarity is reversed.\n");
        fprintf("Positive %s produced lower %s.\n", ...
            config.SignalConfig.primary_input_units(cfg), ...
            config.SignalConfig.primary_output_units(cfg));
        fprintf("Review the configured input/output polarity and plant-specific wiring before rerunning validation.\n");
        fprintf("===================================================\n");

        warning("OutputSanity:NegativeResponsePolarity", ...
            "Output sanity passed with negative response polarity. Review the plant-specific polarity configuration.");
        end

        function plot_output_sanity( ...
                tSeconds, uMeasured, yMeasured, steadyMedians, ...
                steadyStarts, steadyEnds, actuatorUnits, outputUnits)
        figure("Name", "Output Sanity Staircase", "NumberTitle", "off");

        yyaxis left;
        inputLine = stairs(tSeconds, uMeasured, "Color", [0.45 0.45 0.45], "LineWidth", 1.1);
        set(gca,'YColor',inputLine.Color);
        ylabel(sprintf("Input (%s)", actuatorUnits));

        yyaxis right;
        outputLine = plot(tSeconds, yMeasured, "b", "LineWidth", 1.2);
        set(gca,'YColor',outputLine.Color);
        hold on;
        for plateauIndex = 1:numel(steadyMedians)
            plot(tSeconds([steadyStarts(plateauIndex), steadyEnds(plateauIndex)]), ...
                [steadyMedians(plateauIndex), steadyMedians(plateauIndex)], ...
                "k", "LineWidth", 1.6);
        end
        title("Applied Input and Measured Output");
        ylabel(sprintf("Output (%s)", outputUnits));
        legend([inputLine, outputLine], "Applied input", "Measured output", "Location", "best");
        xlabel("Time (seconds)");
        grid on;
        end

        function values = select_finite_values(values)
        values = values(:);
        values = values(isfinite(values));
        end

        function coverageFraction = calculate_three_sigma_coverage(values, centerValue, sigma)
        values = OutputSanityAnalysis.select_finite_values(values);

        if isempty(values) || ~isfinite(centerValue) || ~isfinite(sigma)
            coverageFraction = nan;
            return
        end

        bandHalfWidth = 3 * sigma;
        if bandHalfWidth <= 0
            bandHalfWidth = eps(max(1, abs(centerValue)));
        end

        coverageFraction = mean(abs(values - centerValue) <= bandHalfWidth);
        end

        function observedOutputStep = calculate_smallest_nonzero_observed_step(values)
        values = unique(sort(OutputSanityAnalysis.select_finite_values(values)));

        if numel(values) < 2
            observedOutputStep = 0;
            return
        end

        steps = diff(values);
        steps = steps(steps > 0);

        if isempty(steps)
            observedOutputStep = 0;
            return
        end

        observedOutputStep = min(steps);
        end

        function numericalFloor = calculate_output_numerical_floor(values)
        values = OutputSanityAnalysis.select_finite_values(values);

        if isempty(values)
            numericalFloor = eps;
            return
        end

        numericalFloor = max(eps, 1e-9 * max([1; abs(values)]));
        end
    end
end
