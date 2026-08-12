classdef OutputSanityAnalysis
    properties (Access = private)
        Config
        Protocol
        SystemDynamics
        ExpectedResponseDirection
    end

    methods
        function obj = OutputSanityAnalysis( ...
                cfg, protocol, systemDynamics, expectedResponseDirection)
        arguments
            cfg
            protocol
            systemDynamics
            expectedResponseDirection
        end

        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.SystemDynamics = systemDynamics;
        obj.ExpectedResponseDirection = ...
            OutputSanityAnalysis.validated_response_direction(expectedResponseDirection);
        end

        function result = run(obj)
        cfg = obj.Config;
        systemDynamics = obj.SystemDynamics;
        expectedResponseDirection = obj.ExpectedResponseDirection;
        settlingTimeSeconds = systemDynamics.SettlingTime;
        bandwidthHz = systemDynamics.BandwidthHz;
        tauSeconds = 1 / (2 * pi * bandwidthHz);

        sampleRateHz = double(cfg.mcu.sampleRateHz);
        sampleTimeSeconds = 1 / sampleRateHz;
        steadyWindowFraction = 0.30;

        plateauDurationSeconds = max([1.0, 1.25 * settlingTimeSeconds, 25 * sampleTimeSeconds]);
        plateauSampleCount = max(8, ceil(plateauDurationSeconds * sampleRateHz));
        maximumInputFraction = 0.90;
        inputStepFraction = 0.10;
        ascendingInputFractions = (0:inputStepFraction:maximumInputFraction).';
        descendingInputFractions = flipud(ascendingInputFractions(1:end - 1));
        inputFractions = [ascendingInputFractions; descendingInputFractions];
        inputLevels = core.ActuatorInput.lower_limit(cfg.actuator) + ...
            inputFractions * core.ActuatorInput.calculate_actuator_input_span(cfg.actuator);
        [appliedInput, inputLevels, plateauStarts, plateauEnds] = ...
            OutputSanityAnalysis.build_staircase_input( ...
                cfg.actuator, ...
                inputLevels, ...
                plateauSampleCount);

        obj.print_staircase_summary( ...
            inputLevels, ...
            sampleRateHz, ...
            plateauDurationSeconds, ...
            steadyWindowFraction, ...
            tauSeconds, ...
            settlingTimeSeconds);

        rawRun = core.RunAcquisition.acquire_raw_run( ...
            cfg, ...
            obj.Protocol, ...
            appliedInput, ...
            "output sanity staircase");

        tSeconds = core.RunData.elapsed_time_seconds(rawRun.t);
        uMeasured = double(rawRun.u(:));
        yMeasured = double(rawRun.y(:));

        [steadyMedians, steadyRobustSigmas, steadyThreeSigmaCoverage, steadyStarts, steadyEnds] = ...
            OutputSanityAnalysis.steady_plateau_stats( ...
                yMeasured, ...
                plateauStarts, ...
                plateauEnds, ...
                steadyWindowFraction);
        [uniqueInputs, outputByInput] = OutputSanityAnalysis.input_level_response( ...
            inputLevels, ...
            steadyMedians);
        [gain, ~, responseRSquared] = OutputSanityAnalysis.line_fit( ...
            uniqueInputs, ...
            outputByInput);

        finiteOutput = OutputSanityAnalysis.finite_values(yMeasured);
        responseSpan = OutputSanityAnalysis.finite_range(outputByInput);
        overallOutputSpan = OutputSanityAnalysis.finite_range(finiteOutput);
        typicalSteadyRobustSigma = OutputSanityAnalysis.finite_median(steadyRobustSigmas);
        worstSteadyRobustSigma = OutputSanityAnalysis.finite_max(steadyRobustSigmas);
        worstSteadyNoiseBand = 3 * worstSteadyRobustSigma;
        minimumSteadyThreeSigmaCoverage = ...
            OutputSanityAnalysis.finite_min(steadyThreeSigmaCoverage);
        observedOutputStep = OutputSanityAnalysis.smallest_nonzero_observed_step(finiteOutput);
        numericalFloor = OutputSanityAnalysis.output_numerical_floor(finiteOutput);
        stuckFloor = max([2 * observedOutputStep, numericalFloor]);
        responseFloor = max([9 * typicalSteadyRobustSigma, 5 * observedOutputStep, numericalFloor]);
        monotonicTolerance = max([responseFloor, 0.05 * responseSpan]);

        [largestDelta, largestDeltaIndex] = OutputSanityAnalysis.largest_adjacent_delta(yMeasured);
        deltaLimit = OutputSanityAnalysis.calculate_delta_limit( ...
            responseSpan, ...
            observedOutputStep, ...
            numericalFloor, ...
            sampleTimeSeconds, ...
            tauSeconds);
        deltaLimitPerSecond = deltaLimit / sampleTimeSeconds;

        steadyNoiseBandRatio = core.RunData.calculate_safe_ratio( ...
            worstSteadyNoiseBand, ...
            responseSpan);
        equivalentInputNoiseBand = core.RunData.calculate_safe_ratio( ...
            worstSteadyNoiseBand, ...
            abs(gain));
        minimumLinearityRSquared = 0.70;
        directedGain = expectedResponseDirection * gain;
        directedOutputByInput = expectedResponseDirection * outputByInput;

        outputSampleCount = numel(yMeasured);
        finiteOutputCount = sum(isfinite(yMeasured));
        outputFinite = all(isfinite(yMeasured));
        signalNotStuck = isfinite(overallOutputSpan) && overallOutputSpan > stuckFloor;
        deltaCheckPassed = isfinite(largestDelta) && largestDelta <= deltaLimit;
        proportionalResponse = directedGain > 0 && ...
            responseRSquared >= minimumLinearityRSquared && ...
            responseSpan > responseFloor && ...
            all(diff(directedOutputByInput) >= -monotonicTolerance);
        checksPassed = [
            outputFinite
            signalNotStuck
            deltaCheckPassed
            proportionalResponse];
        allChecksPassed = all(checksPassed);

        checks = struct( ...
            "OutputFinite", outputFinite, ...
            "SignalNotStuck", signalNotStuck, ...
            "DeltaPlausible", deltaCheckPassed, ...
            "ProportionalResponse", proportionalResponse);
        metrics = struct( ...
            "OutputSampleCount", outputSampleCount, ...
            "FiniteOutputCount", finiteOutputCount, ...
            "ResponseSpan", responseSpan, ...
            "OverallOutputSpan", overallOutputSpan, ...
            "Gain", gain, ...
            "DirectedGain", directedGain, ...
            "ExpectedResponseDirection", expectedResponseDirection, ...
            "ResponseRSquared", responseRSquared, ...
            "ResponseFloor", responseFloor, ...
            "StuckFloor", stuckFloor, ...
            "LargestDelta", largestDelta, ...
            "LargestDeltaIndex", largestDeltaIndex, ...
            "DeltaLimit", deltaLimit, ...
            "DeltaLimitPerSecond", deltaLimitPerSecond, ...
            "WorstSteadyRobustSigma", worstSteadyRobustSigma, ...
            "WorstSteadyNoiseBand", worstSteadyNoiseBand, ...
            "SteadyNoiseBandRatio", steadyNoiseBandRatio, ...
            "EquivalentInputNoiseBand", equivalentInputNoiseBand, ...
            "MinimumSteadyThreeSigmaCoverage", minimumSteadyThreeSigmaCoverage);
        result = struct( ...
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

        obj.print_result_summary(result);
        OutputSanityAnalysis.plot_output_sanity( ...
            tSeconds, ...
            uMeasured, ...
            yMeasured, ...
            steadyMedians, ...
            steadyStarts, ...
            steadyEnds, ...
            deltaLimit, ...
            cfg.actuator.units, ...
            cfg.output.units);

        if ~allChecksPassed
            error("OutputSanity:ChecksFailed", ...
                "Output sanity failed. See summary above.");
        end
        end
    end

    methods (Access = private)
        function print_staircase_summary(obj, ...
                inputLevels, sampleRateHz, plateauDurationSeconds, ...
                steadyWindowFraction, tauSeconds, settlingTimeSeconds)
        cfg = obj.Config;
        fprintf("\n===================================================\n");
        fprintf("    OUTPUT SANITY STAIRCASE                         \n");
        fprintf("===================================================\n");
        fprintf("MCU endpoint              : %s:%d\n", ...
            core.Firmware.describe_mcu_endpoint(cfg.mcu), ...
            cfg.mcu.port);
        fprintf("Sample rate               : %.2f Hz\n", sampleRateHz);
        fprintf("Command levels            : %s %s\n", ...
            OutputSanityAnalysis.format_number_path(inputLevels), ...
            cfg.actuator.units);
        fprintf("Plateau duration          : %.2f s\n", plateauDurationSeconds);
        fprintf("Steady window             : final %.0f%% of each plateau\n", ...
            100 * steadyWindowFraction);
        fprintf("Dynamics basis            : tau %.4g s, settling %.4g s\n", ...
            tauSeconds, ...
            settlingTimeSeconds);
        fprintf("===================================================\n\n");
        end

        function print_result_summary(obj, result)
        cfg = obj.Config;
        metrics = result.Metrics;
        checks = result.Checks;

        fprintf("\n===================================================\n");
        fprintf("    OUTPUT SANITY SUMMARY                           \n");
        fprintf("===================================================\n");
        fprintf("Status                    : %s\n", ...
            OutputSanityAnalysis.pass_fail_marker(result.Passed));
        fprintf("Results:\n");
        OutputSanityAnalysis.print_result( ...
            OutputSanityAnalysis.pass_fail_marker(checks.OutputFinite), ...
            "finite output", ...
            sprintf("%.0f/%.0f samples are finite", ...
                metrics.FiniteOutputCount, ...
                metrics.OutputSampleCount));
        OutputSanityAnalysis.print_result( ...
            OutputSanityAnalysis.pass_fail_marker(checks.SignalNotStuck), ...
            "signal not stuck", ...
            sprintf("output span %.4g %s; stuck floor %.4g %s", ...
                metrics.OverallOutputSpan, ...
                cfg.output.units, ...
                metrics.StuckFloor, ...
                cfg.output.units));
        OutputSanityAnalysis.print_result( ...
            OutputSanityAnalysis.pass_fail_marker(checks.DeltaPlausible), ...
            "rate-of-change delta plausible", ...
            sprintf("largest delta %.4g %s/sample at sample %.0f; limit %.4g %s/sample (%.4g %s/s)", ...
                metrics.LargestDelta, ...
                cfg.output.units, ...
                metrics.LargestDeltaIndex, ...
                metrics.DeltaLimit, ...
                cfg.output.units, ...
                metrics.DeltaLimitPerSecond, ...
                cfg.output.units));
        OutputSanityAnalysis.print_result( ...
            OutputSanityAnalysis.pass_fail_marker(checks.ProportionalResponse), ...
            "output follows input stair", ...
            sprintf("response span %.4g %s; gain %.4g %s/%s; expected direction %.0f; R^2 %.3f; response floor %.4g %s", ...
                metrics.ResponseSpan, ...
                cfg.output.units, ...
                metrics.Gain, ...
                cfg.output.units, ...
                cfg.actuator.units, ...
                metrics.ExpectedResponseDirection, ...
                metrics.ResponseRSquared, ...
                metrics.ResponseFloor, ...
                cfg.output.units));
        OutputSanityAnalysis.print_result( ...
            "❗", ...
            "steady noise at constant input", ...
            sprintf("worst robust sigma %.4g %s; +/-3 sigma %.4g %s = %.2f%% response = %.4g %s input; min plateau coverage %.2f%% (Gaussian reference 99.7%%)", ...
                metrics.WorstSteadyRobustSigma, ...
                cfg.output.units, ...
                metrics.WorstSteadyNoiseBand, ...
                cfg.output.units, ...
                100 * metrics.SteadyNoiseBandRatio, ...
                metrics.EquivalentInputNoiseBand, ...
                cfg.actuator.units, ...
                100 * metrics.MinimumSteadyThreeSigmaCoverage));
        fprintf("===================================================\n");
        end
    end

    methods (Static, Access = private)
        function responseDirection = validated_response_direction(responseDirection)
        responseDirection = double(responseDirection);

        if isscalar(responseDirection) && isfinite(responseDirection) && ...
                any(responseDirection == [-1, 1])
            return
        end

        error("OutputSanity:InvalidResponseDirection", ...
            "Output sanity response direction policy must return +1 or -1.");
        end

        function [inputVector, inputLevels, plateauStarts, plateauEnds] = ...
                build_staircase_input(actuatorCfg, inputLevels, plateauSampleCount)
        inputLevels = double(core.ActuatorInput.cast_actuator_input_values( ...
            actuatorCfg, ...
            inputLevels(:)));
        levelCount = numel(inputLevels);
        inputVector = repelem(inputLevels, plateauSampleCount);
        inputVector = core.ActuatorInput.cast_actuator_input_values(actuatorCfg, inputVector);
        plateauStarts = ((0:(levelCount - 1)) * plateauSampleCount + 1).';
        plateauEnds = ((1:levelCount) * plateauSampleCount).';
        end

        function [steadyMedians, steadyRobustSigmas, steadyThreeSigmaCoverage, ...
                steadyStarts, steadyEnds] = steady_plateau_stats( ...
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
            steadyValues = OutputSanityAnalysis.finite_values( ...
                yMeasured(steadyStarts(plateauIndex):steadyEnds(plateauIndex)));

            steadyMedians(plateauIndex) = OutputSanityAnalysis.finite_median(steadyValues);
            steadyRobustSigmas(plateauIndex) = OutputSanityAnalysis.robust_sigma(steadyValues);
            steadyThreeSigmaCoverage(plateauIndex) = ...
                OutputSanityAnalysis.three_sigma_coverage( ...
                    steadyValues, ...
                    steadyMedians(plateauIndex), ...
                    steadyRobustSigmas(plateauIndex));
        end
        end

        function [uniqueInputs, outputByInput] = input_level_response( ...
                inputLevels, steadyMedians)
        uniqueInputs = unique(inputLevels(:), "sorted");
        outputByInput = nan(size(uniqueInputs));

        for inputIndex = 1:numel(uniqueInputs)
            matchingOutputs = OutputSanityAnalysis.finite_values( ...
                steadyMedians(inputLevels == uniqueInputs(inputIndex)));
            outputByInput(inputIndex) = OutputSanityAnalysis.finite_median(matchingOutputs);
        end
        end

        function [gain, intercept, rSquared] = line_fit(inputValues, outputValues)
        validMask = isfinite(inputValues) & isfinite(outputValues);
        x = inputValues(validMask);
        y = outputValues(validMask);

        if numel(x) < 2 || OutputSanityAnalysis.finite_range(x) <= 0
            gain = nan;
            intercept = nan;
            rSquared = nan;
            return
        end

        xCentered = x - mean(x);
        yCentered = y - mean(y);
        gain = sum(xCentered .* yCentered) / sum(xCentered .^ 2);
        intercept = mean(y) - gain * mean(x);
        residual = y - (intercept + gain * x);
        totalSumSquares = sum((y - mean(y)) .^ 2);

        if totalSumSquares <= eps
            rSquared = nan;
            return
        end

        rSquared = 1 - sum(residual .^ 2) / totalSumSquares;
        end

        function [largestDelta, largestDeltaIndex] = largest_adjacent_delta(values)
        deltas = abs(diff(double(values(:))));
        deltas(~isfinite(deltas)) = inf;

        if isempty(deltas)
            largestDelta = nan;
            largestDeltaIndex = nan;
            return
        end

        [largestDelta, largestDeltaIndex] = max(deltas);
        end

        function deltaLimit = calculate_delta_limit( ...
                responseSpan, observedOutputStep, numericalFloor, sampleTimeSeconds, tauSeconds)
        if ~(isfinite(responseSpan) && responseSpan > 0)
            deltaLimit = max([10 * observedOutputStep, numericalFloor]);
            return
        end

        plantOneSampleDelta = responseSpan * (1 - exp(-sampleTimeSeconds / tauSeconds));
        rawLimit = max([0.25 * responseSpan, 6 * plantOneSampleDelta, ...
            10 * observedOutputStep, numericalFloor]);
        deltaLimit = min(rawLimit, 1.25 * responseSpan);
        end

        function print_result(statusText, label, detail)
        fprintf("  [%s] %s -- %s\n", statusText, label, detail);
        end

        function marker = pass_fail_marker(passed)
        if passed
            marker = "✅";
            return
        end

        marker = "❌";
        end

        function plot_output_sanity( ...
                tSeconds, uMeasured, yMeasured, steadyMedians, steadyStarts, steadyEnds, ...
                deltaLimit, actuatorUnits, outputUnits)
        figure("Name", "Output Sanity Staircase", "NumberTitle", "off");

        subplot(3, 1, 1);
        stairs(tSeconds, uMeasured, "Color", [0.45 0.45 0.45], "LineWidth", 1.1);
        title("Applied Stair Input");
        ylabel(sprintf("Input (%s)", actuatorUnits));
        grid on;

        subplot(3, 1, 2);
        plot(tSeconds, yMeasured, "b", "LineWidth", 1.2);
        hold on;
        for plateauIndex = 1:numel(steadyMedians)
            plot(tSeconds([steadyStarts(plateauIndex), steadyEnds(plateauIndex)]), ...
                [steadyMedians(plateauIndex), steadyMedians(plateauIndex)], ...
                "k", "LineWidth", 1.6);
        end
        title("Measured Output");
        ylabel(sprintf("Output (%s)", outputUnits));
        grid on;

        subplot(3, 1, 3);
        sampleDelta = abs(diff(double(yMeasured(:))));
        plot(tSeconds(1:end - 1), sampleDelta, "r", "LineWidth", 1.1);
        hold on;
        yline(deltaLimit, "--k", "Delta limit", "LineWidth", 1.0);
        title("One-Sample Output Delta");
        xlabel("Time (seconds)");
        ylabel(sprintf("|Delta output| (%s/sample)", outputUnits));
        grid on;
        end

        function text = format_number_path(values)
        values = double(values(:));
        parts = strings(numel(values), 1);

        for valueIndex = 1:numel(values)
            parts(valueIndex) = sprintf("%.4g", values(valueIndex));
        end

        text = strjoin(parts, " -> ");
        end

        function values = finite_values(values)
        values = double(values(:));
        values = values(isfinite(values));
        end

        function value = finite_min(values)
        values = OutputSanityAnalysis.finite_values(values);

        if isempty(values)
            value = nan;
            return
        end

        value = min(values);
        end

        function value = finite_max(values)
        values = OutputSanityAnalysis.finite_values(values);

        if isempty(values)
            value = nan;
            return
        end

        value = max(values);
        end

        function value = finite_range(values)
        value = OutputSanityAnalysis.finite_max(values) - ...
            OutputSanityAnalysis.finite_min(values);
        end

        function value = finite_median(values)
        values = OutputSanityAnalysis.finite_values(values);

        if isempty(values)
            value = nan;
            return
        end

        value = median(values);
        end

        function sigma = robust_sigma(values)
        values = OutputSanityAnalysis.finite_values(values);

        if isempty(values)
            sigma = nan;
            return
        end

        medianValue = median(values);
        sigma = 1.4826 * median(abs(values - medianValue));
        end

        function coverageFraction = three_sigma_coverage(values, centerValue, sigma)
        values = OutputSanityAnalysis.finite_values(values);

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

        function observedOutputStep = smallest_nonzero_observed_step(values)
        values = unique(sort(OutputSanityAnalysis.finite_values(values)));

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

        function numericalFloor = output_numerical_floor(values)
        values = OutputSanityAnalysis.finite_values(values);

        if isempty(values)
            numericalFloor = eps;
            return
        end

        numericalFloor = max(eps, 1e-9 * max([1; abs(values)]));
        end
    end
end
