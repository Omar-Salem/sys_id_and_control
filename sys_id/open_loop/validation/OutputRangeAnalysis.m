classdef OutputRangeAnalysis
    properties (Access = private)
        Policy
        Config
        Protocol
        SystemDynamics
    end

    methods
        function obj = OutputRangeAnalysis(policy, cfg, protocol, systemDynamics)
        arguments
            policy
            cfg
            protocol
            systemDynamics
        end

        obj.Policy = policy;
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.SystemDynamics = systemDynamics;
        end

        function result = run(obj)
        cfg = obj.Config;
        settings = obj.build_settings();
        inputLevels = obj.validated_input_levels( ...
            obj.Policy.input_levels(cfg, settings.InputStepFraction));
        stopCondition = OutputRangeAnalysis.validated_stop_condition( ...
            obj.Policy.stop_condition(cfg));

        obj.print_acquisition_summary(inputLevels, settings, stopCondition);
        acquisition = obj.acquire_output_range(inputLevels, settings, stopCondition);
        rangeMetrics = OutputRangeAnalysis.analyze_acquisition( ...
            acquisition, ...
            settings);
        result = OutputRangeAnalysis.build_result( ...
            acquisition, ...
            rangeMetrics);

        obj.print_range_summary(result);
        OutputRangeAnalysis.plot_output_range( ...
            result, ...
            core.SignalConfig.primary_input_units(cfg), ...
            core.SignalConfig.primary_output_units(cfg));
        end
    end

    methods (Access = private)
        function settings = build_settings(obj)
        sampleRateHz = obj.Config.mcu.sampleRateHz;
        inputStepFraction = 0.01;
        settlingTimeMultiplier = 5;
        steadyWindowFraction = 0.2;

        settings = struct( ...
            "SampleRateHz", sampleRateHz, ...
            "InputStepFraction", inputStepFraction, ...
            "SettlingTimeMultiplier", settlingTimeMultiplier, ...
            "SteadyWindowFraction", steadyWindowFraction, ...
            "PlateauDurationSeconds", ...
            settlingTimeMultiplier * obj.SystemDynamics.SettlingTime);
        end

        function inputLevels = validated_input_levels(obj, inputLevels)
        inputLevels = core.ActuatorInput.cast_actuator_input_values( ...
            obj.Config.actuators, ...
            inputLevels);
        inputLevels = unique(inputLevels(:), "stable");

        if numel(inputLevels) >= 1
            return
        end

        error("OutputRange:EmptyInputLevels", ...
            "Output range policy must provide at least one command level.");
        end

        function print_acquisition_summary(obj, inputLevels, settings, stopCondition)
        cfg = obj.Config;
        inputStep = OutputRangeAnalysis.smallest_input_step(inputLevels);

        fprintf("\n===================================================\n");
        fprintf("    OUTPUT RANGE ACQUISITION                        \n");
        fprintf("===================================================\n");
        fprintf("MCU endpoint              : %s:%d\n", ...
            core.Firmware.describe_mcu_endpoint(cfg.mcu), ...
            cfg.mcu.port);
        fprintf("Sample rate               : %.2f Hz\n", settings.SampleRateHz);
        fprintf("Command range             : %.2f -> %.2f %s\n", ...
            inputLevels(1), ...
            inputLevels(end), ...
            core.SignalConfig.primary_input_units(cfg));
        fprintf("Command step              : %.2f %s (%.2f%% of input range)\n", ...
            inputStep, ...
            core.SignalConfig.primary_input_units(cfg), ...
            100 * settings.InputStepFraction);
        fprintf("Command level count       : %.0f\n", numel(inputLevels));
        fprintf("Plateau duration          : %.2f s\n", settings.PlateauDurationSeconds);
        fprintf("Steady-state window       : final %.1f%% of each plateau\n", ...
            100 * settings.SteadyWindowFraction);

        if stopCondition.Enabled
            fprintf("Stop condition            : output %s %.6g %s (%s)\n", ...
                OutputRangeAnalysis.stop_comparison_text(stopCondition.Comparison), ...
                stopCondition.OutputThreshold, ...
                core.SignalConfig.primary_output_units(cfg), ...
                stopCondition.Description);
        else
            fprintf("Stop condition            : none\n");
        end

        fprintf("===================================================\n\n");
        end

        function acquisition = acquire_output_range(obj, inputLevels, settings, stopCondition)
        runName = "output range staircase";

        if stopCondition.Enabled
            acquisition = obj.acquire_stopped_staircase( ...
                inputLevels, ...
                settings, ...
                stopCondition, ...
                runName);
            return
        end

        acquisition = obj.acquire_full_staircase(inputLevels, settings, runName);
        end

        function acquisition = acquire_full_staircase(obj, inputLevels, settings, runName)
        staircase = OutputRangeAnalysis.build_staircase( ...
            inputLevels, ...
            settings.PlateauDurationSeconds, ...
            settings.SampleRateHz, ...
            runName);
        rawRun = core.RunAcquisition.acquire_raw_run( ...
            obj.Config, ...
            obj.Protocol, ...
            staircase.InputVector, ...
            runName);
        OutputRangeAnalysis.report_output_sanity_warning( ...
            rawRun, ...
            runName, ...
            obj.Config.validation.outputSanity);

        acquisition = struct( ...
            "RawRuns", {{rawRun}}, ...
            "Staircase", staircase, ...
            "TimeSeconds", core.RunData.elapsed_time_seconds(rawRun.t), ...
            "MeasuredInput", rawRun.u(:), ...
            "MeasuredOutput", core.RunData.primary_output(rawRun), ...
            "StopSummary", OutputRangeAnalysis.make_stop_summary(false, "", nan));
        end

        function acquisition = acquire_stopped_staircase( ...
                obj, inputLevels, settings, stopCondition, runName)
        samplesPerLevel = max(1, ceil( ...
            settings.PlateauDurationSeconds * settings.SampleRateHz));
        rawRuns = cell(numel(inputLevels), 1);
        inputSegments = cell(numel(inputLevels), 1);
        outputSegments = cell(numel(inputLevels), 1);
        acquiredInputLevels = zeros(numel(inputLevels), 1);
        samplesPerInput = zeros(numel(inputLevels), 1);
        acquiredLevelCount = 0;
        stopReached = false;
        stopOutput = nan;

        for inputIndex = 1:numel(inputLevels)
            inputLevel = inputLevels(inputIndex);
            appliedInput = core.ActuatorInput.cast_actuator_input_values( ...
                obj.Config.actuators, ...
                repmat(inputLevel, samplesPerLevel, 1));
            levelRunName = sprintf( ...
                "%s command %.0f", ...
                runName, ...
                inputLevel);
            rawRun = core.RunAcquisition.acquire_raw_run( ...
                obj.Config, ...
                obj.Protocol, ...
                appliedInput, ...
                levelRunName);
            OutputRangeAnalysis.report_output_sanity_warning( ...
                rawRun, ...
                levelRunName, ...
                obj.Config.validation.outputSanity);

            acquiredLevelCount = acquiredLevelCount + 1;
            rawRuns{acquiredLevelCount} = rawRun;
            inputSegments{acquiredLevelCount} = rawRun.u(:);
            outputSegments{acquiredLevelCount} = ...
                core.RunData.primary_output(rawRun);
            acquiredInputLevels(acquiredLevelCount) = inputLevel;
            samplesPerInput(acquiredLevelCount) = size(rawRun.y, 1);
            [stopReached, stopOutput] = OutputRangeAnalysis.output_stop_reached( ...
                core.RunData.primary_output(rawRun), ...
                stopCondition);

            if stopReached
                fprintf("Output range stop reached at command %.0f %s; output %.6g %s.\n", ...
                    inputLevel, ...
                    char(string(core.SignalConfig.primary_input_units(obj.Config))), ...
                    stopOutput, ...
                    char(string(core.SignalConfig.primary_output_units(obj.Config))));
                break
            end
        end

        rawRuns = rawRuns(1:acquiredLevelCount);
        inputSegments = inputSegments(1:acquiredLevelCount);
        outputSegments = outputSegments(1:acquiredLevelCount);
        acquiredInputLevels = acquiredInputLevels(1:acquiredLevelCount);
        samplesPerInput = samplesPerInput(1:acquiredLevelCount);
        measuredInput = vertcat(inputSegments{:});
        measuredOutput = vertcat(outputSegments{:});
        staircase = OutputRangeAnalysis.build_segmented_staircase( ...
            runName, ...
            measuredInput, ...
            acquiredInputLevels, ...
            samplesPerInput);
        timeSeconds = ((0:(numel(measuredOutput) - 1)).' / settings.SampleRateHz);

        acquisition = struct( ...
            "RawRuns", {rawRuns}, ...
            "Staircase", staircase, ...
            "TimeSeconds", timeSeconds, ...
            "MeasuredInput", measuredInput, ...
            "MeasuredOutput", measuredOutput, ...
            "StopSummary", OutputRangeAnalysis.make_stop_summary( ...
                stopReached, ...
                stopCondition.Description, ...
                stopOutput));
        end

        function print_range_summary(obj, result)
        cfg = obj.Config;
        fprintf('\n===================================================\n');
        fprintf('    PLANT OUTPUT RANGE                             \n');
        fprintf('===================================================\n');
        fprintf('First meaningful output : %.6g %s\n', ...
            result.FirstMeaningfulOutput, ...
            core.SignalConfig.primary_output_units(cfg));
        fprintf('Observed output min      : %.6g %s\n', ...
            result.ObservedMinimumPlantOutput, ...
            core.SignalConfig.primary_output_units(cfg));
        fprintf('Observed output max      : %.6g %s\n', ...
            result.ObservedMaximumPlantOutput, ...
            core.SignalConfig.primary_output_units(cfg));
        fprintf('Inactive baseline       : %.6g %s\n', ...
            result.InactiveBaselineOutput, ...
            core.SignalConfig.primary_output_units(cfg));
        fprintf('Acquired command range  : %.2f -> %.2f %s\n', ...
            result.DiscoveredInputs(1), ...
            result.DiscoveredInputs(end), ...
            core.SignalConfig.primary_input_units(cfg));

        if result.StopSummary.Reached
            fprintf('Stop condition          : reached (%s), output %.6g %s\n', ...
                result.StopSummary.Description, ...
                result.StopSummary.Output, ...
                core.SignalConfig.primary_output_units(cfg));
        else
            fprintf('Stop condition          : not reached\n');
        end

        fprintf('===================================================\n\n');
        end
    end

    methods (Static, Access = private)
        function stopCondition = validated_stop_condition(stopCondition)
        requiredNames = ["Enabled"; "OutputThreshold"; "Comparison"; "Description"];
        actualNames = string(fieldnames(stopCondition));
        missingNames = setdiff(requiredNames, actualNames);

        if ~isempty(missingNames)
            error("OutputRange:InvalidStopCondition", ...
                "Output range stop condition is missing field '%s'.", ...
                missingNames(1));
        end

        stopCondition.Enabled = logical(stopCondition.Enabled);
        stopCondition.Description = string(stopCondition.Description);

        if ~isscalar(stopCondition.Enabled)
            error("OutputRange:InvalidStopCondition", ...
                "Output range stop condition Enabled field must be scalar.");
        end

        if ~stopCondition.Enabled
            stopCondition.OutputThreshold = nan;
            stopCondition.Comparison = "none";
            return
        end

        if ~isfinite(stopCondition.OutputThreshold)
            error("OutputRange:InvalidStopCondition", ...
                "Enabled output range stop condition needs a finite threshold.");
        end

        stopCondition.Comparison = OutputRangeAnalysis.validated_stop_comparison( ...
            stopCondition.Comparison);
        end

        function comparison = validated_stop_comparison(comparison)
        comparison = string(comparison);
        validComparisons = [ ...
            "above_or_equal", ...
            "below_or_equal", ...
            "absolute_below_or_equal"];

        if isscalar(comparison) && any(comparison == validComparisons)
            return
        end

        error("OutputRange:InvalidStopCondition", ...
            "Output range stop comparison must be above_or_equal, below_or_equal, or absolute_below_or_equal.");
        end

        function rangeMetrics = analyze_acquisition( ...
                acquisition, settings)
        [discoveredInputs, discoveredOutputs] = ...
            OutputRangeAnalysis.extract_steady_output_by_input( ...
                acquisition.Staircase, ...
                acquisition.MeasuredOutput, ...
                settings.SteadyWindowFraction);
        [inactiveBaselineOutput, firstMeaningfulOutput, responsePolarity] = ...
            OutputRangeAnalysis.first_meaningful_output( ...
                acquisition.MeasuredOutput, ...
                acquisition.Staircase, ...
                settings.SteadyWindowFraction, ...
                discoveredOutputs);

        rangeMetrics = struct( ...
            "DiscoveredInputs", discoveredInputs, ...
            "DiscoveredOutputs", discoveredOutputs, ...
            "InactiveBaselineOutput", inactiveBaselineOutput, ...
            "FirstMeaningfulOutput", firstMeaningfulOutput, ...
            "ObservedMinimumPlantOutput", min(discoveredOutputs), ...
            "ObservedMaximumPlantOutput", max(discoveredOutputs), ...
            "ResponsePolarity", responsePolarity);
        end

        function result = build_result(acquisition, rangeMetrics)
        result = struct( ...
            "RawRuns", acquisition.RawRuns, ...
            "Staircase", acquisition.Staircase, ...
            "TimeSeconds", acquisition.TimeSeconds, ...
            "MeasuredInput", acquisition.MeasuredInput, ...
            "MeasuredOutput", acquisition.MeasuredOutput, ...
            "DiscoveredInputs", rangeMetrics.DiscoveredInputs, ...
            "DiscoveredOutputs", rangeMetrics.DiscoveredOutputs, ...
            "InactiveBaselineOutput", rangeMetrics.InactiveBaselineOutput, ...
            "FirstMeaningfulOutput", rangeMetrics.FirstMeaningfulOutput, ...
            "ObservedMinimumPlantOutput", rangeMetrics.ObservedMinimumPlantOutput, ...
            "ObservedMaximumPlantOutput", rangeMetrics.ObservedMaximumPlantOutput, ...
            "ResponsePolarity", rangeMetrics.ResponsePolarity, ...
            "StopSummary", acquisition.StopSummary);
        end

        function inputStep = smallest_input_step(inputLevels)
        if numel(inputLevels) < 2
            inputStep = nan;
            return
        end

        inputStep = min(abs(diff(inputLevels(:))));
        end

        function text = stop_comparison_text(comparison)
        comparison = string(comparison);
        if comparison == "above_or_equal"
            text = ">=";
            return
        end

        if comparison == "absolute_below_or_equal"
            text = "abs <=";
            return
        end

        text = "<=";
        end

        function staircase = build_staircase( ...
                inputLevels, levelDurationsSeconds, sampleRateHz, staircaseName)
        inputLevels = inputLevels(:);
        levelCount = numel(inputLevels);

        if levelCount < 1
            error("OutputRange:EmptyStaircase", ...
                "Output range staircase '%s' requires at least one command level.", ...
                char(staircaseName));
        end

        if ~isfinite(sampleRateHz) || sampleRateHz <= 0
            error("OutputRange:InvalidStaircaseSampleRate", ...
                "Output range staircase '%s' sampleRateHz must be positive and finite.", ...
                char(staircaseName));
        end

        levelDurationsSeconds = levelDurationsSeconds(:);
        if isscalar(levelDurationsSeconds)
            levelDurationsSeconds = repmat(levelDurationsSeconds, levelCount, 1);
        end

        if numel(levelDurationsSeconds) ~= levelCount || ...
                any(~isfinite(levelDurationsSeconds)) || any(levelDurationsSeconds <= 0)
            error("OutputRange:InvalidStaircaseDurations", ...
                "Output range staircase '%s' durations must be positive finite values for every command level.", ...
                char(staircaseName));
        end

        samplesPerLevel = ceil(levelDurationsSeconds * sampleRateHz);
        sampleCount = sum(samplesPerLevel);
        inputVector = zeros(sampleCount, 1, class(inputLevels));
        writeIndex = 1;

        for levelIndex = 1:levelCount
            levelSampleCount = samplesPerLevel(levelIndex);
            inputVector(writeIndex:(writeIndex + levelSampleCount - 1)) = ...
                inputLevels(levelIndex);
            writeIndex = writeIndex + levelSampleCount;
        end

        staircase = OutputRangeAnalysis.build_segmented_staircase( ...
            staircaseName, ...
            inputVector, ...
            inputLevels(:), ...
            samplesPerLevel);
        end

        function staircase = build_segmented_staircase( ...
                staircaseName, inputVector, inputLevels, samplesPerInput)
        samplesPerInput = samplesPerInput(:);
        inputEndIndices = cumsum(samplesPerInput);
        inputStartIndices = inputEndIndices - samplesPerInput + 1;

        staircase = struct();
        staircase.Name = string(staircaseName);
        staircase.InputVector = inputVector(:);
        staircase.InputValues = inputLevels(:);
        staircase.SamplesPerInput = samplesPerInput;
        staircase.InputStartIndices = inputStartIndices;
        staircase.InputEndIndices = inputEndIndices;
        end

        function report_output_sanity_warning(rawRun, runName, outputSanity)
        try
            core.RunValidator.validate_output_sanity(rawRun, runName, outputSanity);
        catch exception
            warning("OutputRange:OutputSanityWarning", ...
                "Output range run completed, but output sanity reported: %s", ...
                exception.message);
        end
        end

        function [discoveredInputs, discoveredOutputs] = extract_steady_output_by_input( ...
                staircase, yMeasured, steadyWindowFraction)
        discoveredInputs = zeros(numel(staircase.InputValues), 1);
        discoveredOutputs = zeros(numel(staircase.InputValues), 1);

        for inputIndex = 1:numel(staircase.InputValues)
            steadyIndices = OutputRangeAnalysis.steady_indices_for_input_segment( ...
                staircase, ...
                inputIndex, ...
                steadyWindowFraction);
            steadyOutput = yMeasured(steadyIndices);

            discoveredInputs(inputIndex) = staircase.InputValues(inputIndex);
            discoveredOutputs(inputIndex) = median(steadyOutput);
        end
        end

        function [inactiveBaselineOutput, firstMeaningfulOutput, responsePolarity] = first_meaningful_output( ...
                yMeasured, staircase, steadyWindowFraction, discoveredOutputs)
        inactiveSteadyIndices = OutputRangeAnalysis.steady_indices_for_input_segment( ...
            staircase, ...
            1, ...
            steadyWindowFraction);
        inactiveSteadyOutput = yMeasured(inactiveSteadyIndices);
        inactiveBaselineOutput = median(inactiveSteadyOutput);
        minimumDetectableOutputChange = ...
            OutputRangeAnalysis.calculate_minimum_detectable_output_change( ...
                inactiveSteadyOutput, ...
                yMeasured);
        responsePolarity = OutputRangeAnalysis.infer_response_polarity( ...
            inactiveBaselineOutput, ...
            discoveredOutputs);
        firstMeaningfulOutput = inactiveBaselineOutput + ...
            responsePolarity * minimumDetectableOutputChange;
        end

        function responsePolarity = infer_response_polarity( ...
                inactiveBaselineOutput, discoveredOutputs)
        outputOffsets = discoveredOutputs(:) - inactiveBaselineOutput;
        finiteOffsets = outputOffsets(isfinite(outputOffsets));

        if isempty(finiteOffsets)
            responsePolarity = 0;
            return
        end

        [~, strongestOffsetIndex] = max(abs(finiteOffsets));
        responsePolarity = sign(finiteOffsets(strongestOffsetIndex));
        end

        function steadyIndices = steady_indices_for_input_segment( ...
                staircase, inputIndex, steadyWindowFraction)
        segmentSampleCount = staircase.SamplesPerInput(inputIndex);
        segmentStartIndex = staircase.InputStartIndices(inputIndex);
        segmentEndIndex = staircase.InputEndIndices(inputIndex);
        steadySampleCount = max(2, round(segmentSampleCount * steadyWindowFraction));
        steadyStartIndex = max(1, segmentSampleCount - steadySampleCount + 1);
        steadyIndices = (segmentStartIndex + steadyStartIndex - 1):segmentEndIndex;
        end

        function minimumDetectableOutputChange = calculate_minimum_detectable_output_change( ...
                baselineValues, allOutputValues)
        baselineValues = baselineValues(:);
        baselineRelativeValues = baselineValues - median(baselineValues);
        robustStd = OutputRangeAnalysis.robust_std_from_mad(baselineRelativeValues);
        p95AbsoluteDeviation = OutputRangeAnalysis.local_percentile( ...
            abs(baselineRelativeValues), ...
            95);
        observedOutputStep = OutputRangeAnalysis.smallest_nonzero_observed_step(baselineValues);
        allOutputValues = allOutputValues(:);
        outputSpan = max(allOutputValues) - min(allOutputValues);
        numericalFloor = max([ ...
            eps, ...
            1e-9 * max(1, abs(outputSpan)), ...
            1e-12 * max(1, max(abs(allOutputValues)))]);

        minimumDetectableOutputChange = max([ ...
            6 * robustStd, ...
            1.5 * p95AbsoluteDeviation, ...
            2 * observedOutputStep, ...
            numericalFloor]);
        end

        function robustStd = robust_std_from_mad(values)
        values = values(:);
        absoluteDeviation = abs(values - median(values));
        robustStd = 1.4826 * median(absoluteDeviation);
        end

        function value = local_percentile(values, percentile)
        values = sort(values(:), "ascend");

        if isempty(values)
            value = nan;
            return
        end

        if isscalar(values)
            value = values(1);
            return
        end

        position = 1 + (numel(values) - 1) * percentile / 100;
        lowerIndex = floor(position);
        upperIndex = ceil(position);

        if lowerIndex == upperIndex
            value = values(lowerIndex);
            return
        end

        fraction = position - lowerIndex;
        value = values(lowerIndex) + fraction * (values(upperIndex) - values(lowerIndex));
        end

        function observedOutputStep = smallest_nonzero_observed_step(values)
        values = unique(sort(values(:)));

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

        function [stopReached, stopOutput] = output_stop_reached(outputValues, stopCondition)
        outputValues = outputValues(:);
        finiteOutputValues = outputValues(isfinite(outputValues));

        if isempty(finiteOutputValues)
            stopReached = false;
            stopOutput = nan;
            return
        end

        if stopCondition.Comparison == "above_or_equal"
            stopReached = any(finiteOutputValues >= stopCondition.OutputThreshold);
            stopOutput = max(finiteOutputValues);
            return
        end

        if stopCondition.Comparison == "absolute_below_or_equal"
            absoluteOutputValues = abs(finiteOutputValues);
            stopReached = any(absoluteOutputValues <= stopCondition.OutputThreshold);
            [~, stopOutputIndex] = min(absoluteOutputValues);
            stopOutput = finiteOutputValues(stopOutputIndex);
            return
        end

        stopReached = any(finiteOutputValues <= stopCondition.OutputThreshold);
        stopOutput = min(finiteOutputValues);
        end

        function stopSummary = make_stop_summary(reached, description, output)
        stopSummary = struct( ...
            "Reached", logical(reached), ...
            "Description", string(description), ...
            "Output", output);
        end

        function plot_output_range(result, actuatorUnits, outputUnits)
        figure('Name', 'Output Range', 'NumberTitle', 'off');

        subplot(2, 1, 1);
        yyaxis left;
        stairs( ...
            result.TimeSeconds, ...
            result.MeasuredInput, ...
            'Color', ...
            [0.45 0.45 0.45], ...
            'LineWidth', ...
            1.1);
        ylabel(sprintf('Input (%s)', actuatorUnits));

        yyaxis right;
        plot(result.TimeSeconds, result.MeasuredOutput, 'b', 'LineWidth', 1.3);
        title('Time Domain Staircase Sweep');
        xlabel('Time (seconds)');
        ylabel(sprintf('Output (%s)', outputUnits));
        grid on;

        subplot(2, 1, 2);
        plot( ...
            result.DiscoveredInputs, ...
            result.DiscoveredOutputs, ...
            'r-o', ...
            'LineWidth', ...
            2, ...
            'MarkerFaceColor', ...
            'r', ...
            'MarkerSize', ...
            6);
        yline(result.ObservedMaximumPlantOutput, '--k', 'Observed max');
        yline(result.ObservedMinimumPlantOutput, '--k', 'Observed min');
        yline(result.FirstMeaningfulOutput, ':k', 'First meaningful output');
        title('Static Characteristic: Command vs Steady-State Output');
        xlabel(sprintf('Actuator input command (%s)', actuatorUnits));
        ylabel(sprintf('Terminal steady-state output (%s)', outputUnits));
        grid on;
        end
    end
end
