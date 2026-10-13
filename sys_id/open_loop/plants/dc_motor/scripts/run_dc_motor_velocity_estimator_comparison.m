clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = config.ProjectConfig.build_cfg(configPath);
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, ...
    cfg.outputs);
[appliedInput, phases] = build_comparison_profile(cfg);

methodNames = ["T method"; "M method"; "Hybrid"];
firmwareEnvironments = ["t_method"; "m_method"; "hybrid"];
runData = cell(numel(methodNames), 1);
runMetrics = repmat(empty_metrics(), numel(methodNames), 1);

fprintf("\nDC motor velocity estimator comparison\n");
fprintf("Profile duration per build: %.1f s; profile repeats twice.\n", ...
    numel(appliedInput) / cfg.mcu.sampleRateHz);
fprintf("The script compares the filtered velocity output used by the controller.\n");
fprintf("It does not use the encoder diagnostics firmware or raw diagnostic output.\n");

for methodIndex = 1:numel(methodNames)
    methodName = methodNames(methodIndex);
    firmwareEnvironment = firmwareEnvironments(methodIndex);
    fprintf("\nFlash %s firmware before continuing.\n", methodName);
    fprintf("From firmware/plants/dc_motor/dc_motor_open_loop run:\n");
    fprintf("  pio run -e %s -t upload\n", firmwareEnvironment);
    input([ ...
        "Press Enter after flashing, once the motor is stopped and has " ...
        "returned to a comparable temperature: "], "s");

    runName = "Velocity estimator comparison: " + methodName;
    rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
        cfg, ...
        protocol, ...
        appliedInput, ...
        runName);

    timeSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
    filteredVelocityRadPerSec = signals.RunData.primary_output(rawRun);
    measuredCommand = rawRun.u(:);
    runData{methodIndex} = struct( ...
        "TimeSeconds", timeSeconds, ...
        "FilteredVelocityRadPerSec", filteredVelocityRadPerSec(:), ...
        "Command", measuredCommand);
    runMetrics(methodIndex) = calculate_run_metrics( ...
        timeSeconds, ...
        filteredVelocityRadPerSec(:), ...
        phases);
end

summary = build_summary(methodNames, runMetrics);
pairwiseAgreement = build_pairwise_agreement(methodNames, runData);

fprintf("\nController-facing signal comparison\n");
disp(summary);
fprintf("Pairwise signal disagreement (not an accuracy/error measure)\n");
disp(pairwiseAgreement);

plot_controller_facing_signals( ...
    methodNames, ...
    runData, ...
    config.SignalConfig.primary_input_units(cfg), ...
    config.SignalConfig.primary_output_units(cfg));
plot_comparison_metrics(methodNames, summary);

fprintf([ ...
    "\nNo independent speed reference is available, so absolute speed error " ...
    "cannot be calculated. Command-to-signal delays include motor response, " ...
    "estimator behavior, and the configured measurement filter.\n"]);

function [appliedInput, phases] = build_comparison_profile(cfg)
inputLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
if inputLimits(1) >= 0 || inputLimits(2) <= 0
    error("VelocityEstimatorComparison:BidirectionalInputRequired", ...
        "The comparison profile requires positive and negative motor commands.");
end

commandFractions = [ ...
    0; 0.15; 0.30; 0.45; 0.30; 0.15; 0; ...
    -0.15; -0.30; -0.45; -0.30; -0.15; 0.30; -0.30; 0];
durationSeconds = 3 * ones(size(commandFractions));
cycleCount = 2;
phaseCount = numel(commandFractions) * cycleCount;
phases = repmat(empty_phase(), phaseCount, 1);
inputSegments = cell(phaseCount, 1);
sampleIndex = 1;
phaseIndex = 1;

for cycleIndex = 1:cycleCount
    for templateIndex = 1:numel(commandFractions)
        fraction = commandFractions(templateIndex);
        if fraction >= 0
            command = fraction * inputLimits(2);
        else
            command = abs(fraction) * inputLimits(1);
        end

        sampleCount = max(1, round( ...
            durationSeconds(templateIndex) * cfg.mcu.sampleRateHz));
        inputSegments{phaseIndex} = ...
            signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, ...
            repmat(command, sampleCount, 1));
        phases(phaseIndex) = struct( ...
            "StartIndex", sampleIndex, ...
            "EndIndex", sampleIndex + sampleCount - 1, ...
            "Command", inputSegments{phaseIndex}(1), ...
            "IsRest", fraction == 0, ...
            "IsSteadyHold", fraction ~= 0, ...
            "IsReversal", templateIndex > 1 && ...
                commandFractions(templateIndex - 1) * fraction < 0);

        sampleIndex = sampleIndex + sampleCount;
        phaseIndex = phaseIndex + 1;
    end
end

appliedInput = vertcat(inputSegments{:});
end

function phase = empty_phase()
phase = struct( ...
    "StartIndex", 0, ...
    "EndIndex", 0, ...
    "Command", 0, ...
    "IsRest", false, ...
    "IsSteadyHold", false, ...
    "IsReversal", false);
end

function metrics = empty_metrics()
metrics = struct( ...
    "SteadySignalVariationMedianRadPerSec", nan, ...
    "SteadySignalVariationP95RadPerSec", nan, ...
    "ZeroCommandRmsRadPerSec", nan, ...
    "CommandStepMidpointDelayMedianSeconds", nan, ...
    "ReversalSignDelayMedianSeconds", nan, ...
    "SteadyOutputSpanRadPerSec", nan, ...
    "DetectedCommandSteps", 0, ...
    "DetectedReversals", 0);
end

function metrics = calculate_run_metrics(timeSeconds, velocity, phases)
steadySignalVariation = zeros(0, 1);
steadyCenters = zeros(0, 1);
zeroCommandSamples = zeros(0, 1);

for phaseIndex = 1:numel(phases)
    phase = phases(phaseIndex);
    sampleIndices = final_phase_window(phase, 0.6);
    phaseVelocity = velocity(sampleIndices);

    if phase.IsSteadyHold
        phaseCenter = median(phaseVelocity);
        steadyCenters(end + 1, 1) = phaseCenter; %#ok<AGROW>
        steadySignalVariation(end + 1, 1) = ...
            robust_sigma(phaseVelocity - phaseCenter); %#ok<AGROW>
    elseif phase.IsRest
        zeroCommandSamples = [zeroCommandSamples; phaseVelocity]; %#ok<AGROW>
    end
end

if isempty(steadySignalVariation)
    steadySignalVariationMedian = nan;
    steadySignalVariationP95 = nan;
else
    steadySignalVariationMedian = median(steadySignalVariation);
    steadySignalVariationP95 = prctile(steadySignalVariation, 95);
end

if isempty(zeroCommandSamples)
    zeroCommandRms = nan;
else
    zeroCommandRms = sqrt(mean(zeroCommandSamples .^ 2));
end

commandStepDelays = zeros(0, 1);
reversalDelays = zeros(0, 1);
directionThreshold = max(3 * steadySignalVariationMedian, eps);

for phaseIndex = 2:numel(phases)
    previousPhase = phases(phaseIndex - 1);
    phase = phases(phaseIndex);
    previousVelocity = velocity(final_phase_window(previousPhase, 0.65));
    phaseVelocity = velocity(final_phase_window(phase, 0.65));
    initialLevel = median(previousVelocity);
    finalLevel = median(phaseVelocity);
    levelChange = finalLevel - initialLevel;

    if abs(levelChange) > max(4 * steadySignalVariationMedian, eps)
        midpoint = initialLevel + 0.5 * levelChange;
        crossingIndex = find_sustained_midpoint_crossing( ...
            velocity, ...
            phase.StartIndex, ...
            phase.EndIndex, ...
            midpoint, ...
            sign(levelChange));
        if isfinite(crossingIndex)
            commandStepDelays(end + 1, 1) = ...
                timeSeconds(crossingIndex) - timeSeconds(phase.StartIndex); %#ok<AGROW>
        end
    end

    if phase.IsReversal
        crossingIndex = find_sustained_direction_crossing( ...
            velocity, ...
            phase.StartIndex, ...
            phase.EndIndex, ...
            sign(phase.Command), ...
            directionThreshold);
        if isfinite(crossingIndex)
            reversalDelays(end + 1, 1) = ...
                timeSeconds(crossingIndex) - timeSeconds(phase.StartIndex); %#ok<AGROW>
        end
    end
end

if isempty(steadyCenters)
    steadyOutputSpan = nan;
else
    steadyOutputSpan = max(steadyCenters) - min(steadyCenters);
end

metrics = struct( ...
    "SteadySignalVariationMedianRadPerSec", steadySignalVariationMedian, ...
    "SteadySignalVariationP95RadPerSec", steadySignalVariationP95, ...
    "ZeroCommandRmsRadPerSec", zeroCommandRms, ...
    "CommandStepMidpointDelayMedianSeconds", median_or_nan(commandStepDelays), ...
    "ReversalSignDelayMedianSeconds", median_or_nan(reversalDelays), ...
    "SteadyOutputSpanRadPerSec", steadyOutputSpan, ...
    "DetectedCommandSteps", numel(commandStepDelays), ...
    "DetectedReversals", numel(reversalDelays));
end

function sampleIndices = final_phase_window(phase, startFraction)
phaseLength = phase.EndIndex - phase.StartIndex + 1;
windowStart = phase.StartIndex + floor(startFraction * phaseLength);
windowStart = min(windowStart, phase.EndIndex);
sampleIndices = windowStart:phase.EndIndex;
end

function sigma = robust_sigma(values)
values = values(:);
sigma = 1.4826 * median(abs(values - median(values)));
end

function crossingIndex = find_sustained_midpoint_crossing( ...
        signal, startIndex, endIndex, threshold, direction)
crossingIndex = nan;
for sampleIndex = startIndex:(endIndex - 2)
    samples = signal(sampleIndex:(sampleIndex + 2));
    if direction > 0 && all(samples >= threshold)
        crossingIndex = sampleIndex;
        return
    end
    if direction < 0 && all(samples <= threshold)
        crossingIndex = sampleIndex;
        return
    end
end
end

function crossingIndex = find_sustained_direction_crossing( ...
        signal, startIndex, endIndex, direction, threshold)
crossingIndex = nan;
for sampleIndex = startIndex:(endIndex - 2)
    samples = signal(sampleIndex:(sampleIndex + 2));
    if direction > 0 && all(samples >= threshold)
        crossingIndex = sampleIndex;
        return
    end
    if direction < 0 && all(samples <= -threshold)
        crossingIndex = sampleIndex;
        return
    end
end
end

function value = median_or_nan(values)
if isempty(values)
    value = nan;
else
    value = median(values);
end
end

function summary = build_summary(methodNames, metrics)
summary = table( ...
    methodNames, ...
    [metrics.SteadySignalVariationMedianRadPerSec].', ...
    [metrics.SteadySignalVariationP95RadPerSec].', ...
    [metrics.ZeroCommandRmsRadPerSec].', ...
    [metrics.CommandStepMidpointDelayMedianSeconds].', ...
    [metrics.ReversalSignDelayMedianSeconds].', ...
    [metrics.SteadyOutputSpanRadPerSec].', ...
    [metrics.DetectedCommandSteps].', ...
    [metrics.DetectedReversals].', ...
    "VariableNames", { ...
    "Method", ...
    "SteadySignalVariationMedianRadPerSec", ...
    "SteadySignalVariationP95RadPerSec", ...
    "ZeroCommandRmsRadPerSec", ...
    "CommandStepMidpointDelayMedianSeconds", ...
    "ReversalSignDelayMedianSeconds", ...
    "SteadyOutputSpanRadPerSec", ...
    "DetectedCommandSteps", ...
    "DetectedReversals"});
end

function pairwiseAgreement = build_pairwise_agreement(methodNames, runData)
pairs = [1, 2; 1, 3; 2, 3];
pairNames = strings(size(pairs, 1), 1);
rmsDifference = zeros(size(pairs, 1), 1);

for pairIndex = 1:size(pairs, 1)
    firstIndex = pairs(pairIndex, 1);
    secondIndex = pairs(pairIndex, 2);
    firstVelocity = runData{firstIndex}.FilteredVelocityRadPerSec;
    secondVelocity = runData{secondIndex}.FilteredVelocityRadPerSec;
    if numel(firstVelocity) ~= numel(secondVelocity)
        error("VelocityEstimatorComparison:UnequalRunLengths", ...
            "Estimator runs returned different sample counts; paired comparison is invalid.");
    end

    pairNames(pairIndex) = methodNames(firstIndex) + " vs " + methodNames(secondIndex);
    difference = firstVelocity - secondVelocity;
    rmsDifference(pairIndex) = sqrt(mean(difference .^ 2));
end

pairwiseAgreement = table( ...
    pairNames, ...
    rmsDifference, ...
    "VariableNames", {"MethodPair", "RmsSignalDifferenceRadPerSec"});
end

function plot_controller_facing_signals( ...
        methodNames, runData, inputUnits, outputUnits)
figure("Name", "DC Motor Velocity Estimator Signals", "NumberTitle", "off");
layout = tiledlayout(numel(methodNames), 1, "TileSpacing", "compact");

for methodIndex = 1:numel(methodNames)
    axesHandle = nexttile(layout);
    data = runData{methodIndex};

    yyaxis(axesHandle, "left");
    velocityLine = plot( ...
        axesHandle, ...
        data.TimeSeconds, ...
        data.FilteredVelocityRadPerSec, ...
        "LineWidth", 1.1);
    ylabel(axesHandle, sprintf("Velocity (%s)", outputUnits));

    yyaxis(axesHandle, "right");
    commandLine = stairs( ...
        axesHandle, ...
        data.TimeSeconds, ...
        data.Command, ...
        "LineWidth", 0.9);
    ylabel(axesHandle, sprintf("Command (%s)", inputUnits));
    title(axesHandle, methodNames(methodIndex));
    legend(axesHandle, ...
        [velocityLine, commandLine], ...
        ["Filtered velocity", "Applied command"], ...
        "Location", "best");
    grid(axesHandle, "on");
end

xlabel(layout, "Time (seconds)");
title(layout, "Signal path used by the controller");
end

function plot_comparison_metrics(methodNames, summary)
figure("Name", "DC Motor Velocity Estimator Metrics", "NumberTitle", "off");
layout = tiledlayout(2, 3, "TileSpacing", "compact");

plot_metric(layout, methodNames, summary.SteadySignalVariationP95RadPerSec, ...
    "Steady signal variation (95th percentile)", "Robust sigma (rad/s)");
plot_metric(layout, methodNames, summary.ZeroCommandRmsRadPerSec, ...
    "Zero-command output", "RMS (rad/s)");
plot_metric(layout, methodNames, ...
    summary.CommandStepMidpointDelayMedianSeconds, ...
    "Command-step midpoint delay", "Seconds");
plot_metric(layout, methodNames, summary.ReversalSignDelayMedianSeconds, ...
    "Command-to-direction delay", "Seconds");
plot_metric(layout, methodNames, summary.SteadyOutputSpanRadPerSec, ...
    "Steady output span", "rad/s");

noteAxes = nexttile(layout);
axis(noteAxes, "off");
text(noteAxes, 0, 0.8, ...
    "No independent speed reference: absolute speed error is unavailable.", ...
    "Units", "normalized");
text(noteAxes, 0, 0.55, ...
    "Command-to-signal delays include motor, estimator, and filter response.", ...
    "Units", "normalized");
end

function plot_metric(layout, methodNames, values, metricName, units)
axesHandle = nexttile(layout);
bar(axesHandle, values);
axesHandle.XTick = 1:numel(methodNames);
axesHandle.XTickLabel = cellstr(methodNames);
title(axesHandle, metricName);
ylabel(axesHandle, units);
grid(axesHandle, "on");
end
