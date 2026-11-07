clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
configPath = fullfile(plantRoot, "config.json");

cfg = config.ProjectConfig.build_cfg(configPath);
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, cfg.outputs);

% Experiment settings
repetitionsPerMethod = 2;
holdDurationSeconds = 3;
cycleCount = 2;
rampDurationSeconds = 10;
motorOffDurationSeconds = 2;
steadyWindowSeconds = 1;
steadyRelativeDriftLimit = 0.05;
steadyAbsoluteDriftLimitRadPerSec = 0.1;
priorDirectionWindowSeconds = 0.2;
minimumDirectionThresholdRadPerSec = 0.1;
minimumCommandStepLevelChangeRadPerSec = 0.2;
requiredSustainedSamples = 3;

sampleRateHz = cfg.mcu.sampleRateHz;
validate_positive_scalar(sampleRateHz, "sampleRateHz");
validate_positive_scalar(steadyWindowSeconds, "steadyWindowSeconds");
validate_positive_scalar(steadyAbsoluteDriftLimitRadPerSec, ...
    "steadyAbsoluteDriftLimitRadPerSec");
validate_positive_scalar(minimumDirectionThresholdRadPerSec, ...
    "minimumDirectionThresholdRadPerSec");
validate_positive_scalar(minimumCommandStepLevelChangeRadPerSec, ...
    "minimumCommandStepLevelChangeRadPerSec");

if ~isscalar(repetitionsPerMethod) || ~isfinite(repetitionsPerMethod) || ...
        repetitionsPerMethod < 1 || repetitionsPerMethod ~= floor(repetitionsPerMethod)
    error("VelocityEstimatorComparison:InvalidRepetitionCount", ...
        "repetitionsPerMethod must be a positive integer.");
end

[appliedInput, phases] = build_comparison_profile( ...
    cfg, holdDurationSeconds, cycleCount);
appliedInput = [appliedInput; build_ramp_profile( ...
    cfg, rampDurationSeconds, motorOffDurationSeconds)];
methodNames = ["T method"; "M method"; "Hybrid"];
methodOutputNames = ["filteredTMethodVelocityRadPerSec"; ...
    "filteredMMethodVelocityRadPerSec"; "filteredVelocityRadPerSec"];
outputNames = string({cfg.outputs.name});
[found, methodOutputColumns] = ismember(methodOutputNames, outputNames);
assert(all(found), "Diagnostic output contract is incomplete.");
diagnosticRuns = cell(1, repetitionsPerMethod);
methodCount = numel(methodNames);
runData = cell(methodCount, repetitionsPerMethod);
runMetrics = cell(methodCount, repetitionsPerMethod);

fprintf("\nDC motor velocity estimator comparison\n");
fprintf("Run duration: %.1f s (%d step-profile cycles plus bidirectional ramp).\n", ...
    numel(appliedInput) / sampleRateHz, cycleCount);
fprintf("Compares the filtered velocity output used by the controller.\n");
fprintf("No independent speed reference is available.\n");
fprintf("Only holds passing the trailing %.1f s stability screen contribute to steady metrics.\n", ...
    steadyWindowSeconds);
fprintf("Stability screen: half-window median drift <= max(%.3f rad/s, %.0f%% of level); this is a heuristic.\n", ...
    steadyAbsoluteDriftLimitRadPerSec, 100 * steadyRelativeDriftLimit);

fprintf("\nBuild/upload from firmware/plants/dc_motor_velocity_diagnostics/dc_motor_velocity_diagnostics_open_loop:\n");

fprintf("./upload.sh usb");
input('\n\nPress enter when done');

for repetitionIndex = 1:repetitionsPerMethod
    runName = sprintf("Simultaneous velocity estimator diagnostics, run %d", repetitionIndex);
    rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
        cfg, protocol, appliedInput, runName);
    diagnosticRuns{repetitionIndex} = rawRun;
    timeSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
    command = rawRun.u(:);
    for methodIndex = 1:methodCount
        velocity = rawRun.y(:, methodOutputColumns(methodIndex));
        validate_run_arrays(timeSeconds, velocity, command, ...
            numel(appliedInput), runName);
        runData{methodIndex, repetitionIndex} = struct( ...
            "TimeSeconds", timeSeconds(:), ...
            "VelocityRadPerSec", velocity(:), ...
            "Command", command);
    end
    % Persist each completed acquisition, including every diagnostic channel.
    evidencePath = fullfile(plantRoot, "data", "velocity_estimator_diagnostics.mat");
    save(evidencePath, "diagnosticRuns", "cfg", "phases", "runData");
end

for methodIndex = 1:methodCount
    for repetitionIndex = 1:repetitionsPerMethod
        runMetrics{methodIndex, repetitionIndex} = calculate_run_metrics( ...
            runData{methodIndex, repetitionIndex}, phases, sampleRateHz, ...
            steadyWindowSeconds, steadyRelativeDriftLimit, ...
            steadyAbsoluteDriftLimitRadPerSec, ...
            priorDirectionWindowSeconds, ...
            minimumDirectionThresholdRadPerSec, ...
            minimumCommandStepLevelChangeRadPerSec, ...
            requiredSustainedSamples);
    end
end

runSummary = build_run_summary(methodNames, runMetrics);
heldEstimateTables = cell(1, repetitionsPerMethod);
for repetitionIndex = 1:repetitionsPerMethod
    heldEstimateTables{repetitionIndex} = analyze_held_estimates( ...
        diagnosticRuns{repetitionIndex}, cfg, repetitionIndex);
    plot_encoder_diagnostics(diagnosticRuns{repetitionIndex}, cfg, repetitionIndex);
end
heldEstimates = vertcat(heldEstimateTables{:});
save(evidencePath, "heldEstimates", "runSummary", "-append");
fprintf("\nLongest retained raw estimates with unchanged sampled encoder count (not proof of physical rest):\n");
rankedEstimates = sortrows(heldEstimates, "DurationSeconds", "descend");
disp(rankedEstimates(1:min(10,height(rankedEstimates)), :));
fprintf("Steady/step metrics use only the step section; ramp and pulse diagnostics use the full capture.\n");
pairwiseDisagreement = build_pairwise_disagreement( ...
    methodNames, runData, repetitionsPerMethod);

fprintf("\nPer-run metrics (methods within a run share one encoder capture)\n");
disp(runSummary);
if repetitionsPerMethod == 1
    fprintf("One run per method does not estimate repeatability.\n");
elseif repetitionsPerMethod == 2
    fprintf("Two runs per method provide only a preliminary repeatability estimate.\n");
else
    fprintf("Use the per-run rows to assess repeatability across acquisitions.\n");
end
fprintf("Zero-command velocity RMS uses trailing windows; it is not a noise-floor measurement.\n");
fprintf("Output stopping delay starts at command-off and requires %d consecutive samples with |velocity| <= %.3f rad/s; it includes coast-down and filtering.\n", ...
    requiredSustainedSamples,minimumDirectionThresholdRadPerSec);
fprintf("Low-command diagnostics use trailing windows at the lowest exercised nonzero command in each direction, with the same zero threshold.\n");
fprintf("Candidate zero dropouts are zero episodes bracketed by output of the commanded sign. They are not proven false zeros without an independent motion reference.\n");
fprintf("Response delays include motor and filter dynamics. Opposite-direction delay is signal detection, not physical reversal time.\n");
fprintf("Opposite-command events use the last nonzero-command phase, including across zero holds; delay starts at the new command.\n");
fprintf("Steady MAD, mean-deviation RMS and 5th–95th span report P95 across accepted nonzero holds. Distinct levels report the maximum; dominant-level fraction reports the median.\n");
fprintf("Output-level grouping tolerance is sqrt(eps) times max(1, the window peak absolute velocity); this merges roundoff, not an inferred encoder quantum.\n");
fprintf("Pairwise RMS disagreement compares simultaneous estimator outputs; it is not an accuracy measure.\n");
fprintf("Full diagnostic evidence: %s\n", evidencePath);
disp(pairwiseDisagreement);

plot_controller_facing_signals(methodNames, runData, ...
    config.SignalConfig.primary_input_units(cfg), ...
    config.SignalConfig.primary_output_units(cfg));

fprintf( ...
    "\nSteady variation includes estimator noise, motor-speed fluctuation, " + ...
    "quantization, and other signal variation. Without an independent speed " + ...
    "reference, estimator accuracy cannot be established.\n");

function validate_positive_scalar(value, name)
if ~isscalar(value) || ~isfinite(value) || value <= 0
    error("VelocityEstimatorComparison:InvalidParameter", ...
        "%s must be a positive finite scalar.", name);
end
end

function [appliedInput, phases] = build_comparison_profile( ...
        cfg, holdDurationSeconds, cycleCount)
inputLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
if inputLimits(1) >= 0 || inputLimits(2) <= 0
    error("VelocityEstimatorComparison:BidirectionalInputRequired", ...
        "The profile requires positive and negative motor commands.");
end

commandFractions = [ ...
    0; 0.15; 0.30; 0.45; 0.30; 0.15; 0; ...
    -0.15; -0.30; -0.45; -0.30; -0.15; 0.30; -0.30; 0];
sampleCount = max(1, round(holdDurationSeconds * cfg.mcu.sampleRateHz));
phaseCount = numel(commandFractions) * cycleCount;
phases = repmat(struct( ...
    "StartIndex", 0, ...
    "EndIndex", 0, ...
    "Command", 0, ...
    "IsZeroCommand", false), phaseCount, 1);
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

        inputSegments{phaseIndex} = ...
            signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, repmat(command, sampleCount, 1));
        appliedCommand = inputSegments{phaseIndex}(1);
        phases(phaseIndex) = struct( ...
            "StartIndex", sampleIndex, ...
            "EndIndex", sampleIndex + sampleCount - 1, ...
            "Command", appliedCommand, ...
            "IsZeroCommand", appliedCommand == 0);

        sampleIndex = sampleIndex + sampleCount;
        phaseIndex = phaseIndex + 1;
    end
end

appliedInput = vertcat(inputSegments{:});
commands = [phases.Command].';
if ~any(commands > 0) || ~any(commands < 0)
    error("VelocityEstimatorComparison:InvalidProfileCommands", ...
        "Input casting removed positive or negative commands.");
end
end

function validate_run_arrays(timeSeconds, velocity, command, expectedCount, runName)
timeSeconds = timeSeconds(:);
velocity = velocity(:);
command = command(:);

if numel(timeSeconds) ~= expectedCount || ...
        numel(velocity) ~= expectedCount || numel(command) ~= expectedCount
    error("VelocityEstimatorComparison:InvalidRunLength", ...
        "%s returned inconsistent vector lengths.", runName);
end
if any(~isfinite(timeSeconds)) || any(~isfinite(velocity)) || ...
        any(~isfinite(command)) || any(diff(timeSeconds) <= 0)
    error("VelocityEstimatorComparison:InvalidRunData", ...
        "%s contains nonfinite data or non-increasing timestamps.", runName);
end
end

function metrics = calculate_run_metrics(run, phases, sampleRateHz, ...
        steadyWindowSeconds, relativeDriftLimit, absoluteDriftLimit, ...
        priorDirectionWindowSeconds, directionThreshold, stepThreshold, ...
        requiredSamples)
velocity = run.VelocityRadPerSec;
phaseCount = numel(phases);
windowCount = max(6, round(steadyWindowSeconds * sampleRateHz));
phaseMedian = nan(phaseCount, 1);
phaseMadSigma = nan(phaseCount, 1);
phaseMeanDeviationRms = nan(phaseCount, 1);
phasePercentileSpan = nan(phaseCount, 1);
phaseDistinctLevels = nan(phaseCount, 1);
phaseDominantFraction = nan(phaseCount, 1);
phaseStable = false(phaseCount, 1);
zeroCommandSamples = zeros(0, 1);

for phaseIndex = 1:phaseCount
    phase = phases(phaseIndex);
    tailCount = min(phase.EndIndex - phase.StartIndex + 1, windowCount);
    tailStart = phase.EndIndex - tailCount + 1;
    tail = velocity(tailStart:phase.EndIndex);
    phaseMedian(phaseIndex) = median(tail);
    phaseMadSigma(phaseIndex) = robust_sigma(tail);
    phaseMeanDeviationRms(phaseIndex) = sqrt(mean((tail-mean(tail)).^2));
    phasePercentileSpan(phaseIndex) = diff(prctile(tail,[5 95]));
    % Merge floating-point roundoff, not physically distinct velocity levels.
    [levels,~,groups] = uniquetol(tail,sqrt(eps),'DataScale',max(1,max(abs(tail))));
    phaseDistinctLevels(phaseIndex) = numel(levels);
    counts = accumarray(groups,1);
    phaseDominantFraction(phaseIndex) = max(counts)/numel(tail);

    if numel(tail) >= 6
        split = floor(numel(tail) / 2);
        firstMedian = median(tail(1:split));
        secondMedian = median(tail(split + 1:end));
        allowedDrift = max(absoluteDriftLimit, ...
            relativeDriftLimit * max(abs([firstMedian, secondMedian])));
        phaseStable(phaseIndex) = ...
            abs(secondMedian - firstMedian) <= allowedDrift;
    end

    if phase.IsZeroCommand
        zeroCommandSamples = [zeroCommandSamples; tail]; %#ok<AGROW>
    end
end

steadyMask = phaseStable & ~[phases.IsZeroCommand].';
steadySigmas = phaseMadSigma(steadyMask);
steadyLevels = phaseMedian(steadyMask);

if isempty(zeroCommandSamples)
    zeroCommandRms = nan;
else
    zeroCommandRms = sqrt(mean(zeroCommandSamples .^ 2));
end

stepDelays = zeros(0, 1);
failedSteps = 0;
for phaseIndex = 2:phaseCount
    phase = phases(phaseIndex);
    if phase.Command == phases(phaseIndex - 1).Command
        continue
    end

    if ~phaseStable(phaseIndex - 1) || ~phaseStable(phaseIndex)
        failedSteps = failedSteps + 1;
        continue
    end

    levelChange = phaseMedian(phaseIndex) - phaseMedian(phaseIndex - 1);
    if abs(levelChange) < stepThreshold
        failedSteps = failedSteps + 1;
        continue
    end

    midpoint = phaseMedian(phaseIndex - 1) + 0.5 * levelChange;
    crossing = find_sustained_crossing( ...
        velocity, phase.StartIndex, phase.EndIndex, midpoint, ...
        sign(levelChange), requiredSamples);
    if isfinite(crossing)
        stepDelays(end + 1, 1) = ... %#ok<AGROW>
            run.TimeSeconds(crossing) - run.TimeSeconds(phase.StartIndex);
    else
        failedSteps = failedSteps + 1;
    end
end

directionWindowCount = max(requiredSamples,round(priorDirectionWindowSeconds*sampleRateHz));
% Command-off to sustained near-zero output; this includes physical coast-down.
stopDelays = zeros(0,1);
unresolvedStops = 0;
for phaseIndex=2:phaseCount
    phase=phases(phaseIndex);
    previousPhase=phases(phaseIndex-1);
    if ~phase.IsZeroCommand || previousPhase.IsZeroCommand, continue; end
    beforeCount=min(directionWindowCount, ...
        previousPhase.EndIndex-previousPhase.StartIndex+1);
    before=velocity(previousPhase.EndIndex-beforeCount+1:previousPhase.EndIndex);
    if observable_direction(before,directionThreshold)==0
        unresolvedStops=unresolvedStops+1;
        continue
    end
    crossing=find_sustained_crossing(abs(velocity),phase.StartIndex,phase.EndIndex, ...
        directionThreshold,-1,requiredSamples);
    if isfinite(crossing)
        stopDelays(end+1,1)=run.TimeSeconds(crossing)-run.TimeSeconds(phase.StartIndex); %#ok<AGROW>
    else
        unresolvedStops=unresolvedStops+1;
    end
end

% Diagnose zeros at the lowest nonzero command exercised in each direction.
lowMask=false(phaseCount,1);
commands=[phases.Command]';
for direction=[-1 1]
    candidates=find(sign(commands)==direction);
    if ~isempty(candidates)
        lowMask(candidates)=abs(commands(candidates))==min(abs(commands(candidates)));
    end
end
lowOutputs=zeros(0,1);
zeroDropouts=0;
longestDropout=NaN;
for phaseIndex=find(lowMask)'
    phase=phases(phaseIndex);
    first=max(phase.StartIndex,phase.EndIndex-windowCount+1);
    tail=velocity(first:phase.EndIndex);
    lowOutputs=[lowOutputs;tail]; %#ok<AGROW>
    zeroMask=abs(tail)<=directionThreshold;
    edges=diff([false;zeroMask;false]);
    starts=find(edges==1); ends=find(edges==-1)-1;
    for episode=1:numel(starts)
        firstZero=starts(episode); lastZero=ends(episode);
        if firstZero==1 || lastZero==numel(tail), continue; end
        if sign(tail(firstZero-1))~=sign(phase.Command) || ...
                sign(tail(lastZero+1))~=sign(phase.Command), continue; end
        zeroDropouts=zeroDropouts+1;
        duration=run.TimeSeconds(first+lastZero-1)-run.TimeSeconds(first+firstZero-1)+1/sampleRateHz;
        if isnan(longestDropout), longestDropout=duration; else, longestDropout=max(longestDropout,duration); end
    end
end
lowZeroFraction=NaN;
if ~isempty(lowOutputs), lowZeroFraction=mean(abs(lowOutputs)<=directionThreshold); end

directionDelays = zeros(0, 1);
failedDirectionEvents = 0;
previousDrivenPhaseIndex = 0;

for phaseIndex = 1:phaseCount
    phase = phases(phaseIndex);
    commandSign = sign(phase.Command);
    if commandSign == 0
        continue
    end

    if previousDrivenPhaseIndex > 0 && commandSign ~= sign(phases(previousDrivenPhaseIndex).Command)
        previousPhase = phases(previousDrivenPhaseIndex);
        beforeCount = min(previousPhase.EndIndex - previousPhase.StartIndex + 1, ...
            directionWindowCount);
        before = velocity((previousPhase.EndIndex - beforeCount + 1): ...
            previousPhase.EndIndex);
        beforeDirection = observable_direction(before, directionThreshold);

        if beforeDirection == sign(previousPhase.Command)
            crossing = find_sustained_crossing( ...
                velocity, phase.StartIndex, phase.EndIndex, ...
                -beforeDirection * directionThreshold, -beforeDirection, ...
                requiredSamples);
            if isfinite(crossing)
                directionDelays(end + 1, 1) = ... %#ok<AGROW>
                    run.TimeSeconds(crossing) - run.TimeSeconds(phase.StartIndex);
            else
                failedDirectionEvents = failedDirectionEvents + 1;
            end
        else
            failedDirectionEvents = failedDirectionEvents + 1;
        end
    end

    previousDrivenPhaseIndex = phaseIndex;
end

metrics = struct( ...
    "SteadyMadSigmaP95RadPerSec", percentile_or_nan(steadySigmas, 95), ...
    "SteadyMeanDeviationRmsP95RadPerSec", percentile_or_nan(phaseMeanDeviationRms(steadyMask),95), ...
    "SteadyP05P95SpanP95RadPerSec", percentile_or_nan(phasePercentileSpan(steadyMask),95), ...
    "SteadyDistinctLevelsMaximum", percentile_or_nan(phaseDistinctLevels(steadyMask),100), ...
    "SteadyDominantLevelFractionMedian", median_or_nan(phaseDominantFraction(steadyMask)), ...
    "OutputStopDetectionDelaySeconds", median_or_nan(stopDelays), ...
    "OutputStopDetectionDelayP95Seconds", percentile_or_nan(stopDelays,95), ...
    "ValidStopEvents", numel(stopDelays), ...
    "UnresolvedStopEvents", unresolvedStops, ...
    "LowCommandZeroOutputFraction", lowZeroFraction, ...
    "LowCommandMedianAbsVelocityRadPerSec", median_or_nan(abs(lowOutputs)), ...
    "LowCommandCandidateZeroDropouts", zeroDropouts, ...
    "LowCommandLongestCandidateZeroDropoutSeconds", longestDropout, ...
    "ZeroCommandVelocityRMSRadPerSec", zeroCommandRms, ...
    "CommandStepMidpointDelaySeconds", median_or_nan(stepDelays), ...
    "OppositeDirectionDetectionDelaySeconds", median_or_nan(directionDelays), ...
    "SteadyOutputSpanRadPerSec", output_span(steadyLevels), ...
    "StableHolds", sum(phaseStable), ...
    "RejectedHolds", sum(~phaseStable), ...
    "ValidCommandSteps", numel(stepDelays), ...
    "FailedCommandSteps", failedSteps, ...
    "ValidDirectionEvents", numel(directionDelays), ...
    "FailedDirectionEvents", failedDirectionEvents);
end

function direction = observable_direction(values, threshold)
direction = 0;
if isempty(values) || any(~isfinite(values))
    return
end

center = median(values);
if center >= threshold
    direction = 1;
elseif center <= -threshold
    direction = -1;
end
end

function crossing = find_sustained_crossing( ...
        signal, startIndex, endIndex, threshold, direction, sampleCount)
crossing = nan;
lastStart = endIndex - sampleCount + 1;

for sampleIndex = startIndex:lastStart
    samples = signal(sampleIndex:(sampleIndex + sampleCount - 1));
    if direction > 0 && all(samples >= threshold)
        crossing = sampleIndex;
        return
    elseif direction < 0 && all(samples <= threshold)
        crossing = sampleIndex;
        return
    end
end
end

function summary = build_run_summary(methodNames, runMetrics)
methodCount = numel(methodNames);
rowCount = methodCount * size(runMetrics, 2);
methodColumn = strings(rowCount, 1);
runColumn = zeros(rowCount, 1);
metricFields = { ...
    "SteadyMadSigmaP95RadPerSec", ...
    "SteadyMeanDeviationRmsP95RadPerSec", ...
    "SteadyP05P95SpanP95RadPerSec", ...
    "SteadyDistinctLevelsMaximum", ...
    "SteadyDominantLevelFractionMedian", ...
    "OutputStopDetectionDelaySeconds", ...
    "OutputStopDetectionDelayP95Seconds", ...
    "ValidStopEvents", ...
    "UnresolvedStopEvents", ...
    "LowCommandZeroOutputFraction", ...
    "LowCommandMedianAbsVelocityRadPerSec", ...
    "LowCommandCandidateZeroDropouts", ...
    "LowCommandLongestCandidateZeroDropoutSeconds", ...
    "ZeroCommandVelocityRMSRadPerSec", ...
    "CommandStepMidpointDelaySeconds", ...
    "OppositeDirectionDetectionDelaySeconds", ...
    "SteadyOutputSpanRadPerSec", ...
    "StableHolds", ...
    "RejectedHolds", ...
    "ValidCommandSteps", ...
    "FailedCommandSteps", ...
    "ValidDirectionEvents", ...
    "FailedDirectionEvents"};
values = cell(numel(metricFields), 1);

for fieldIndex = 1:numel(metricFields)
    values{fieldIndex} = nan(rowCount, 1);
end

row = 0;
for methodIndex = 1:methodCount
    for repetitionIndex = 1:size(runMetrics, 2)
        row = row + 1;
        metrics = runMetrics{methodIndex, repetitionIndex};
        methodColumn(row) = methodNames(methodIndex);
        runColumn(row) = repetitionIndex;
        for fieldIndex = 1:numel(metricFields)
            values{fieldIndex}(row) = metrics.(metricFields{fieldIndex});
        end
    end
end

summary = table(methodColumn, runColumn, values{:}, ...
    VariableNames=["Method", "Run", string(metricFields)]);
end

function disagreement = build_pairwise_disagreement(methodNames, runData, runCount)
pairs = [1, 2; 1, 3; 2, 3];
rowCount = size(pairs, 1) * runCount;
pairNames = strings(rowCount, 1);
repetition = zeros(rowCount, 1);
sampleCount = zeros(rowCount, 1);
rmsDifference = nan(rowCount, 1);
row = 0;

for pairIndex = 1:size(pairs, 1)
    firstMethod = pairs(pairIndex, 1);
    secondMethod = pairs(pairIndex, 2);

    for repetitionIndex = 1:runCount
        row = row + 1;
        first = runData{firstMethod, repetitionIndex};
        second = runData{secondMethod, repetitionIndex};
        pairNames(row) = methodNames(firstMethod) + " vs " + ...
            methodNames(secondMethod);
        repetition(row) = repetitionIndex;

        assert(isequal(first.TimeSeconds, second.TimeSeconds), ...
            "Estimator comparisons require simultaneous samples.");
        difference = first.VelocityRadPerSec - second.VelocityRadPerSec;
        sampleCount(row) = numel(difference);
        if ~isempty(difference)
            rmsDifference(row) = sqrt(mean(difference .^ 2));
        end
    end
end

disagreement = table(pairNames, repetition, sampleCount, rmsDifference, ...
    VariableNames=[ ...
    "MethodPair", "Repetition", "SimultaneousSampleCount", ...
    "RmsSignalDisagreementRadPerSec"]);
end

function plot_controller_facing_signals(methodNames, runData, inputUnits, outputUnits)
figure("Name", "DC Motor Velocity Estimator Signals", "NumberTitle", "off");
layout = tiledlayout(numel(methodNames), 1, "TileSpacing", "compact");

for methodIndex = 1:numel(methodNames)
    ax = nexttile(layout);
    velocityLines = gobjects(size(runData, 2), 1);
    yyaxis(ax, "left");
    hold(ax, "on");

    for repetitionIndex = 1:size(runData, 2)
        run = runData{methodIndex, repetitionIndex};
        velocityLines(repetitionIndex) = plot( ...
            ax, run.TimeSeconds, run.VelocityRadPerSec, "LineWidth", 1);
    end
    ylabel(ax, sprintf("Velocity (%s)", outputUnits));

    yyaxis(ax, "right");
    firstRun = runData{methodIndex, 1};
    commandLine = stairs(ax, firstRun.TimeSeconds, firstRun.Command, ...
        "k:", "LineWidth", 0.9);
    ylabel(ax, sprintf("Command (%s)", inputUnits));
    title(ax, methodNames(methodIndex));
    legend(ax, [velocityLines; commandLine], ...
        [compose("Run %d", 1:size(runData, 2)).'; "Command (run 1)"], ...
        "Location", "best");
    grid(ax, "on");
    hold(ax, "off");
end

xlabel(layout, "Elapsed time within run (s)");
title(layout, "Velocity estimator outputs and applied commands");
end

function sigma = robust_sigma(values)
values = values(:);
sigma = 1.4826 * median(abs(values - median(values)));
end

function value = median_or_nan(values)
values = values(:);
values = values(isfinite(values));
if isempty(values)
    value = nan;
else
    value = median(values);
end
end

function value = percentile_or_nan(values, percentile)
values = values(:);
values = values(isfinite(values));
if isempty(values)
    value = nan;
else
    value = prctile(values, percentile);
end
end

function value = output_span(values)
values = values(:);
values = values(isfinite(values));
if isempty(values)
    value = nan;
else
    value = max(values) - min(values);
end
end

function appliedInput = build_ramp_profile(cfg, rampDurationSeconds, motorOffDurationSeconds)
validate_positive_scalar(rampDurationSeconds, "rampDurationSeconds");
validate_positive_scalar(motorOffDurationSeconds, "motorOffDurationSeconds");
limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
legCount = max(1, round(rampDurationSeconds * cfg.mcu.sampleRateHz));
offCount = max(1, round(motorOffDurationSeconds * cfg.mcu.sampleRateHz));
levels = [0, limits(2), 0, limits(1), 0];
commands = zeros(2 * offCount + (numel(levels)-1) * legCount, 1);
for leg = 1:(numel(levels)-1)
    indices = offCount + (leg-1)*legCount + (1:legCount);
    commands(indices) = levels(leg) + (levels(leg+1)-levels(leg)) * (1:legCount)'/legCount;
end
appliedInput = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, commands);
end

function events = analyze_held_estimates(rawRun, cfg, repetition)
names = string({cfg.outputs.name});
t = signals.RunData.elapsed_time_seconds(rawRun.t);
countWords = rawRun.y(:, ismember(names, "encoderCountWord" + string(0:3)));
assert(size(countWords,2)==4, "Four encoder count words are required.");
unchanged = [false; all(diff(countWords,1,1)==0,2)];
methodNames = ["T method", "M method", "Hybrid"];
estimateNames = ["rawTMethodVelocityRadPerSec", "rawMMethodVelocityRadPerSec", ...
    "rawVelocityEstimateRadPerSec"];
reasonNames = ["standaloneTInvalidReason", "", "hybridTInvalidReason"];
method = strings(0,1); run = zeros(0,1); start = zeros(0,1);
duration = zeros(0,1); lastVelocity = zeros(0,1); pulseAge = zeros(0,1);
endReason = strings(0,1);
for m = 1:numel(methodNames)
    velocity = rawRun.y(:, names==estimateNames(m));
    held = unchanged & velocity~=0;
    edges = diff([false; held; false]);
    starts = find(edges==1); ends = find(edges==-1)-1;
    for event = 1:numel(starts)
        first = starts(event); last = ends(event); next = last+1;
        reason = "capture ended";
        if next <= numel(t)
            if ~unchanged(next)
                reason = "encoder count changed";
            elseif velocity(next)==0
                reason = "estimate became zero";
                if m~=2
                    code = rawRun.y(next, names==reasonNames(m));
                    if code==2, reason = "stale pulse"; end
                    if code==1, reason = "no pulse interval"; end
                end
            end
        end
        method(end+1,1) = methodNames(m); %#ok<AGROW>
        run(end+1,1) = repetition; %#ok<AGROW>
        start(end+1,1) = t(first-1); %#ok<AGROW>
        duration(end+1,1) = t(last)-t(first-1); %#ok<AGROW>
        lastVelocity(end+1,1) = velocity(last); %#ok<AGROW>
        pulseAge(end+1,1) = rawRun.y(last,names=="encoderPulseAgeUs")*1e-6; %#ok<AGROW>
        endReason(end+1,1) = reason; %#ok<AGROW>
    end
end
events = table(method,run,start,duration,lastVelocity,pulseAge,endReason, ...
    VariableNames=["Method","Run","StartSeconds","DurationSeconds", ...
    "LastRawVelocityRadPerSec","LastPulseAgeSeconds","EndReason"]);
end

function plot_encoder_diagnostics(rawRun, cfg, repetition)
names = string({cfg.outputs.name});
t = signals.RunData.elapsed_time_seconds(rawRun.t);
figure("Name", sprintf("Encoder pulse diagnostics: run %d", repetition), "NumberTitle", "off");
layout = tiledlayout(6,1,"TileSpacing","compact");
axesHandles = gobjects(6,1);
channels = { ...
    ["filteredTMethodVelocityRadPerSec","filteredMMethodVelocityRadPerSec","filteredVelocityRadPerSec"], ...
    ["encoderPulseAgeUs","encoderPulsePeriodUs"], ...
    "encoderCountDelta", ...
    ["standaloneTInvalidReason","hybridTInvalidReason"], ...
    ["tMethodWeight","mMethodWeight"]};
legendLabels = {["T method","M method","Hybrid"], ["Pulse age","Pulse period"], ...
    "Count delta", ["T method","Hybrid T"], ["T weight","M weight"]};
labels = ["Filtered velocity (rad/s)","Pulse timing (us)","Count delta", ...
    "Invalid reason","Weight"];
for panel = 1:numel(channels)
    axesHandles(panel) = nexttile(layout);
    [found, columns] = ismember(channels{panel},names);
    assert(all(found), "Diagnostic plot channels are missing.");
    plot(axesHandles(panel),t,rawRun.y(:,columns),"LineWidth",0.7);
    ylabel(axesHandles(panel),labels(panel));
    legend(axesHandles(panel),legendLabels{panel},"Location","best");
    grid(axesHandles(panel),"on");
end
% Show tiny M weights without compressing them against T's near-unit weight.
set(axesHandles([2 5]),"YScale","log");
yticks(axesHandles(4),[0 1 2]);
yticklabels(axesHandles(4),["Valid","No interval","Stale"]);
axesHandles(6) = nexttile(layout);
plot(axesHandles(6),t,rawRun.u,"LineWidth",0.7);
ylabel(axesHandles(6),"Command ("+config.SignalConfig.primary_input_units(cfg)+")");
grid(axesHandles(6),"on");
linkaxes(axesHandles,"x");
xlabel(layout,"Elapsed time (s); unchanged sampled count does not establish physical rest");
end
