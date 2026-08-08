%% ========================================================================
%  OUTPUT RANGE MAPPER
%  ========================================================================
clc; close all;
addpath(fileparts(fileparts(mfilename("fullpath"))));

cfg = core.build_cfg();
protocol = core.build_firmware_protocol_contract(cfg.actuator);

sampleRateHz = double(cfg.mcu.sampleRateHz);
commandStepFraction = 0.01;
settlingTimeMultiplier = 5;
steadyWindowFraction = 0.2;
inputRange = double(core.calculate_actuator_command_span(cfg.actuator));
commandStep = commandStepFraction * inputRange;

plateauDurationSeconds = settlingTimeMultiplier * double(settling_time);
commandLevels = output_range_command_levels(cfg.actuator, commandStepFraction);

runName = "output range staircase";
staircase = build_staircase( ...
    commandLevels, ...
    plateauDurationSeconds, ...
    sampleRateHz, ...
    runName);

fprintf("\n===================================================\n");
fprintf("    REAL HARDWARE OUTPUT RANGE ACQUISITION          \n");
fprintf("===================================================\n");
fprintf("MCU endpoint              : %s:%d\n", ...
    core.describe_mcu_endpoint(cfg.mcu), ...
    cfg.mcu.port);
fprintf("Sample rate               : %.2f Hz\n", sampleRateHz);
fprintf("Command range             : %.2f -> %.2f %s\n", ...
    double(commandLevels(1)), ...
    double(commandLevels(end)), ...
    cfg.actuator.units);
fprintf("Command step              : %.2f %s (%.2f%% of input range)\n", ...
    commandStep, ...
    cfg.actuator.units, ...
    100 * commandStepFraction);
fprintf("Command level count       : %.0f\n", numel(commandLevels));
fprintf("Plateau duration          : %.2f s\n", plateauDurationSeconds);
fprintf("Steady-state window       : final %.1f%% of each plateau\n", ...
    100 * steadyWindowFraction);
fprintf("===================================================\n\n");

rawRun = core.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    staircase.commandVector, ...
    runName);
report_output_sanity_warning(rawRun, runName);

t_total = core.elapsed_time_seconds(rawRun.t);
u_range_test = double(rawRun.u(:));
y_measured = double(rawRun.y(:));

%% ========================================================================
%  PHASE 3: PLANT OUTPUT RANGE EXTRACTION
%  ========================================================================
discovered_inputs = zeros(numel(commandLevels), 1);
discovered_outputs = zeros(numel(commandLevels), 1);

for commandIndex = 1:numel(commandLevels)
    steadyIndices = steady_indices_for_command_segment( ...
        staircase, ...
        commandIndex, ...
        steadyWindowFraction);
    steadyOutput = y_measured(steadyIndices);

    discovered_inputs(commandIndex) = double(staircase.commandValues(commandIndex));
    discovered_outputs(commandIndex) = median(steadyOutput);
end

[inactiveBaselineOutput, minimumMeaningfulOutput] = output_range_minimum_meaningful_output( ...
    y_measured, ...
    staircase, ...
    steadyWindowFraction);
maximumPlantOutput = max(discovered_outputs);
observedMinimumPlantOutput = min(discovered_outputs);
minimumPlantOutput = minimumMeaningfulOutput;

%% ========================================================================
%  PHASE 4: PLANT OUTPUT RANGE REPORT
%  ========================================================================
fprintf('\n===================================================\n');
fprintf('    PLANT OUTPUT RANGE                             \n');
fprintf('===================================================\n');
fprintf('Minimum plant output : %.2f %s (minimum meaningful output)\n', ...
    minimumPlantOutput, ...
    cfg.output.units);
fprintf('Maximum plant output : %.2f %s\n', ...
    maximumPlantOutput, ...
    cfg.output.units);
fprintf('Inactive baseline    : %.2f %s\n', ...
    inactiveBaselineOutput, ...
    cfg.output.units);
fprintf('Observed sweep min   : %.2f %s (inactive baseline, not reported as plant minimum)\n', ...
    observedMinimumPlantOutput, ...
    cfg.output.units);
fprintf('===================================================\n\n');

%% ========================================================================
%  PHASE 5: VISUAL VERIFICATION CANVAS
%  ========================================================================
figure('Name', 'Real Hardware Output Range', 'NumberTitle', 'off');

subplot(2,1,1);
yyaxis left;
stairs(t_total, u_range_test, 'Color', [0.45 0.45 0.45], 'LineWidth', 1.1);
ylabel(sprintf('Input (%s)', cfg.actuator.units));

yyaxis right;
plot(t_total, y_measured, 'b', 'LineWidth', 1.3);
title('Time Domain Hardware Staircase Sweep');
xlabel('Time (seconds)');
ylabel(sprintf('Output (%s)', cfg.output.units));
grid on;

subplot(2,1,2);
plot(discovered_inputs, discovered_outputs, 'r-o', ...
    'LineWidth', 2, ...
    'MarkerFaceColor', 'r', ...
    'MarkerSize', 6);
yline(maximumPlantOutput, '--k', 'Observed max');
yline(minimumPlantOutput, '--k', 'Minimum meaningful output');
title('Static Hardware Characteristic: Command vs Steady-State Output');
xlabel(sprintf('Actuator Input Command (%s)', cfg.actuator.units));
ylabel(sprintf('Terminal Steady-State Output (%s)', cfg.output.units));
grid on;

function commandLevels = output_range_command_levels(actuatorCfg, commandStepFraction)
commandSpan = double(core.calculate_actuator_command_span(actuatorCfg));
commandStep = double(commandStepFraction) * commandSpan;
rawCommandLevels = double(actuatorCfg.lowerLimit):commandStep:double(actuatorCfg.upperLimit);
rawCommandLevels = [rawCommandLevels double(actuatorCfg.upperLimit)];
commandLevels = core.cast_actuator_command_values(actuatorCfg, rawCommandLevels);
commandLevels = unique(commandLevels(:), "stable");
end

function staircase = build_staircase(commandLevels, levelDurationsSeconds, sampleRateHz, staircaseName)
commandLevels = commandLevels(:);
levelCount = numel(commandLevels);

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

levelDurationsSeconds = double(levelDurationsSeconds(:));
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
levelEndIndices = cumsum(samplesPerLevel);
levelStartIndices = levelEndIndices - samplesPerLevel + 1;
sampleCount = sum(samplesPerLevel);
commandVector = zeros(sampleCount, 1, class(commandLevels));
writeIndex = 1;

for levelIndex = 1:levelCount
    levelSampleCount = samplesPerLevel(levelIndex);
    commandVector(writeIndex:(writeIndex + levelSampleCount - 1)) = ...
        commandLevels(levelIndex);
    writeIndex = writeIndex + levelSampleCount;
end

staircase = struct();
staircase.name = string(staircaseName);
staircase.commandVector = commandVector;
staircase.commandValues = commandLevels;
staircase.samplesPerCommand = samplesPerLevel;
staircase.commandStartIndices = levelStartIndices;
staircase.commandEndIndices = levelEndIndices;
end

function report_output_sanity_warning(rawRun, runName)
try
    outputSpikeAcceptanceMargin = 0.10;
    core.validate_output_sanity(rawRun, runName, outputSpikeAcceptanceMargin);
catch exception
    warning("OutputRange:OutputSanityWarning", ...
        "Output range run completed, but output sanity reported: %s", ...
        exception.message);
end
end

function [inactiveBaselineOutput, minimumMeaningfulOutput] = output_range_minimum_meaningful_output( ...
    yMeasured, staircase, steadyWindowFraction)
inactiveSteadyIndices = steady_indices_for_command_segment( ...
    staircase, ...
    1, ...
    steadyWindowFraction);
inactiveSteadyOutput = double(yMeasured(inactiveSteadyIndices));
inactiveBaselineOutput = median(inactiveSteadyOutput);
minimumDetectableOutputChange = calculate_minimum_detectable_output_change( ...
    inactiveSteadyOutput, ...
    yMeasured);
minimumMeaningfulOutput = inactiveBaselineOutput + minimumDetectableOutputChange;
end

function steadyIndices = steady_indices_for_command_segment( ...
    staircase, commandIndex, steadyWindowFraction)
segmentSampleCount = staircase.samplesPerCommand(commandIndex);
segmentStartIndex = staircase.commandStartIndices(commandIndex);
segmentEndIndex = staircase.commandEndIndices(commandIndex);
steadySampleCount = max(2, round(segmentSampleCount * steadyWindowFraction));
steadyStartIndex = max(1, segmentSampleCount - steadySampleCount + 1);
steadyIndices = (segmentStartIndex + steadyStartIndex - 1):segmentEndIndex;
end

function minimumDetectableOutputChange = calculate_minimum_detectable_output_change( ...
    baselineValues, allOutputValues)
baselineValues = double(baselineValues(:));
baselineRelativeValues = baselineValues - median(baselineValues);
robustStd = robust_std_from_mad(baselineRelativeValues);
p95AbsoluteDeviation = local_percentile(abs(baselineRelativeValues), 95);
observedOutputStep = smallest_nonzero_observed_step(baselineValues);
allOutputValues = double(allOutputValues(:));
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
values = double(values(:));
absoluteDeviation = abs(values - median(values));
robustStd = 1.4826 * median(absoluteDeviation);
end

function value = local_percentile(values, percentile)
values = sort(double(values(:)), "ascend");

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
values = unique(sort(double(values(:))));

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
