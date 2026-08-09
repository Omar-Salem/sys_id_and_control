%% ========================================================================
%  REPEATABILITY AUDIT
%  ========================================================================
clearvars -except settling_time bandwidth_hz; clc; close all;
addpath(fileparts(fileparts(mfilename("fullpath"))));

cfg = core.ProjectConfig.build_cfg();
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

sampleRateHz = double(cfg.mcu.sampleRateHz);
Ts = 1 / sampleRateHz;
activeDurationSeconds = double(cfg.repeatability.activeDurationSeconds);
repeatabilityRunCount = double(cfg.repeatability.runCount);
resetDurationSeconds = double(settling_time);
excitationBandwidthHz = double(bandwidth_hz);

cooldownSecondsBetweenRuns = resetDurationSeconds;
activeTimeSeconds = (0:Ts:(activeDurationSeconds - Ts)).';
activeInput = build_repeatability_input( ...
    cfg.actuator, ...
    activeTimeSeconds, ...
    excitationBandwidthHz, ...
    sampleRateHz);
resetSampleCount = max(1, round(resetDurationSeconds * sampleRateHz));
resetInput = core.ActuatorInput.cast_actuator_input_values( ...
    cfg.actuator, ...
    repmat(cfg.actuator.lowerLimit, resetSampleCount, 1));
appliedInput = [resetInput; activeInput; resetInput];
analysisIndices = (resetSampleCount + 1):(resetSampleCount + numel(activeInput));
activeSampleCount = numel(activeInput);

fprintf('\n===================================================\n');
fprintf('    REPEATABILITY AUDIT                            \n');
fprintf('===================================================\n');
fprintf('MCU endpoint              : %s:%d\n', ...
    core.Firmware.describe_mcu_endpoint(cfg.mcu), ...
    cfg.mcu.port);
fprintf('Sample rate               : %.2f Hz\n', sampleRateHz);
fprintf('Command range             : %.2f -> %.2f %s\n', ...
    double(min(activeInput)), ...
    double(max(activeInput)), ...
    cfg.actuator.units);
fprintf('Run count                 : %.0f\n', repeatabilityRunCount);
fprintf('Active samples per run    : %.0f\n', activeSampleCount);
fprintf('Active duration           : %.2f s\n', activeDurationSeconds);
fprintf('Reset tail                : %.2f s before/after active command\n', resetDurationSeconds);
fprintf('===================================================\n\n');

rawRuns = cell(repeatabilityRunCount, 1);
analysisRuns = cell(repeatabilityRunCount, 1);
yMatrix = zeros(activeSampleCount, repeatabilityRunCount);

for runIndex = 1:repeatabilityRunCount
    runName = sprintf( ...
        "repeatability dynamic probe %02d of %02d", ...
        runIndex, ...
        repeatabilityRunCount);
    fprintf("  repeatability progress: %5.1f%% (%02d/%02d)\n", ...
        100 * runIndex / repeatabilityRunCount, ...
        runIndex, ...
        repeatabilityRunCount);

    rawRun = core.RunAcquisition.acquire_raw_run( ...
        cfg, ...
        protocol, ...
        appliedInput, ...
        runName);
    analysisRun = slice_raw_run_samples(rawRun, analysisIndices);

    rawRuns{runIndex} = rawRun;
    analysisRuns{runIndex} = analysisRun;
    yMatrix(:, runIndex) = double(analysisRun.y(:));

    apply_cooldown_between_runs( ...
        cooldownSecondsBetweenRuns, ...
        runIndex, ...
        repeatabilityRunCount);
end

tSeconds = core.RunData.elapsed_time_seconds(analysisRuns{1}.t);
uMeasured = double(analysisRuns{1}.u(:));

%% ========================================================================
%  REPEATABILITY METRICS
%  ========================================================================
ensembleCenter = median(yMatrix, 2);
yStdProfile = std(yMatrix, 0, 2);
residualMatrix = yMatrix - ensembleCenter;
worstCaseDeviations = max(abs(residualMatrix), [], 2);
[peakDeviation, peakDeviationIndex] = max(worstCaseDeviations);
tPeakError = tSeconds(peakDeviationIndex);
responseSpan = max(ensembleCenter) - min(ensembleCenter);
timeLocalStdP95 = local_percentile(yStdProfile, 95);
timeLocalStdP99 = local_percentile(yStdProfile, 99);
timeLocalStdMaximum = max(yStdProfile);
repeatabilityNoisePercent = 100 * core.RunData.calculate_safe_ratio( ...
    timeLocalStdP95, ...
    responseSpan);
peakDeviationPercent = 100 * core.RunData.calculate_safe_ratio( ...
    peakDeviation, ...
    responseSpan);

%% ========================================================================
%  REPEATABILITY VERDICT
%  ========================================================================
fprintf('\n===================================================\n');
fprintf('    REPEATABILITY SUMMARY                          \n');
fprintf('===================================================\n');
fprintf('Number of test cycles     : %.0f runs\n', repeatabilityRunCount);
fprintf('Response span             : %.2f %s\n', responseSpan, cfg.output.units);
fprintf('Time-local std p95        : %.2f %s\n', timeLocalStdP95, cfg.output.units);
fprintf('Time-local std p99        : %.2f %s\n', timeLocalStdP99, cfg.output.units);
fprintf('Time-local std max        : %.2f %s\n', timeLocalStdMaximum, cfg.output.units);
fprintf('Repeatability noise       : %.2f%% of response span\n', repeatabilityNoisePercent);
fprintf('Peak deviation            : %.2f %s at %.2f s (%.2f%%)\n', ...
    peakDeviation, ...
    cfg.output.units, ...
    tPeakError, ...
    peakDeviationPercent);

if ~isfinite(repeatabilityNoisePercent)
    fprintf('===================================================\n');
    error('SYSID:RepeatabilityResponseTooSmall', ...
        'Repeatability audit failed because response span %.2f %s is too small to normalize.', ...
        responseSpan, ...
        cfg.output.units);
end

if repeatabilityNoisePercent <= 2.0
    fprintf('Verdict                   : ✅ EXCELLENT REPEATABILITY\n');
elseif repeatabilityNoisePercent <= 5.0
    fprintf('Verdict                   : ⚠️ MARGINAL REPEATABILITY\n');
else
    fprintf('===================================================\n');
    error('SYSID:RepeatabilityCriticalFailure', ...
        'Repeatability critical failure. P95 noise is %.2f%%, above the 5%% modeling threshold.', ...
        repeatabilityNoisePercent);
end
fprintf('===================================================\n');

%% ========================================================================
%  VISUAL REPEATABILITY ENVELOPE
%  ========================================================================
figure('Name', 'Multi-Run Repeatability Map', 'NumberTitle', 'off');

subplot(2,1,1);
stairs(tSeconds, uMeasured, 'Color', [0.45 0.45 0.45], 'LineWidth', 1.1);
title('Repeated Command');
xlabel('Time (seconds)');
ylabel(sprintf('Command (%s)', cfg.actuator.units));
grid on;

subplot(2,1,2);
plot(tSeconds, yMatrix, 'Color', [0.8 0.8 0.8], 'LineWidth', 0.8);
hold on;
plot(tSeconds, ensembleCenter, 'b', 'LineWidth', 2, 'DisplayName', 'Median response');
plot(tSeconds, ensembleCenter + 2 * yStdProfile, 'r--', 'LineWidth', 1.2, 'DisplayName', 'Median +/- 2 std');
plot(tSeconds, ensembleCenter - 2 * yStdProfile, 'r--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(tPeakError, yMatrix(peakDeviationIndex, :), 'kx', 'MarkerSize', 10, 'LineWidth', 1.5, 'DisplayName', 'Peak deviation samples');
plot(tPeakError, ensembleCenter(peakDeviationIndex), 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 6, 'DisplayName', 'Peak deviation center');
title('Output Repeatability Envelope');
xlabel('Time (seconds)');
ylabel(sprintf('Output (%s)', cfg.output.units));
legend('Location', 'best');
grid on;

function appliedInput = build_repeatability_input(actuatorCfg, tSeconds, usefulBandwidthHz, sampleRateHz)
inputLower = double(actuatorCfg.lowerLimit);
inputUpper = double(actuatorCfg.upperLimit);
inputCenter = 0.5 * (inputLower + inputUpper);
inputAmplitude = 0.5 * (inputUpper - inputLower);
firstFrequencyHz = min(max(0.10, 0.25 * usefulBandwidthHz), 0.20 * sampleRateHz);
secondFrequencyHz = min(max(0.25, 0.70 * usefulBandwidthHz), 0.35 * sampleRateHz);
shape = 0.65 * sin(2 * pi * firstFrequencyHz * tSeconds) + ...
    0.35 * sin(2 * pi * secondFrequencyHz * tSeconds + pi / 4);
shapeMinimum = min(shape);
shapeSpan = max(shape) - shapeMinimum;

if ~isfinite(shapeSpan) || shapeSpan <= 0
    error("SYSID:InvalidRepeatabilityCommandShape", ...
        "Repeatability command shape must have positive finite span.");
end

shape = 2 * (shape - shapeMinimum) / shapeSpan - 1;
rawInput = inputCenter + inputAmplitude * shape;
rawInput = min(max(rawInput, inputLower), inputUpper);
appliedInput = core.ActuatorInput.cast_actuator_input_values(actuatorCfg, rawInput);
end

function slicedRun = slice_raw_run_samples(rawRun, sampleIndices)
slicedRun = rawRun;
sampleCount = numel(rawRun.y);
fieldNames = string(fieldnames(rawRun));

for fieldIndex = 1:numel(fieldNames)
    fieldName = fieldNames(fieldIndex);
    fieldValue = rawRun.(fieldName);

    if ~(isnumeric(fieldValue) || islogical(fieldValue)) || ...
            ~isvector(fieldValue) || numel(fieldValue) ~= sampleCount
        continue
    end

    slicedRun.(fieldName) = fieldValue(sampleIndices);
end
end

function apply_cooldown_between_runs(cooldownSeconds, runIndex, runCount)
if runIndex >= runCount || cooldownSeconds <= 0
    return
end

pause(cooldownSeconds);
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
