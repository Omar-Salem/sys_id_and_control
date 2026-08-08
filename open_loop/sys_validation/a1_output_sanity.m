%% ========================================================================
%  SENSOR SANITY
%  ========================================================================
clearvars -except settling_time bandwidth_hz; clc; close all;
addpath(fileparts(fileparts(mfilename("fullpath"))));

cfg = core.build_cfg();
protocol = core.build_firmware_protocol_contract(cfg.actuator);

sampleRateHz = double(cfg.mcu.sampleRateHz);
Ts = 1 / sampleRateHz;

phaseDurationSeconds = double(settling_time);
alternationFrequencyHz = double(bandwidth_hz);

activeCommandFraction = 0.9;
alternateCommandFraction = 0.5;
steadyWindowFraction = 0.2;
sensorSanityRepeatCount = 5;
transitionDurationFraction = 0.5;
cooldownSecondsBetweenRuns = phaseDurationSeconds;

phaseSampleCount = max(2, round(phaseDurationSeconds * sampleRateHz));
transitionSampleCount = max(2, round(transitionDurationFraction * phaseSampleCount));
steadySampleCount = max(2, round(phaseSampleCount * steadyWindowFraction));
steadyWindowGuardSampleCount = min(3, max(0, steadySampleCount - 3));

[inactiveCommand, activeCommand, alternateCommand] = sensor_sanity_command_levels( ...
    cfg.actuator, ...
    activeCommandFraction, ...
    alternateCommandFraction);

[appliedCommand, phaseIndices] = build_sensor_sanity_command( ...
    cfg.actuator, ...
    inactiveCommand, ...
    activeCommand, ...
    alternateCommand, ...
    phaseSampleCount, ...
    transitionSampleCount, ...
    steadyWindowFraction, ...
    steadyWindowGuardSampleCount, ...
    alternationFrequencyHz, ...
    sampleRateHz);

fprintf("\nSENSOR SANITY ACQUISITION\n");
fprintf("  endpoint %s:%d | %.2f Hz | %.0f runs | %.0f samples/run\n", ...
    core.describe_mcu_endpoint(cfg.mcu), ...
    cfg.mcu.port, ...
    sampleRateHz, ...
    sensorSanityRepeatCount, ...
    numel(appliedCommand));
fprintf("  commands %.2f -> %.2f -> %.2f %s | ramp %.2f s | steady %.0f samples, guard %.0f\n\n", ...
    double(inactiveCommand), ...
    double(activeCommand), ...
    double(alternateCommand), ...
    cfg.actuator.units, ...
    transitionSampleCount * Ts, ...
    steadySampleCount, ...
    steadyWindowGuardSampleCount);

rawRuns = cell(sensorSanityRepeatCount, 1);
runSummaries = repmat(make_empty_sensor_sanity_run_summary(), sensorSanityRepeatCount, 1);

for repeatIndex = 1:sensorSanityRepeatCount
    runName = sprintf( ...
        "sensor sanity stress test %02d of %02d", ...
        repeatIndex, ...
        sensorSanityRepeatCount);
    fprintf("  sensor sanity progress: %5.1f%% (%02d/%02d)\n", ...
        100 * repeatIndex / sensorSanityRepeatCount, ...
        repeatIndex, ...
        sensorSanityRepeatCount);

    rawRun = core.acquire_raw_run( ...
        cfg, ...
        protocol, ...
        appliedCommand, ...
        runName);

    y_measured = double(rawRun.y(:));
    runSummary = characterize_sensor_sanity_run(y_measured, phaseIndices);
    runSummary.sanityChecks = evaluate_output_sanity( ...
        y_measured, ...
        phaseIndices, ...
        runSummary.baseline, ...
        runSummary.activeResponse, ...
        runName);

    rawRuns{repeatIndex} = rawRun;
    runSummaries(repeatIndex) = runSummary;

    apply_cooldown_between_runs( ...
        cooldownSecondsBetweenRuns, ...
        repeatIndex, ...
        sensorSanityRepeatCount);
end

fluctuationSummary = summarize_sensor_sanity_fluctuation(runSummaries);
if sensor_sanity_checks_passed(runSummaries)
    print_sensor_sanity_summary( ...
        runSummaries, ...
        fluctuationSummary, ...
        cfg.output.units);
else
    print_sensor_sanity_failure_report(runSummaries);
end

plotRun = rawRuns{sensorSanityRepeatCount};
t_total = core.elapsed_time_seconds(plotRun.t);
u_measured = double(plotRun.u(:));
y_measured = double(plotRun.y(:));
plot_sensor_sanity_audit( ...
    t_total, ...
    u_measured, ...
    y_measured, ...
    runSummaries(sensorSanityRepeatCount).baseline, ...
    cfg.actuator.units, ...
    cfg.output.units);

assert_sensor_sanity_checks_passed(runSummaries);

function [inactiveCommand, activeCommand, alternateCommand] = sensor_sanity_command_levels( ...
    actuatorCfg, activeCommandFraction, alternateCommandFraction)
commandSpan = core.calculate_actuator_command_span(actuatorCfg);
inactiveCommand = core.cast_actuator_command_values( ...
    actuatorCfg, ...
    actuatorCfg.lowerLimit);
activeCommand = core.cast_actuator_command_values( ...
    actuatorCfg, ...
    actuatorCfg.lowerLimit + activeCommandFraction * commandSpan);
alternateCommand = core.cast_actuator_command_values( ...
    actuatorCfg, ...
    actuatorCfg.lowerLimit + alternateCommandFraction * commandSpan);
end

function [appliedCommand, phaseIndices] = build_sensor_sanity_command( ...
    actuatorCfg, inactiveCommand, activeCommand, alternateCommand, ...
    phaseSampleCount, transitionSampleCount, steadyWindowFraction, ...
    steadyWindowGuardSampleCount, alternationFrequencyHz, sampleRateHz)
totalSampleCount = 6 * phaseSampleCount + 4 * transitionSampleCount;
commandValues = zeros(totalSampleCount, 1);
phaseIndices = struct();
writeIndex = 1;

[commandValues, phaseIndices.initialInactive, writeIndex] = write_hold_segment( ...
    commandValues, ...
    writeIndex, ...
    inactiveCommand, ...
    phaseSampleCount);
[commandValues, writeIndex] = write_ramp_segment( ...
    commandValues, ...
    writeIndex, ...
    inactiveCommand, ...
    activeCommand, ...
    transitionSampleCount);
[commandValues, phaseIndices.active, writeIndex] = write_hold_segment( ...
    commandValues, ...
    writeIndex, ...
    activeCommand, ...
    phaseSampleCount);
[commandValues, writeIndex] = write_ramp_segment( ...
    commandValues, ...
    writeIndex, ...
    activeCommand, ...
    inactiveCommand, ...
    transitionSampleCount);
[commandValues, phaseIndices.returnInactive, writeIndex] = write_hold_segment( ...
    commandValues, ...
    writeIndex, ...
    inactiveCommand, ...
    phaseSampleCount);
[commandValues, writeIndex] = write_ramp_segment( ...
    commandValues, ...
    writeIndex, ...
    inactiveCommand, ...
    alternateCommand, ...
    transitionSampleCount);
[commandValues, phaseIndices.alternate, writeIndex] = write_hold_segment( ...
    commandValues, ...
    writeIndex, ...
    alternateCommand, ...
    phaseSampleCount);
[commandValues, phaseIndices.toggle, writeIndex, finalToggleCommand] = write_slew_limited_toggle_segment( ...
    commandValues, ...
    writeIndex, ...
    inactiveCommand, ...
    alternateCommand, ...
    phaseSampleCount, ...
    transitionSampleCount, ...
    alternationFrequencyHz, ...
    sampleRateHz);
[commandValues, writeIndex] = write_ramp_segment( ...
    commandValues, ...
    writeIndex, ...
    finalToggleCommand, ...
    inactiveCommand, ...
    transitionSampleCount);
[commandValues, phaseIndices.finalInactive, writeIndex] = write_hold_segment( ...
    commandValues, ...
    writeIndex, ...
    inactiveCommand, ...
    phaseSampleCount);

if writeIndex ~= totalSampleCount + 1
    error("SensorSanity:CommandAssemblyLengthMismatch", ...
        "Sensor sanity command assembly produced %.0f samples, expected %.0f.", ...
        writeIndex - 1, ...
        totalSampleCount);
end

phaseIndices = assign_sensor_sanity_steady_indices( ...
    phaseIndices, ...
    steadyWindowFraction, ...
    steadyWindowGuardSampleCount);
appliedCommand = core.cast_actuator_command_values(actuatorCfg, commandValues);
end

function [commandValues, holdIndices, nextWriteIndex] = write_hold_segment( ...
    commandValues, writeIndex, commandValue, sampleCount)
lastIndex = writeIndex + sampleCount - 1;
holdIndices = writeIndex:lastIndex;
commandValues(holdIndices) = double(commandValue);
nextWriteIndex = lastIndex + 1;
end

function [commandValues, nextWriteIndex] = write_ramp_segment( ...
    commandValues, writeIndex, startCommand, endCommand, sampleCount)
lastIndex = writeIndex + sampleCount - 1;
rampIndices = writeIndex:lastIndex;
commandValues(rampIndices) = linspace( ...
    double(startCommand), ...
    double(endCommand), ...
    sampleCount).';
nextWriteIndex = lastIndex + 1;
end

function [commandValues, toggleIndices, nextWriteIndex, finalCommand] = write_slew_limited_toggle_segment( ...
    commandValues, writeIndex, inactiveCommand, alternateCommand, sampleCount, ...
    transitionSampleCount, alternationFrequencyHz, sampleRateHz)
lastIndex = writeIndex + sampleCount - 1;
toggleIndices = writeIndex:lastIndex;
sampleTime = (0:(sampleCount - 1)).' / sampleRateHz;
toggleMask = sin(2 * pi * alternationFrequencyHz * sampleTime) >= 0;
targetValues = repmat(double(inactiveCommand), sampleCount, 1);
targetValues(toggleMask) = double(alternateCommand);
toggleValues = slew_limit_command_values(targetValues, transitionSampleCount);
commandValues(toggleIndices) = toggleValues;
nextWriteIndex = lastIndex + 1;
finalCommand = toggleValues(end);
end

function limitedValues = slew_limit_command_values(targetValues, transitionSampleCount)
targetValues = double(targetValues(:));
limitedValues = zeros(size(targetValues));
limitedValues(1) = targetValues(1);
commandSpan = max(targetValues) - min(targetValues);
maximumStep = commandSpan / max(1, transitionSampleCount - 1);

if maximumStep <= eps
    limitedValues = targetValues;
    return
end

for sampleIndex = 2:numel(targetValues)
    requestedStep = targetValues(sampleIndex) - limitedValues(sampleIndex - 1);
    limitedStep = min(max(requestedStep, -maximumStep), maximumStep);
    limitedValues(sampleIndex) = limitedValues(sampleIndex - 1) + limitedStep;
end
end

function phaseIndices = assign_sensor_sanity_steady_indices( ...
    phaseIndices, steadyWindowFraction, steadyWindowGuardSampleCount)
phaseIndices.initialInactiveSteady = trailing_phase_indices( ...
    phaseIndices.initialInactive(1), ...
    phaseIndices.initialInactive(end), ...
    steadyWindowFraction, ...
    steadyWindowGuardSampleCount);
phaseIndices.activeSteady = trailing_phase_indices( ...
    phaseIndices.active(1), ...
    phaseIndices.active(end), ...
    steadyWindowFraction, ...
    steadyWindowGuardSampleCount);
phaseIndices.returnInactiveSteady = trailing_phase_indices( ...
    phaseIndices.returnInactive(1), ...
    phaseIndices.returnInactive(end), ...
    steadyWindowFraction, ...
    steadyWindowGuardSampleCount);
phaseIndices.alternateSteady = trailing_phase_indices( ...
    phaseIndices.alternate(1), ...
    phaseIndices.alternate(end), ...
    steadyWindowFraction, ...
    steadyWindowGuardSampleCount);
phaseIndices.finalInactiveSteady = trailing_phase_indices( ...
    phaseIndices.finalInactive(1), ...
    phaseIndices.finalInactive(end), ...
    steadyWindowFraction, ...
    steadyWindowGuardSampleCount);
end

function runSummary = make_empty_sensor_sanity_run_summary()
runSummary = struct();
runSummary.baseline = struct();
runSummary.activeResponse = struct();
runSummary.sanityChecks = make_empty_sensor_sanity_check_summary();
runSummary.outputSpan = nan;
runSummary.initialInactiveStd = nan;
runSummary.initialInactiveDetrendedStd = nan;
runSummary.initialInactiveSteadyStd = nan;
runSummary.returnInactiveSteadyStd = nan;
runSummary.finalInactiveSteadyStd = nan;
runSummary.activeSteadyStd = nan;
runSummary.alternateSteadyStd = nan;
runSummary.baselineMedian = nan;
runSummary.activeSteadyMedian = nan;
runSummary.alternateSteadyMedian = nan;
end

function runSummary = characterize_sensor_sanity_run(yMeasured, phaseIndices)
yMeasured = double(yMeasured(:));
initialInactiveOutput = yMeasured(phaseIndices.initialInactive);
initialInactiveSteadyOutput = yMeasured(phaseIndices.initialInactiveSteady);
returnInactiveSteadyOutput = yMeasured(phaseIndices.returnInactiveSteady);
finalInactiveSteadyOutput = yMeasured(phaseIndices.finalInactiveSteady);
activeSteadyOutput = yMeasured(phaseIndices.activeSteady);
alternateSteadyOutput = yMeasured(phaseIndices.alternateSteady);
baselineSummary = characterize_inactive_baseline(yMeasured, phaseIndices);
activeResponseSummary = characterize_active_response( ...
    yMeasured, ...
    phaseIndices, ...
    baselineSummary.outputMedian);

runSummary = make_empty_sensor_sanity_run_summary();
runSummary.baseline = baselineSummary;
runSummary.activeResponse = activeResponseSummary;
runSummary.outputSpan = max(yMeasured) - min(yMeasured);
runSummary.initialInactiveStd = std(initialInactiveOutput, 0);
runSummary.initialInactiveDetrendedStd = detrended_std(initialInactiveOutput);
runSummary.initialInactiveSteadyStd = std(initialInactiveSteadyOutput, 0);
runSummary.returnInactiveSteadyStd = std(returnInactiveSteadyOutput, 0);
runSummary.finalInactiveSteadyStd = std(finalInactiveSteadyOutput, 0);
runSummary.activeSteadyStd = std(activeSteadyOutput, 0);
runSummary.alternateSteadyStd = std(alternateSteadyOutput, 0);
runSummary.baselineMedian = baselineSummary.outputMedian;
runSummary.activeSteadyMedian = activeResponseSummary.activeSteadyMedian;
runSummary.alternateSteadyMedian = activeResponseSummary.alternateSteadyMedian;
end

function checkSummary = make_empty_sensor_sanity_check_summary()
checkSummary = struct();
checkSummary.runName = "";
checkSummary.baselineFloorEstimated = false;
checkSummary.baselineFailureDetail = "";
checkSummary.outputVaries = false;
checkSummary.outputVariesFailureDetail = "";
checkSummary.activeResponseDetected = false;
checkSummary.activeResponseFailureDetail = "";
checkSummary.outputSpikeCheckPassed = false;
checkSummary.outputSpikeFailureDetail = "";
checkSummary.allChecksPassed = false;
end

function fluctuationSummary = summarize_sensor_sanity_fluctuation(runSummaries)
fluctuationSummary = struct();
fluctuationSummary.initialInactiveStd = summarize_metric([runSummaries.initialInactiveStd]);
fluctuationSummary.initialInactiveDetrendedStd = summarize_metric([runSummaries.initialInactiveDetrendedStd]);
fluctuationSummary.initialInactiveSteadyStd = summarize_metric([runSummaries.initialInactiveSteadyStd]);
fluctuationSummary.returnInactiveSteadyStd = summarize_metric([runSummaries.returnInactiveSteadyStd]);
fluctuationSummary.finalInactiveSteadyStd = summarize_metric([runSummaries.finalInactiveSteadyStd]);
fluctuationSummary.activeSteadyStd = summarize_metric([runSummaries.activeSteadyStd]);
fluctuationSummary.alternateSteadyStd = summarize_metric([runSummaries.alternateSteadyStd]);
fluctuationSummary.baselineMedianStdAcrossRuns = std([runSummaries.baselineMedian], 0);
fluctuationSummary.activeSteadyMedianStdAcrossRuns = std([runSummaries.activeSteadyMedian], 0);
fluctuationSummary.alternateSteadyMedianStdAcrossRuns = std([runSummaries.alternateSteadyMedian], 0);
end

function metric = summarize_metric(values)
rawValues = double(values(:));
validMask = isfinite(rawValues);
validValues = rawValues(validMask);
validIndices = find(validMask);

metric = struct();
metric.mean = nan;
metric.median = nan;
metric.maximum = nan;
metric.maximumIndex = nan;

if isempty(validValues)
    return
end

metric.mean = mean(validValues);
metric.median = median(validValues);
[metric.maximum, localMaximumIndex] = max(validValues);
metric.maximumIndex = validIndices(localMaximumIndex);
end

function print_sensor_sanity_summary(runSummaries, fluctuationSummary, outputUnits)
[worstStd, worstPhaseName, worstRunIndex] = worst_steady_std(fluctuationSummary);

fprintf('\n===================================================\n');
fprintf('    SENSOR SANITY SUMMARY                          \n');
fprintf('===================================================\n');
fprintf('  status:             %s\n', sensor_sanity_status_text(true));
fprintf('  runs:               %.0f\n', numel(runSummaries));
print_sensor_sanity_check_summary(runSummaries);
fprintf('  typical steady std: inactive %.2f | active %.2f | alternate %.2f %s\n', ...
    fluctuationSummary.finalInactiveSteadyStd.median, ...
    fluctuationSummary.activeSteadyStd.median, ...
    fluctuationSummary.alternateSteadyStd.median, ...
    outputUnits);
fprintf('  worst steady std:   %.2f %s (%s, run %.0f)\n', ...
    worstStd, ...
    outputUnits, ...
    worstPhaseName, ...
    worstRunIndex);
print_steady_fluctuation_ratio(worstStd, runSummaries, outputUnits);
fprintf('  baseline repeatability: %.2f %s std of inactive medians\n', ...
    fluctuationSummary.baselineMedianStdAcrossRuns, ...
    outputUnits);

fprintf('===================================================\n');
end

function print_sensor_sanity_failure_report(runSummaries)
fprintf('\n===================================================\n');
fprintf('    SENSOR SANITY FAILED                           \n');
fprintf('===================================================\n');
fprintf('  status:             %s\n', sensor_sanity_status_text(false));
fprintf('  runs:               %.0f\n', numel(runSummaries));
print_failed_sensor_sanity_checks(runSummaries);
print_failed_sensor_sanity_runs(runSummaries);
fprintf('===================================================\n');
end

function print_steady_fluctuation_ratio(worstStd, runSummaries, outputUnits)
typicalResponse = typical_sensor_sanity_response(runSummaries);
fluctuationRatio = core.calculate_safe_ratio(worstStd, typicalResponse);
qualityText = steady_fluctuation_quality_text(fluctuationRatio);

fprintf('  steady fluctuation ratio: %.2f%% of %.2f %s response (%s)\n', ...
    100 * fluctuationRatio, ...
    typicalResponse, ...
    outputUnits, ...
    qualityText);
end

function typicalResponse = typical_sensor_sanity_response(runSummaries)
responseValues = nan(numel(runSummaries), 1);

for runIndex = 1:numel(runSummaries)
    responseValues(runIndex) = runSummaries(runIndex).activeResponse.maximumBaselineRelativeResponse;
end

validResponseValues = responseValues(isfinite(responseValues) & responseValues > 0);
if isempty(validResponseValues)
    typicalResponse = nan;
    return
end

typicalResponse = median(validResponseValues);
end

function qualityText = steady_fluctuation_quality_text(fluctuationRatio)
if ~isfinite(fluctuationRatio)
    qualityText = "unknown";
    return
end

if fluctuationRatio <= 0.02
    qualityText = "excellent";
    return
end

if fluctuationRatio <= 0.05
    qualityText = "OK";
    return
end

if fluctuationRatio <= 0.10
    qualityText = "marginal";
    return
end

qualityText = "bad";
end

function print_sensor_sanity_check_summary(runSummaries)
fprintf('  checks:\n');
print_sensor_sanity_check_line( ...
    "inactive baseline noise floor is measurable", ...
    "inactive baseline noise floor is not measurable", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "baselineFloorEstimated"), ...
    first_sensor_sanity_check_failure(runSummaries, "baselineFloorEstimated"));
print_sensor_sanity_check_line( ...
    "sensor output changes during stress command", ...
    "sensor output did not change during stress command", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "outputVaries"), ...
    first_sensor_sanity_check_failure(runSummaries, "outputVaries"));
print_sensor_sanity_check_line( ...
    "active command response clears baseline floor", ...
    "active command response does not clear baseline floor", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "activeResponseDetected"), ...
    first_sensor_sanity_check_failure(runSummaries, "activeResponseDetected"));
print_sensor_sanity_check_line( ...
    "steady windows have no isolated output spikes", ...
    "isolated output spike found inside a steady window", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "outputSpikeCheckPassed"), ...
    first_sensor_sanity_check_failure(runSummaries, "outputSpikeCheckPassed"));
end

function print_failed_sensor_sanity_checks(runSummaries)
fprintf('  failed checks:\n');
print_failed_sensor_sanity_check_line( ...
    "inactive baseline noise floor is not measurable", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "baselineFloorEstimated"), ...
    first_sensor_sanity_check_failure(runSummaries, "baselineFloorEstimated"));
print_failed_sensor_sanity_check_line( ...
    "sensor output did not change during stress command", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "outputVaries"), ...
    first_sensor_sanity_check_failure(runSummaries, "outputVaries"));
print_failed_sensor_sanity_check_line( ...
    "active command response does not clear baseline floor", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "activeResponseDetected"), ...
    first_sensor_sanity_check_failure(runSummaries, "activeResponseDetected"));
print_failed_sensor_sanity_check_line( ...
    "isolated output spike found inside a steady window", ...
    all_sensor_sanity_check_flag_passes(runSummaries, "outputSpikeCheckPassed"), ...
    first_sensor_sanity_check_failure(runSummaries, "outputSpikeCheckPassed"));
end

function print_failed_sensor_sanity_check_line(failText, passed, failureDetail)
if passed
    return
end

fprintf("    %s %s", sensor_sanity_check_marker_text(false), failText);

if strlength(string(failureDetail)) > 0
    fprintf(": %s", failureDetail);
end

fprintf("\n");
end

function print_sensor_sanity_check_line(passText, failText, passed, failureDetail)
checkText = failText;
if passed
    checkText = passText;
end

fprintf("    %s %s", sensor_sanity_check_marker_text(passed), checkText);

if ~passed && strlength(string(failureDetail)) > 0
    fprintf(": %s", failureDetail);
end

fprintf("\n");
end

function allChecksPassed = all_sensor_sanity_check_flag_passes(runSummaries, checkFlagName)
allChecksPassed = true;

for runIndex = 1:numel(runSummaries)
    allChecksPassed = allChecksPassed && runSummaries(runIndex).sanityChecks.(checkFlagName);
end
end

function failureDetail = first_sensor_sanity_check_failure(runSummaries, checkFlagName)
failureDetail = "";

for runIndex = 1:numel(runSummaries)
    checkSummary = runSummaries(runIndex).sanityChecks;
    if checkSummary.(checkFlagName)
        continue
    end

    failureDetail = sprintf( ...
        "run %02.0f: %s", ...
        runIndex, ...
        sensor_sanity_failure_detail_for_check(checkSummary, checkFlagName));
    return
end
end

function failureDetail = sensor_sanity_failure_detail_for_check(checkSummary, checkFlagName)
switch checkFlagName
    case "baselineFloorEstimated"
        failureDetail = checkSummary.baselineFailureDetail;
    case "outputVaries"
        failureDetail = checkSummary.outputVariesFailureDetail;
    case "activeResponseDetected"
        failureDetail = checkSummary.activeResponseFailureDetail;
    case "outputSpikeCheckPassed"
        failureDetail = checkSummary.outputSpikeFailureDetail;
    otherwise
        error("SensorSanity:UnknownCheckFlag", ...
            "Unknown sensor sanity check flag '%s'.", checkFlagName);
end
end

function [worstStd, worstPhaseName, worstRunIndex] = worst_steady_std(fluctuationSummary)
phaseNames = [
    "initial inactive"
    "return inactive"
    "final inactive"
    "active"
    "alternate"];
worstValues = [
    fluctuationSummary.initialInactiveSteadyStd.maximum
    fluctuationSummary.returnInactiveSteadyStd.maximum
    fluctuationSummary.finalInactiveSteadyStd.maximum
    fluctuationSummary.activeSteadyStd.maximum
    fluctuationSummary.alternateSteadyStd.maximum];
worstRunIndices = [
    fluctuationSummary.initialInactiveSteadyStd.maximumIndex
    fluctuationSummary.returnInactiveSteadyStd.maximumIndex
    fluctuationSummary.finalInactiveSteadyStd.maximumIndex
    fluctuationSummary.activeSteadyStd.maximumIndex
    fluctuationSummary.alternateSteadyStd.maximumIndex];

[worstStd, worstPhaseIndex] = max(worstValues);
worstPhaseName = phaseNames(worstPhaseIndex);
worstRunIndex = worstRunIndices(worstPhaseIndex);
end

function print_failed_sensor_sanity_runs(runSummaries)
fprintf('  failures:\n');

for runIndex = 1:numel(runSummaries)
    checkSummary = runSummaries(runIndex).sanityChecks;
    if checkSummary.allChecksPassed
        continue
    end

    fprintf("    run %02.0f: %s\n", ...
        runIndex, ...
        sensor_sanity_failure_detail(checkSummary));
end
end

function failureDetail = sensor_sanity_failure_detail(checkSummary)
if ~checkSummary.baselineFloorEstimated
    failureDetail = checkSummary.baselineFailureDetail;
    return
end

if ~checkSummary.outputVaries
    failureDetail = checkSummary.outputVariesFailureDetail;
    return
end

if ~checkSummary.activeResponseDetected
    failureDetail = checkSummary.activeResponseFailureDetail;
    return
end

if ~checkSummary.outputSpikeCheckPassed
    failureDetail = checkSummary.outputSpikeFailureDetail;
    return
end

failureDetail = "unknown sensor sanity failure";
end

function statusText = sensor_sanity_status_text(isPassed)
if isPassed
    statusText = "✅ PASS";
    return
end

statusText = "❌ FAIL";
end

function markerText = sensor_sanity_check_marker_text(isPassed)
if isPassed
    markerText = "✅";
    return
end

markerText = "❌";
end

function checkSummary = evaluate_output_sanity( ...
    yMeasured, phaseIndices, baselineSummary, activeResponseSummary, runName)
yMeasured = double(yMeasured(:));

maximumOutput = max(yMeasured);
minimumOutput = min(yMeasured);
outputSpan = maximumOutput - minimumOutput;
checkSummary = make_empty_sensor_sanity_check_summary();
checkSummary.runName = string(runName);
checkSummary.baselineFloorEstimated = isfinite(baselineSummary.outputRobustStd) && ...
    isfinite(baselineSummary.outputDrift) && ...
    isfinite(baselineSummary.outputLargestAdjacentJump) && ...
    isfinite(activeResponseSummary.minimumDetectableResponse);
checkSummary.baselineFailureDetail = "baseline noise/drift/step metrics are not finite";
checkSummary.outputVaries = outputSpan > eps;
checkSummary.outputVariesFailureDetail = "output did not vary during the stress command";
checkSummary.activeResponseDetected = activeResponseSummary.maximumBaselineRelativeResponse > ...
    activeResponseSummary.minimumDetectableResponse;
checkSummary.activeResponseFailureDetail = ...
    "active response is not above inactive baseline noise/quantization floor";
[checkSummary.outputSpikeCheckPassed, checkSummary.outputSpikeFailureDetail] = output_spike_check_passes(yMeasured, phaseIndices, runName);
checkSummary.allChecksPassed = checkSummary.baselineFloorEstimated && ...
    checkSummary.outputVaries && ...
    checkSummary.activeResponseDetected && ...
    checkSummary.outputSpikeCheckPassed;
end

function assert_sensor_sanity_checks_passed(runSummaries)
if sensor_sanity_checks_passed(runSummaries)
    return
end

error("SensorSanity:ChecksFailed", ...
    "Sensor sanity failed. See failure report above.");
end

function allChecksPassed = sensor_sanity_checks_passed(runSummaries)
allChecksPassed = true;

for runIndex = 1:numel(runSummaries)
    allChecksPassed = allChecksPassed && runSummaries(runIndex).sanityChecks.allChecksPassed;
end
end

function plot_sensor_sanity_audit(tSeconds, uMeasured, yMeasured, baselineSummary, actuatorUnits, outputUnits)
outputSlewRate = diff(yMeasured) ./ diff(tSeconds);

figure('Name', 'Real Hardware Sensor Sanity Audit');
subplot(3,1,1);
stairs(tSeconds, uMeasured, 'Color', [0.45 0.45 0.45], 'LineWidth', 1.1);
title('Applied Hardware Stress Command');
ylabel(sprintf('Command (%s)', actuatorUnits));
grid on;

subplot(3,1,2);
plot(tSeconds, yMeasured, 'b', 'LineWidth', 1.3);
hold on;
yline(baselineSummary.outputMedian, '--k', 'Initial baseline median', 'LineWidth', 1.1);
title('Measured Sensor Output');
ylabel(sprintf('Output (%s)', outputUnits));
grid on;

subplot(3,1,3);
plot(tSeconds(1:end - 1), abs(outputSlewRate), 'r', 'LineWidth', 1.1);
title('Observed Output Slew Rate');
xlabel('Time (seconds)');
ylabel(sprintf('|d output / dt| (%s/s)', outputUnits));
grid on;
end

function indices = trailing_phase_indices( ...
    firstIndex, lastIndex, steadyWindowFraction, steadyWindowGuardSampleCount)
phaseSampleCount = lastIndex - firstIndex + 1;
steadySampleCount = max(2, round(phaseSampleCount * steadyWindowFraction));
steadyStartIndex = max(firstIndex, lastIndex - steadySampleCount + 1);
indices = steadyStartIndex:lastIndex;

if numel(indices) <= steadyWindowGuardSampleCount + 2
    return
end

indices = indices((steadyWindowGuardSampleCount + 1):end);
end

function baselineSummary = characterize_inactive_baseline(yMeasured, phaseIndices)
initialInactiveOutput = double(yMeasured(phaseIndices.initialInactive));
initialInactiveSteadyOutput = double(yMeasured(phaseIndices.initialInactiveSteady));

baselineSummary = struct();
baselineSummary.outputMedian = median(initialInactiveSteadyOutput);
baselineSummary.outputRobustStd = robust_std_from_mad(initialInactiveOutput);
baselineSummary.outputDrift = final_window_drift(initialInactiveOutput);
baselineSummary.outputLargestAdjacentJump = largest_adjacent_step(initialInactiveOutput);
baselineSummary.outputObservedStep = minimum_nonzero_step(initialInactiveOutput);
end

function activeResponseSummary = characterize_active_response(yMeasured, phaseIndices, baselineOutput)
activeSteadyMedian = median(double(yMeasured(phaseIndices.activeSteady)));
alternateSteadyMedian = median(double(yMeasured(phaseIndices.alternateSteady)));
returnInactiveSteadyMedian = median(double(yMeasured(phaseIndices.returnInactiveSteady)));
finalInactiveSteadyMedian = median(double(yMeasured(phaseIndices.finalInactiveSteady)));
baselineRelativeResponse = abs([ ...
    activeSteadyMedian, ...
    alternateSteadyMedian] - baselineOutput);

activeResponseSummary = struct();
activeResponseSummary.activeSteadyMedian = activeSteadyMedian;
activeResponseSummary.alternateSteadyMedian = alternateSteadyMedian;
activeResponseSummary.returnInactiveBaselineOffset = returnInactiveSteadyMedian - baselineOutput;
activeResponseSummary.finalInactiveBaselineOffset = finalInactiveSteadyMedian - baselineOutput;
activeResponseSummary.maximumBaselineRelativeResponse = max(baselineRelativeResponse);
activeResponseSummary.minimumDetectableResponse = estimate_minimum_detectable_response( ...
    yMeasured, ...
    phaseIndices, ...
    baselineOutput);
end

function minimumDetectableResponse = estimate_minimum_detectable_response( ...
    yMeasured, phaseIndices, baselineOutput)
baselineOutputValues = double(yMeasured(phaseIndices.initialInactive));
noiseBasedResponse = 3 * robust_std_from_mad(baselineOutputValues);
observedStep = minimum_nonzero_step(baselineOutputValues);
scaleBasedFloor = eps(max(1, abs(baselineOutput)));
minimumDetectableResponse = max(noiseBasedResponse, scaleBasedFloor);

if isfinite(observedStep)
    minimumDetectableResponse = max(minimumDetectableResponse, observedStep);
end
end

function robustStd = robust_std_from_mad(values)
values = double(values(:));
medianValue = median(values);
robustStd = 1.4826 * median(abs(values - medianValue));
end

function detrendedStd = detrended_std(values)
values = double(values(:));
sampleIndex = (1:numel(values)).';
trendCoefficients = polyfit(sampleIndex, values, 1);
trendLine = polyval(trendCoefficients, sampleIndex);
detrendedStd = std(values - trendLine, 0);
end

function drift = final_window_drift(values)
values = double(values(:));
windowSampleCount = max(1, round(0.2 * numel(values)));
initialWindow = values(1:windowSampleCount);
finalWindow = values((end - windowSampleCount + 1):end);
drift = median(finalWindow) - median(initialWindow);
end

function largestStep = largest_adjacent_step(values)
steps = abs(diff(double(values(:))));
if isempty(steps)
    largestStep = 0;
    return
end

largestStep = max(steps);
end

function [isPassed, failureDetail] = output_spike_check_passes(yMeasured, phaseIndices, runName)
outputSpikeAcceptanceMargin = 0.10;
steadyWindowNames = [
    "initial inactive"
    "active"
    "return inactive"
    "alternate"
    "final inactive"];
steadyWindowIndexSets = {
    phaseIndices.initialInactiveSteady
    phaseIndices.activeSteady
    phaseIndices.returnInactiveSteady
    phaseIndices.alternateSteady
    phaseIndices.finalInactiveSteady};

for steadyWindowIndex = 1:numel(steadyWindowIndexSets)
    steadyWindowName = steadyWindowNames(steadyWindowIndex);
    steadyWindowRunName = sprintf( ...
        "%s %s steady window", ...
        runName, ...
        steadyWindowName);
    steadyWindowValues = yMeasured(steadyWindowIndexSets{steadyWindowIndex});
    [spikeCheckValues, edgeGuardSampleCount] = steady_window_values_for_spike_check(steadyWindowValues);
    outputRun = struct("y", spikeCheckValues);

    try
        core.validate_finite_vector( ...
            steadyWindowValues, ...
            "y", ...
            steadyWindowRunName);
    catch exception
        isPassed = false;
        failureDetail = sprintf( ...
            "%s steady window has nonfinite output (%s)", ...
            steadyWindowName, ...
            exception.message);
        return
    end

    try
        core.validate_output_sanity( ...
            outputRun, ...
            steadyWindowRunName, ...
            outputSpikeAcceptanceMargin);
    catch exception
        isPassed = false;
        failureDetail = sprintf( ...
            "%s steady spike (%s)", ...
            steadyWindowName, ...
            compact_spike_failure_detail(exception.message, edgeGuardSampleCount));
        return
    end
end

isPassed = true;
failureDetail = "";
end

function [spikeCheckValues, edgeGuardSampleCount] = steady_window_values_for_spike_check(steadyWindowValues)
spikeCheckValues = double(steadyWindowValues(:));
edgeGuardSampleCount = steady_window_spike_edge_guard_sample_count(numel(spikeCheckValues));

if edgeGuardSampleCount <= 0
    return
end

spikeCheckValues = spikeCheckValues((edgeGuardSampleCount + 1):(end - edgeGuardSampleCount));
end

function edgeGuardSampleCount = steady_window_spike_edge_guard_sample_count(steadyWindowSampleCount)
maximumEdgeGuardSampleCount = 3;
availableEdgeSampleCount = floor((double(steadyWindowSampleCount) - 1) / 2);
edgeGuardSampleCount = min(maximumEdgeGuardSampleCount, max(0, availableEdgeSampleCount));
end

function detail = compact_spike_failure_detail(messageText, edgeGuardSampleCount)
messageText = string(messageText);
sampleIndex = spike_failure_sample_index(messageText);

if ~isfinite(sampleIndex)
    detail = messageText;
    return
end

detail = sprintf("sample %.0f", sampleIndex + edgeGuardSampleCount);
end

function sampleIndex = spike_failure_sample_index(messageText)
sampleToken = regexp(string(messageText), "sample\s+(\d+)", "tokens", "once");

if isempty(sampleToken)
    sampleIndex = nan;
    return
end

sampleIndex = str2double(sampleToken{1});
end

function minimumStep = minimum_nonzero_step(values)
steps = abs(diff(values(:)));
steps = steps(steps > 0);
if isempty(steps)
    minimumStep = inf;
    return
end

minimumStep = min(steps);
end

function apply_cooldown_between_runs(cooldownSeconds, runIndex, runCount)
if runIndex >= runCount || cooldownSeconds <= 0
    return
end

pause(cooldownSeconds);
end
