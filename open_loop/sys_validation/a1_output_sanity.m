%% ========================================================================
%  OUTPUT SANITY
%  ========================================================================
clearvars -except settling_time bandwidth_hz; clc; close all;
addpath(fileparts(fileparts(mfilename("fullpath"))));

cfg = core.build_cfg();
protocol = core.build_firmware_protocol_contract(cfg.actuator);

sampleRateHz = double(cfg.mcu.sampleRateHz);
sampleTimeSeconds = 1 / sampleRateHz;
steadyWindowFraction = 0.30;

if exist("settling_time", "var") == 1
    settlingTimeSeconds = positive_scalar_or_default(double(settling_time), 1.0);
else
    settlingTimeSeconds = 1.0;
end

if exist("bandwidth_hz", "var") == 1
    tauSeconds = tau_from_bandwidth_or_settling(double(bandwidth_hz), settlingTimeSeconds);
else
    tauSeconds = tau_from_bandwidth_or_settling(nan, settlingTimeSeconds);
end

plateauDurationSeconds = max([1.0, 1.25 * settlingTimeSeconds, 25 * sampleTimeSeconds]);
plateauSampleCount = max(8, ceil(plateauDurationSeconds * sampleRateHz));
maximumCommandFraction = 0.90;
commandStepFraction = 0.10;
ascendingCommandFractions = (0:commandStepFraction:maximumCommandFraction).';
descendingCommandFractions = flipud(ascendingCommandFractions(1:end - 1));
commandFractions = [ascendingCommandFractions; descendingCommandFractions];
commandLevels = double(cfg.actuator.lowerLimit) + ...
    commandFractions * double(core.calculate_actuator_command_span(cfg.actuator));
[appliedCommand, commandLevels, plateauStarts, plateauEnds] = build_staircase_command( ...
    cfg.actuator, ...
    commandLevels, ...
    plateauSampleCount);

fprintf("\n===================================================\n");
fprintf("    OUTPUT SANITY STAIRCASE                         \n");
fprintf("===================================================\n");
fprintf("MCU endpoint              : %s:%d\n", core.describe_mcu_endpoint(cfg.mcu), cfg.mcu.port);
fprintf("Sample rate               : %.2f Hz\n", sampleRateHz);
fprintf("Command levels            : %s %s\n", format_number_path(commandLevels), cfg.actuator.units);
fprintf("Plateau duration          : %.2f s\n", plateauDurationSeconds);
fprintf("Steady window             : final %.0f%% of each plateau\n", 100 * steadyWindowFraction);
fprintf("Dynamics basis            : tau %.4g s, settling %.4g s\n", tauSeconds, settlingTimeSeconds);
fprintf("===================================================\n\n");

rawRun = core.acquire_raw_run(cfg, protocol, appliedCommand, "output sanity staircase");

tSeconds = core.elapsed_time_seconds(rawRun.t);
uMeasured = double(rawRun.u(:));
yMeasured = double(rawRun.y(:));

[steadyMedians, steadyRobustSigmas, steadyThreeSigmaCoverage, steadyStarts, steadyEnds] = steady_plateau_stats( ...
    yMeasured, ...
    plateauStarts, ...
    plateauEnds, ...
    steadyWindowFraction);
[uniqueCommands, outputByCommand, repeatedCommandSpread] = command_level_response( ...
    commandLevels, ...
    steadyMedians);
[gain, ~, responseRSquared] = line_fit(uniqueCommands, outputByCommand);

finiteOutput = finite_values(yMeasured);
responseSpan = finite_range(outputByCommand);
overallOutputSpan = finite_range(finiteOutput);
typicalSteadyRobustSigma = finite_median(steadyRobustSigmas);
worstSteadyRobustSigma = finite_max(steadyRobustSigmas);
worstSteadyNoiseBand = 3 * worstSteadyRobustSigma;
minimumSteadyThreeSigmaCoverage = finite_min(steadyThreeSigmaCoverage);
observedOutputStep = smallest_nonzero_observed_step(finiteOutput);
numericalFloor = output_numerical_floor(finiteOutput);
stuckFloor = max([2 * observedOutputStep, numericalFloor]);
responseFloor = max([9 * typicalSteadyRobustSigma, 5 * observedOutputStep, numericalFloor]);
monotonicTolerance = max([responseFloor, 0.05 * responseSpan]);

[largestDelta, largestDeltaIndex] = largest_adjacent_delta(yMeasured);
deltaLimit = calculate_delta_limit( ...
    responseSpan, ...
    observedOutputStep, ...
    numericalFloor, ...
    sampleTimeSeconds, ...
    tauSeconds);
deltaLimitPerSecond = deltaLimit / sampleTimeSeconds;

repeatedCommandRatio = core.calculate_safe_ratio(repeatedCommandSpread, responseSpan);
steadyNoiseBandRatio = core.calculate_safe_ratio(worstSteadyNoiseBand, responseSpan);
equivalentInputNoiseBand = core.calculate_safe_ratio(worstSteadyNoiseBand, abs(gain));
minimumLinearityRSquared = 0.70;
maximumRepeatedCommandRatio = 0.15;

outputSampleCount = numel(yMeasured);
finiteOutputCount = sum(isfinite(yMeasured));
outputFinite = all(isfinite(yMeasured));
signalNotStuck = isfinite(overallOutputSpan) && overallOutputSpan > stuckFloor;
deltaCheckPassed = isfinite(largestDelta) && largestDelta <= deltaLimit;
proportionalResponse = gain > 0 && ...
    responseRSquared >= minimumLinearityRSquared && ...
    responseSpan > responseFloor && ...
    all(diff(outputByCommand) >= -monotonicTolerance);
repeatedCommandsConsistent = isfinite(repeatedCommandRatio) && ...
    repeatedCommandRatio <= maximumRepeatedCommandRatio;
checksPassed = [
    outputFinite
    signalNotStuck
    deltaCheckPassed
    proportionalResponse
    repeatedCommandsConsistent];
allChecksPassed = all(checksPassed);

fprintf("\n===================================================\n");
fprintf("    OUTPUT SANITY SUMMARY                           \n");
fprintf("===================================================\n");
fprintf("Status                    : %s\n", pass_fail_marker(allChecksPassed));
fprintf("Results:\n");
print_result(pass_fail_marker(outputFinite), "finite output", ...
    sprintf("%.0f/%.0f samples are finite", finiteOutputCount, outputSampleCount));
print_result(pass_fail_marker(signalNotStuck), "signal not stuck", ...
    sprintf("output span %.4g %s; stuck floor %.4g %s", ...
    overallOutputSpan, cfg.output.units, stuckFloor, cfg.output.units));
print_result(pass_fail_marker(deltaCheckPassed), "rate-of-change delta plausible", ...
    sprintf("largest delta %.4g %s/sample at sample %.0f; limit %.4g %s/sample (%.4g %s/s)", ...
    largestDelta, cfg.output.units, largestDeltaIndex, deltaLimit, cfg.output.units, ...
    deltaLimitPerSecond, cfg.output.units));
print_result(pass_fail_marker(proportionalResponse), "output follows input stair", ...
    sprintf("response span %.4g %s; gain %.4g %s/%s; R^2 %.3f; response floor %.4g %s", ...
    responseSpan, cfg.output.units, gain, cfg.output.units, cfg.actuator.units, ...
    responseRSquared, responseFloor, cfg.output.units));
print_result("❗", "steady noise at constant input", ...
    sprintf("worst robust sigma %.4g %s; +/-3 sigma %.4g %s = %.2f%% response = %.4g %s input; min plateau coverage %.2f%% (Gaussian reference 99.7%%)", ...
    worstSteadyRobustSigma, cfg.output.units, worstSteadyNoiseBand, cfg.output.units, ...
    100 * steadyNoiseBandRatio, equivalentInputNoiseBand, cfg.actuator.units, ...
    100 * minimumSteadyThreeSigmaCoverage));
print_result(pass_fail_marker(repeatedCommandsConsistent), "same input gives similar output", ...
    sprintf("repeated-level drift %.4g %s = %.2f%% of response; limit %.2f%%", ...
    repeatedCommandSpread, cfg.output.units, 100 * repeatedCommandRatio, ...
    100 * maximumRepeatedCommandRatio));
fprintf("===================================================\n");

plot_output_sanity( ...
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

function value = positive_scalar_or_default(candidateValue, defaultValue)
if isscalar(candidateValue) && isfinite(candidateValue) && candidateValue > 0
    value = candidateValue;
    return
end

value = defaultValue;
end

function tauSeconds = tau_from_bandwidth_or_settling(bandwidthHz, settlingTimeSeconds)
if isscalar(bandwidthHz) && isfinite(bandwidthHz) && bandwidthHz > 0
    tauSeconds = 1 / (2 * pi * bandwidthHz);
    return
end

tauSeconds = max(settlingTimeSeconds / 4, eps);
end

function [commandVector, commandLevels, plateauStarts, plateauEnds] = build_staircase_command( ...
    actuatorCfg, commandLevels, plateauSampleCount)
commandLevels = double(core.cast_actuator_command_values(actuatorCfg, commandLevels(:)));
levelCount = numel(commandLevels);
commandVector = repelem(commandLevels, plateauSampleCount);
commandVector = core.cast_actuator_command_values(actuatorCfg, commandVector);
plateauStarts = ((0:(levelCount - 1)) * plateauSampleCount + 1).';
plateauEnds = ((1:levelCount) * plateauSampleCount).';
end

function [steadyMedians, steadyRobustSigmas, steadyThreeSigmaCoverage, steadyStarts, steadyEnds] = steady_plateau_stats( ...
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
    steadyValues = finite_values(yMeasured(steadyStarts(plateauIndex):steadyEnds(plateauIndex)));

    steadyMedians(plateauIndex) = finite_median(steadyValues);
    steadyRobustSigmas(plateauIndex) = robust_sigma(steadyValues);
    steadyThreeSigmaCoverage(plateauIndex) = three_sigma_coverage( ...
        steadyValues, ...
        steadyMedians(plateauIndex), ...
        steadyRobustSigmas(plateauIndex));
end
end

function [uniqueCommands, outputByCommand, repeatedCommandSpread] = command_level_response( ...
    commandLevels, steadyMedians)
uniqueCommands = unique(commandLevels(:), "sorted");
outputByCommand = nan(size(uniqueCommands));
sameCommandSpread = nan(size(uniqueCommands));

for commandIndex = 1:numel(uniqueCommands)
    matchingOutputs = finite_values(steadyMedians(commandLevels == uniqueCommands(commandIndex)));
    outputByCommand(commandIndex) = finite_median(matchingOutputs);
    sameCommandSpread(commandIndex) = finite_range(matchingOutputs);
end

repeatedCommandSpread = finite_max(sameCommandSpread);
end

function [gain, intercept, rSquared] = line_fit(commandValues, outputValues)
validMask = isfinite(commandValues) & isfinite(outputValues);
x = commandValues(validMask);
y = outputValues(validMask);

if numel(x) < 2 || finite_range(x) <= 0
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
values = finite_values(values);

if isempty(values)
    value = nan;
    return
end

value = min(values);
end

function value = finite_max(values)
values = finite_values(values);

if isempty(values)
    value = nan;
    return
end

value = max(values);
end

function value = finite_range(values)
value = finite_max(values) - finite_min(values);
end

function value = finite_median(values)
values = finite_values(values);

if isempty(values)
    value = nan;
    return
end

value = median(values);
end

function sigma = robust_sigma(values)
values = finite_values(values);

if isempty(values)
    sigma = nan;
    return
end

medianValue = median(values);
sigma = 1.4826 * median(abs(values - medianValue));
end

function coverageFraction = three_sigma_coverage(values, centerValue, sigma)
values = finite_values(values);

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
values = unique(sort(finite_values(values)));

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
values = finite_values(values);

if isempty(values)
    numericalFloor = eps;
    return
end

numericalFloor = max(eps, 1e-9 * max([1; abs(values)]));
end
