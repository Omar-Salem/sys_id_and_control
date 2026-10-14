clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
configPath = fullfile(plantRoot, "config_encoder_diagnostics.json");

cfg = config.ProjectConfig.build_cfg(configPath);
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, ...
    cfg.outputs);

runDurationSeconds = 5;
diagnosticCommandPwm = -230;
sampleCount = round(runDurationSeconds * cfg.mcu.sampleRateHz) + 1;
appliedInput = repmat(diagnosticCommandPwm, sampleCount, 1);
appliedInput = signals.ActuatorInput.cast_actuator_input_values( ...
    cfg.actuators, appliedInput);

rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    appliedInput, ...
    "DC motor encoder diagnostics");

timeSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
output = rawRun.y;
tMethodVelocity = output(:, 1);
mMethodVelocity = output(:, 2);
hybridVelocity = output(:, 3);
encoderCountDelta = output(:, 4);
encoderPulsePeriodUs = output(:, 5);
encoderPulseAgeUs = output(:, 6);
tMethodWeight = output(:, 7);
mMethodWeight = output(:, 8);
tMethodValid = output(:, 9);

localDeviation = abs(hybridVelocity(2:(end - 1)) - ...
    0.5 .* (hybridVelocity(1:(end - 2)) + hybridVelocity(3:end)));
[largestLocalDeviation, candidateOffset] = max(localDeviation);
candidateSampleIndex = candidateOffset + 1;
candidateTimeSeconds = timeSeconds(candidateSampleIndex);

fprintf("\nLargest one-sample hybrid deviation: %.3f rad/s at sample %.0f (%.3f s)\n", ...
    largestLocalDeviation, candidateSampleIndex, candidateTimeSeconds);
fprintf("T / M / hybrid velocity: %.3f / %.3f / %.3f rad/s\n", ...
    tMethodVelocity(candidateSampleIndex), ...
    mMethodVelocity(candidateSampleIndex), ...
    hybridVelocity(candidateSampleIndex));
fprintf("Encoder count delta: %.0f count/sample\n", ...
    encoderCountDelta(candidateSampleIndex));
fprintf("Pulse period / age: %.0f / %.0f us; T valid: %.0f\n", ...
    encoderPulsePeriodUs(candidateSampleIndex), ...
    encoderPulseAgeUs(candidateSampleIndex), ...
    tMethodValid(candidateSampleIndex));
fprintf("Hybrid weights, T / M: %.6f / %.6f\n", ...
    tMethodWeight(candidateSampleIndex), ...
    mMethodWeight(candidateSampleIndex));
fprintf("Pulse age -1 means no encoder edge has been observed yet.\n");

figure("Name", "DC Motor Encoder Diagnostics", "NumberTitle", "off");
layout = tiledlayout(4, 1, "TileSpacing", "compact");

velocityAxes = nexttile(layout);
plot(velocityAxes, timeSeconds, tMethodVelocity, "LineWidth", 1.0);
hold(velocityAxes, "on");
plot(velocityAxes, timeSeconds, mMethodVelocity, "LineWidth", 1.0);
plot(velocityAxes, timeSeconds, hybridVelocity, "LineWidth", 1.2);
yline(velocityAxes, 0, ":");
ylabel(velocityAxes, "Velocity (rad/s)");
legend(velocityAxes, "T method", "M method", "Hybrid", ...
    "Location", "best");
title(velocityAxes, "Estimator Outputs");
grid(velocityAxes, "on");

countAxes = nexttile(layout);
stairs(countAxes, timeSeconds, encoderCountDelta, "LineWidth", 1.0);
ylabel(countAxes, "Count delta / sample");
title(countAxes, "Encoder Count Change");
grid(countAxes, "on");

pulseAxes = nexttile(layout);
plot(pulseAxes, timeSeconds, encoderPulsePeriodUs, "LineWidth", 1.0);
hold(pulseAxes, "on");
plot(pulseAxes, timeSeconds, encoderPulseAgeUs, "LineWidth", 1.0);
ylabel(pulseAxes, "Time (us)");
legend(pulseAxes, "Last pulse period", "Age of last pulse", ...
    "Location", "best");
title(pulseAxes, "Pulse Timing");
grid(pulseAxes, "on");

weightAxes = nexttile(layout);
plot(weightAxes, timeSeconds, tMethodWeight, "LineWidth", 1.0);
hold(weightAxes, "on");
plot(weightAxes, timeSeconds, mMethodWeight, "LineWidth", 1.0);
stairs(weightAxes, timeSeconds, tMethodValid, "LineWidth", 1.0);
ylabel(weightAxes, "Weight / validity");
xlabel(weightAxes, "Time (seconds)");
legend(weightAxes, "T weight", "M weight", "T valid", ...
    "Location", "best");
title(weightAxes, "Hybrid Blend State");
grid(weightAxes, "on");

axesList = [velocityAxes, countAxes, pulseAxes, weightAxes];
for axesIndex = 1:numel(axesList)
    xline(axesList(axesIndex), candidateTimeSeconds, ":", ...
        "largest local deviation", "HandleVisibility", "off");
end
