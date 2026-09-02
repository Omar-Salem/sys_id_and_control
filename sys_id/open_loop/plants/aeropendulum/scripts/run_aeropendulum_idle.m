clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
openLoopRoot = fileparts(fileparts(plantRoot));
classRoot = fullfile(plantRoot, "classes");
addpath(openLoopRoot);
addpath(classRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = AeropendulumOpenLoopIO.build_protocol(cfg);

durationSeconds = 1.0;

lowerLimitInput = build_lower_limit_input( ...
    cfg.actuators, ...
    cfg.mcu.sampleRateHz, ...
    durationSeconds);

rawRun = core.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    lowerLimitInput, ...
    "aeropendulum lower limit esc pulse width");
rawRun = AeropendulumOpenLoopIO.attach_named_pitch_outputs(rawRun);

print_output_summary(rawRun, cfg);
plot_lower_limit_run(rawRun, cfg);

function lowerLimitInput = build_lower_limit_input( ...
        actuatorCfg, sampleRateHz, durationSeconds)
sampleCount = round(durationSeconds * sampleRateHz);

if sampleCount < 1
    error("AeropendulumLowerLimit:InvalidDuration", ...
        "Lower-limit signal duration must contain at least one sample.");
end

lowerLimitInput = core.ActuatorInput.cast_actuator_input_values( ...
    actuatorCfg, ...
    repmat(actuatorCfg.lowerLimit, sampleCount, 1));
end

function print_output_summary(rawRun, cfg)
output = rawRun.rawPitchRad(:);
filteredOutput = rawRun.filteredPitchRad(:);
finiteOutput = output(isfinite(output));
finiteFilteredOutput = filteredOutput(isfinite(filteredOutput));

fprintf("\n===================================================\n");
fprintf("    AEROPENDULUM LOWER-LIMIT OUTPUT                \n");
fprintf("===================================================\n");
fprintf("Command                   : %.0f %s\n", ...
    core.SignalConfig.primary_input_lower_limit(cfg), ...
    core.SignalConfig.primary_input_units(cfg));
fprintf("Sample count              : %.0f\n", numel(output));
fprintf("Finite output samples     : %.0f/%.0f\n", ...
    numel(finiteOutput), ...
    numel(output));

if isempty(finiteOutput)
    fprintf("Output summary            : no finite samples\n");
else
    fprintf("Output min/median/max     : %.6g / %.6g / %.6g %s\n", ...
        min(finiteOutput), ...
        median(finiteOutput), ...
        max(finiteOutput), ...
        core.SignalConfig.primary_output_units(cfg));
end

if ~isempty(finiteFilteredOutput)
    fprintf("Filtered min/median/max   : %.6g / %.6g / %.6g %s\n", ...
        min(finiteFilteredOutput), ...
        median(finiteFilteredOutput), ...
        max(finiteFilteredOutput), ...
        core.SignalConfig.primary_output_units(cfg));
end

fprintf("===================================================\n");
end

function plot_lower_limit_run(rawRun, cfg)
tSeconds = core.RunData.elapsed_time_seconds(rawRun.t);

figure("Name", "Aeropendulum Lower-Limit Signal", "NumberTitle", "off");

subplot(2, 1, 1);
plot(tSeconds, rawRun.u(:), "LineWidth", 1.2);
ylabel(sprintf("Command (%s)", core.SignalConfig.primary_input_units(cfg)));
grid on;

subplot(2, 1, 2);
plot(tSeconds, rawRun.rawPitchRad, "LineWidth", 1.2);
hold on;
plot(tSeconds, rawRun.filteredPitchRad, "LineWidth", 1.0);
xlabel("Time (seconds)");
ylabel(sprintf("Pitch angle (%s)", core.SignalConfig.primary_output_units(cfg)));
legend(["raw", "filtered"], "Location", "best");
grid on;
end
