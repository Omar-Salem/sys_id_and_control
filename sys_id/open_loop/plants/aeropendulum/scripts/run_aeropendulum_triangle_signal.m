clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

minimumPulseWidth = cfg.actuator.lowerLimit;
maximumPulseWidth = cfg.actuator.upperLimit;
halfPeriodSeconds = 5.0;

triangleInput = build_triangle_input( ...
    cfg.actuator, ...
    cfg.mcu.sampleRateHz, ...
    minimumPulseWidth, ...
    maximumPulseWidth, ...
    halfPeriodSeconds);

rawRun = core.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    triangleInput, ...
    "aeropendulum triangle esc pulse width");

plot_triangle_run(rawRun, cfg);

function triangleInput = build_triangle_input( ...
        actuatorCfg, sampleRateHz, minimumPulseWidth, maximumPulseWidth, ...
        halfPeriodSeconds)
edgeSampleCount = round(halfPeriodSeconds * sampleRateHz);

if edgeSampleCount < 2
    error("AeropendulumTriangle:InvalidDuration", ...
        "Triangle edge duration must contain at least two samples.");
end

risingInput = linspace( ...
    minimumPulseWidth, ...
    maximumPulseWidth, ...
    edgeSampleCount).';
fallingInput = linspace( ...
    maximumPulseWidth, ...
    minimumPulseWidth, ...
    edgeSampleCount).';
triangleInput = core.ActuatorInput.cast_actuator_input_values( ...
    actuatorCfg, ...
    [risingInput; fallingInput]);
end

function plot_triangle_run(rawRun, cfg)
tSeconds = core.RunData.elapsed_time_seconds(rawRun.t);

figure("Name", "Aeropendulum Triangle Signal", "NumberTitle", "off");

subplot(2, 1, 1);
plot(tSeconds, rawRun.u(:), "LineWidth", 1.2);
ylabel(sprintf("Command (%s)", cfg.actuator.units));
grid on;

subplot(2, 1, 2);
plot(tSeconds, rawRun.y(:), "LineWidth", 1.2);
xlabel("Time (seconds)");
ylabel(sprintf("Pitch angle (%s)", cfg.output.units));
grid on;
end
