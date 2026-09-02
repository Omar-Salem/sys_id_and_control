clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, ...
    cfg.outputs);

halfPeriodSeconds = 5.0;

triangleInput = build_triangle_input( ...
    cfg.actuators, ...
    cfg.mcu.sampleRateHz, ...
    halfPeriodSeconds);

rawRun = core.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    triangleInput, ...
    "dc motor triangle pwm");

plot_triangle_run(rawRun, cfg);

function triangleInput = build_triangle_input( ...
        actuatorCfg, sampleRateHz, halfPeriodSeconds)
edgeSampleCount = round(halfPeriodSeconds * sampleRateHz);
inputLimits = core.ActuatorInput.configured_input_limits(actuatorCfg);
minimumInput = inputLimits(1);
maximumInput = inputLimits(2);

if edgeSampleCount < 2
    error("DcMotorTriangle:InvalidDuration", ...
        "Triangle edge duration must contain at least two samples.");
end

risingInput = linspace(minimumInput, maximumInput, edgeSampleCount).';
fallingInput = linspace(maximumInput, minimumInput, edgeSampleCount).';
triangleInput = core.ActuatorInput.cast_actuator_input_values( ...
    actuatorCfg, ...
    [risingInput; fallingInput]);
end

function plot_triangle_run(rawRun, cfg)
tSeconds = core.RunData.elapsed_time_seconds(rawRun.t);

figure("Name", "DC Motor Triangle Signal", "NumberTitle", "off");

subplot(2, 1, 1);
plot(tSeconds, rawRun.u(:), "LineWidth", 1.2);
ylabel(sprintf("Command (%s)", core.SignalConfig.primary_input_units(cfg)));
grid on;

subplot(2, 1, 2);
plot(tSeconds, rawRun.y(:), "LineWidth", 1.2);
xlabel("Time (seconds)");
ylabel(sprintf("Velocity (%s)", core.SignalConfig.primary_output_units(cfg)));
grid on;
end
