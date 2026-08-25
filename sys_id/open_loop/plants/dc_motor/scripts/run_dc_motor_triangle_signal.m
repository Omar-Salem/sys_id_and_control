clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
openLoopRoot = fileparts(fileparts(plantRoot));
identificationRoot = fullfile(openLoopRoot, "identification");
validationRoot = fullfile(openLoopRoot, "validation");
classRoot = fullfile(plantRoot, "classes");
addpath(openLoopRoot);
addpath(identificationRoot);
addpath(validationRoot);
addpath(classRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

minimumPwm = -240;
maximumPwm = 240;
halfPeriodSeconds = 5.0;

triangleInput = build_triangle_input( ...
    cfg.actuator, ...
    cfg.mcu.sampleRateHz, ...
    minimumPwm, ...
    maximumPwm, ...
    halfPeriodSeconds);

rawRun = core.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    triangleInput, ...
    "dc motor triangle pwm");

plot_triangle_run(rawRun, cfg);

function triangleInput = build_triangle_input( ...
        actuatorCfg, sampleRateHz, minimumPwm, maximumPwm, halfPeriodSeconds)
edgeSampleCount = round(halfPeriodSeconds * sampleRateHz);

if edgeSampleCount < 2
    error("DcMotorTriangle:InvalidDuration", ...
        "Triangle edge duration must contain at least two samples.");
end

risingInput = linspace(minimumPwm, maximumPwm, edgeSampleCount).';
fallingInput = linspace(maximumPwm, minimumPwm, edgeSampleCount).';
triangleInput = core.ActuatorInput.cast_actuator_input_values( ...
    actuatorCfg, ...
    [risingInput; fallingInput]);
end

function plot_triangle_run(rawRun, cfg)
tSeconds = core.RunData.elapsed_time_seconds(rawRun.t);

figure("Name", "DC Motor Triangle Signal", "NumberTitle", "off");

subplot(2, 1, 1);
plot(tSeconds, rawRun.u(:), "LineWidth", 1.2);
ylabel(sprintf("Command (%s)", cfg.actuator.units));
grid on;

subplot(2, 1, 2);
plot(tSeconds, rawRun.y(:), "LineWidth", 1.2);
xlabel("Time (seconds)");
ylabel(sprintf("Velocity (%s)", cfg.output.units));
grid on;
end
