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

durationSeconds = 5.0;

constantInput = build_constant_input( ...
    cfg.actuator, ...
    cfg.mcu.sampleRateHz, ...
    durationSeconds);

rawRun = core.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    constantInput, ...
    "upper limit pwm");

plot_constant_run(rawRun, cfg);

function constantInput = build_constant_input( ...
        actuatorCfg, sampleRateHz, durationSeconds)
sampleCount = round(durationSeconds * sampleRateHz);

if sampleCount < 1
    error("DcMotorConstant:InvalidDuration", ...
        "Constant signal duration must contain at least one sample.");
end

constantInput = core.ActuatorInput.cast_actuator_input_values( ...
    actuatorCfg, ...
    repmat(actuatorCfg.upperLimit, sampleCount, 1));
end

function plot_constant_run(rawRun, cfg)
tSeconds = core.RunData.elapsed_time_seconds(rawRun.t);

figure("Name", "Constant Signal", "NumberTitle", "off");

subplot(2, 1, 1);
plot(tSeconds, rawRun.u(:), "LineWidth", 1.2);
ylabel(sprintf("Command (%s)", cfg.actuator.units));
grid on;

subplot(2, 1, 2);
plot(tSeconds, rawRun.y(:), "LineWidth", 1.2);
xlabel("Time (seconds)");
ylabel(sprintf("Angular velocity (%s)", cfg.output.units));
grid on;
end
