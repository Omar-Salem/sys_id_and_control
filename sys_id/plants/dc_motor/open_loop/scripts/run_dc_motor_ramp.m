clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
configPath = fullfile(plantRoot, "config.json");

cfg = config.ProjectConfig.build_cfg(configPath);
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, ...
    cfg.outputs);

rampDurationSeconds = 5;
sampleCount = round(rampDurationSeconds * cfg.mcu.sampleRateHz) + 1;
inputLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
rampSignal = linspace(inputLimits(1), inputLimits(2), sampleCount).';
rampSignal = signals.ActuatorInput.cast_actuator_input_values( ...
    cfg.actuators, rampSignal);

rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    rampSignal, ...
    "DC motor minimum-to-maximum ramp");

timeSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
measuredOutput = signals.RunData.primary_output(rawRun);

figure("Name", "DC Motor Minimum-to-Maximum Ramp", "NumberTitle", "off");
yyaxis left
plot(timeSeconds, rawRun.u, "LineWidth", 1.2);
ylabel(sprintf("Input (%s)", config.SignalConfig.primary_input_units(cfg)));
yyaxis right
plot(timeSeconds, measuredOutput, "LineWidth", 1.2);
ylabel(sprintf("Output (%s)", config.SignalConfig.primary_output_units(cfg)));
xlabel("Time (seconds)");
title("DC Motor Minimum-to-Maximum Input Ramp");
grid on;
