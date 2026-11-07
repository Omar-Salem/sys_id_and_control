% clc;
% clear;
% close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, cfg.outputs);

% Each ramp leg lasts this long: zero -> positive -> zero -> negative -> zero.
rampDurationSeconds = 10;
motorOffDurationSeconds = 2;

sampleRateHz = cfg.mcu.sampleRateHz;
limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
legSampleCount = round(rampDurationSeconds * sampleRateHz);
offSampleCount = round(motorOffDurationSeconds * sampleRateHz);
commandLevels = [0, limits(2), 0, limits(1), 0];
ramp = zeros(legSampleCount * (numel(commandLevels) - 1), 1);
for legIndex = 1:(numel(commandLevels) - 1)
    indices = (legIndex - 1) * legSampleCount + (1:legSampleCount);
    fraction = (1:legSampleCount)' / legSampleCount;
    ramp(indices) = commandLevels(legIndex) + ...
        fraction * (commandLevels(legIndex + 1) - commandLevels(legIndex));
end
appliedInput = signals.ActuatorInput.cast_actuator_input_values( ...
    cfg.actuators, [zeros(offSampleCount, 1); ramp; zeros(offSampleCount, 1)]);

fprintf("DC motor ramp: 0 -> %g -> 0 -> %g -> 0; %.1f s per leg.\n", ...
    limits(2), limits(1), rampDurationSeconds);
rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
    cfg, protocol, appliedInput, "DC motor bidirectional ramp");
timeSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
velocity = signals.RunData.primary_output(rawRun);

figure("Name", "DC Motor Ramp", "NumberTitle", "off");
yyaxis left;
plot(timeSeconds, velocity);
ylabel("Filtered velocity (" + config.SignalConfig.primary_output_units(cfg) + ")");
yyaxis right;
plot(timeSeconds, rawRun.u);
ylabel("Command (" + config.SignalConfig.primary_input_units(cfg) + ")");
xlabel("Time (seconds)");
grid on;
