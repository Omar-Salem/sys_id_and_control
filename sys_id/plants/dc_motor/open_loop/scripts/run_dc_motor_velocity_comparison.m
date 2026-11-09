clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
rampDurationSeconds = 5;
motorOffDurationSeconds = 1;
outputThresholdRadPerSec = .1;
[appliedInput, startupWindows] = comparison_commands(cfg, rampDurationSeconds, motorOffDurationSeconds);
methodNames = ["T method", "M method", "Hybrid"];
firmwareEnvironments = ["t_method", "m_method", "hybrid"];
runData = cell(numel(methodNames),1);
dataRoot = fullfile(plantRoot,"data");
if ~isfolder(dataRoot), mkdir(dataRoot); end
evidencePath = fullfile(dataRoot,"velocity_comparison.mat");

for method = 1:numel(methodNames)
    fprintf("\nFrom firmware/plants/dc_motor/dc_motor_open_loop:\n./upload.sh usb %s\n", ...
        firmwareEnvironments(method));
    input('Press Enter after uploading and closing the serial monitor. ', 's');
    rawRun = acquisition.RunAcquisition.acquire_raw_run(cfg,protocol,appliedInput,methodNames(method));
    runData{method} = struct('TimeSeconds',signals.RunData.elapsed_time_seconds(rawRun.t), ...
        'VelocityRadPerSec',signals.RunData.primary_output(rawRun),'Command',rawRun.u(:));
    save(evidencePath,'runData','methodNames','cfg','appliedInput','startupWindows','outputThresholdRadPerSec');
end
detectionReport = output_detection_report(runData,methodNames,startupWindows,outputThresholdRadPerSec);
fprintf("\nTime from first nonzero command to |filtered velocity| > %.3g rad/s (not physical motion detection):\n",outputThresholdRadPerSec);
disp(detectionReport);
save(evidencePath,'detectionReport','-append');
plot_velocity_comparison(runData,methodNames,cfg);

function [commands, startupWindows] = comparison_commands(cfg, rampSeconds, offSeconds)
fs = cfg.mcu.sampleRateHz;
limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
legSamples = max(1,round(rampSeconds*fs));
offSamples = max(1,round(offSeconds*fs));
levels = [0 limits(2) 0 limits(1) 0];
ramp = zeros((numel(levels)-1)*legSamples,1);
for leg = 1:(numel(levels)-1)
    indices = (leg-1)*legSamples+(1:legSamples);
    ramp(indices) = levels(leg)+(levels(leg+1)-levels(leg))*(1:legSamples)'/legSamples;
end
commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
    [zeros(offSamples,1);ramp;zeros(offSamples,1)]);
startupWindows = offSamples+[1 legSamples;2*legSamples+1 3*legSamples];
end

function report = output_detection_report(runData, methodNames, windows, threshold)
rows = cell(numel(methodNames)*size(windows,1),1);
commandSigns = [1 -1];
for method = 1:numel(methodNames)
    run = runData{method};
    for window = 1:size(windows,1)
        indices = (windows(window,1):windows(window,2))';
        first = find(run.Command(indices)~=0,1);
        first = indices(first);
        indices = (first:windows(window,2))';
        detected = find(abs(run.VelocityRadPerSec(indices))>threshold,1);
        delay = nan;
        status = "No detected output";
        if abs(run.VelocityRadPerSec(first-1))>threshold
            status = "Already above threshold at command onset";
        elseif ~isempty(detected)
            delay = run.TimeSeconds(indices(detected))-run.TimeSeconds(first);
            status = "Detected";
        end
        rows{(method-1)*size(windows,1)+window} = table(methodNames(method),commandSigns(window),delay,status, ...
            VariableNames=["Method","CommandSign","OutputDetectionDelaySeconds","Status"]);
    end
end
report = vertcat(rows{:});
end

function plot_velocity_comparison(runData, methodNames, cfg)
figure('Name','Ramp velocity comparison','NumberTitle','off');
layout = tiledlayout(2,1,'TileSpacing','compact');
groups = {[1 3],2};
titles = ["T method and hybrid","M method"];
colors = lines(numel(methodNames));
axesHandles = gobjects(2,1);
for panel = 1:numel(groups)
    ax = nexttile(layout); axesHandles(panel) = ax;
    yyaxis(ax,'left'); hold(ax,'on');
    for method = groups{panel}
        run = runData{method};
        plot(ax,run.TimeSeconds,run.VelocityRadPerSec,'Color',colors(method,:), ...
            'LineWidth',.8,'Marker','none','DisplayName',methodNames(method));
    end
    ylabel(ax,"Filtered velocity ("+config.SignalConfig.primary_output_units(cfg)+")");
    yyaxis(ax,'right');
    run = runData{groups{panel}(1)};
    plot(ax,run.TimeSeconds,run.Command,':','Color',[.5 .5 .5],'DisplayName','Command');
    ylim(ax,signals.ActuatorInput.configured_input_limits(cfg.actuators));
    ylabel(ax,"Command ("+config.SignalConfig.primary_input_units(cfg)+")");
    yyaxis(ax,'left'); title(ax,titles(panel)); legend(ax,'show','Location','best'); grid(ax,'on');
end
linkaxes(axesHandles,'x');
xlabel(layout,'Time (s)');
end
