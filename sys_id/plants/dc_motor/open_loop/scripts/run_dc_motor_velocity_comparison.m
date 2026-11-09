clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);

% The same steps and slow bidirectional ramp are applied to every estimator.
repetitions = 1;
holdDurationSeconds = 3;
rampDurationSeconds = 10;
motorOffDurationSeconds = 2;
[appliedInput, sections] = comparison_commands(cfg, holdDurationSeconds, ...
    rampDurationSeconds, motorOffDurationSeconds);
methodNames = ["T method", "M method", "Hybrid"];
firmwareEnvironments = ["t_method", "m_method", "hybrid"];
runData = cell(numel(methodNames), repetitions);
dataRoot = fullfile(plantRoot, "data");
if ~isfolder(dataRoot), mkdir(dataRoot); end
evidencePath = fullfile(dataRoot, "velocity_comparison.mat");

fprintf("Normal DC motor firmware; filtered controller-facing velocity only.\n");
fprintf("Separate physical runs: differences also include motor and supply variation.\n");
fprintf("Each run: %.1f seconds. Keep the supply and mechanical load unchanged.\n", ...
    numel(appliedInput)/cfg.mcu.sampleRateHz);
for methodIndex = 1:numel(methodNames)
    fprintf("\nFrom firmware/plants/dc_motor/dc_motor_open_loop:\n./upload.sh usb %s\n", ...
        firmwareEnvironments(methodIndex));
    input('Press Enter after uploading and closing the serial monitor. ', 's');
    for repetition = 1:repetitions
        runName = sprintf("%s controller-facing comparison, run %d", ...
            methodNames(methodIndex), repetition);
        rawRun = acquisition.RunAcquisition.acquire_raw_run(cfg, protocol, appliedInput, runName);
        runData{methodIndex,repetition} = struct( ...
            'TimeSeconds', signals.RunData.elapsed_time_seconds(rawRun.t), ...
            'VelocityRadPerSec', signals.RunData.primary_output(rawRun), ...
            'Command', rawRun.u(:));
        save(evidencePath, 'runData', 'methodNames', 'cfg', 'appliedInput', 'sections');
    end
end
plot_velocity_comparison(runData, methodNames, cfg, sections);
fprintf("Saved filtered velocity and command captures: %s\n", evidencePath);

function [commands, sections] = comparison_commands(cfg, holdSeconds, rampSeconds, offSeconds)
fs = cfg.mcu.sampleRateHz;
limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
fractions = [0; .15; .30; .45; .30; .15; 0; -.15; -.30; -.45; -.30; -.15; .30; -.30; 0];
levels = max(fractions,0)*limits(2) + max(-fractions,0)*limits(1);
steps = repelem(levels, max(1,round(holdSeconds*fs)));
legSamples = max(1,round(rampSeconds*fs));
offSamples = max(1,round(offSeconds*fs));
rampLevels = [0 limits(2) 0 limits(1) 0];
ramp = zeros((numel(rampLevels)-1)*legSamples,1);
for leg = 1:(numel(rampLevels)-1)
    indices = (leg-1)*legSamples + (1:legSamples);
    ramp(indices) = rampLevels(leg) + ...
        (rampLevels(leg+1)-rampLevels(leg))*(1:legSamples)'/legSamples;
end
commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
    [steps; zeros(offSamples,1); ramp; zeros(offSamples,1)]);
sections = struct('Name', {"Staircase", "Ramp"}, ...
    'Indices', {1:numel(steps), (numel(steps)+1):numel(commands)});

end

function plot_velocity_comparison(runData, methodNames, cfg, sections)
figure('Name','Controller-facing velocity comparison','NumberTitle','off');
layout = tiledlayout(numel(sections),1,'TileSpacing','compact');
colors = lines(numel(methodNames));
lineStyles = ["-", "--"];
for section = sections
    ax = nexttile(layout);
    indices = section.Indices;
    yyaxis(ax,'left');
    hold(ax,'on');
    for method = 1:numel(methodNames)
        for repetition = 1:size(runData,2)
            run = runData{method,repetition};
            time = run.TimeSeconds(indices)-run.TimeSeconds(indices(1));
            plot(ax,time,run.VelocityRadPerSec(indices), ...
                'Color',colors(method,:),'LineStyle',lineStyles(repetition), ...
                'LineWidth',.8,'Marker','none', ...
                'DisplayName',sprintf('%s, run %d',methodNames(method),repetition));
        end
    end
    ylabel(ax,"Filtered velocity ("+config.SignalConfig.primary_output_units(cfg)+")");
    yyaxis(ax,'right');
    run = runData{1,1};
    time = run.TimeSeconds(indices)-run.TimeSeconds(indices(1));
    plot(ax,time,run.Command(indices),':','Color',[.5 .5 .5], ...
        'LineWidth',.7,'Marker','none','DisplayName','Command');
    ylim(ax,signals.ActuatorInput.configured_input_limits(cfg.actuators));
    ylabel(ax,"Command ("+config.SignalConfig.primary_input_units(cfg)+")");
    yyaxis(ax,'left');
    xlabel(ax,'Time within section (s)');
    title(ax,section.Name);
    legend(ax,'show','Location','best');
    grid(ax,'on');
end
title(layout,'T, M and hybrid: controller-facing velocity');
end
