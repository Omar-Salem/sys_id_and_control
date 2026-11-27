clear; clc; close all;

% Electrical-only up/down sanity check; no thrust readings or map fitting.
scriptRoot=fileparts(mfilename('fullpath'));
plantRoot=fileparts(fileparts(scriptRoot));
cfg=config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
settings=cfg.manualThrustMap;
limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
levels=ThrustStandCalibrationAcquisition.command_levels( ...
    cfg.actuators,limits(1),limits(2),settings.commandIncrementUs);
validateattributes(settings.cycles,{'numeric'},{'scalar','integer','positive','finite'});
validateattributes(settings.settlingTimeSeconds,{'numeric'},{'scalar','positive','finite'});
cycle=[levels;flipud(levels(2:end-1))];
commands=[repmat(cycle,settings.cycles,1);levels(1)];
fprintf('Electrical sanity sweep: %d up/down cycles, %.0f to %.0f us, %.2f s per level.\n', ...
    settings.cycles,limits(1),limits(2),settings.settlingTimeSeconds);
fprintf('No thrust entry. Close the plot or press Ctrl+C to stop.\n');
capture_electrical_sweep(cfg,commands,limits,plantRoot);

function capture_electrical_sweep(cfg,commands,limits,plantRoot)
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
samplesPerLevel=ceil(cfg.manualThrustMap.settlingTimeSeconds*cfg.mcu.sampleRateHz);
input=repelem(commands,samplesPerLevel);
prime=min(numel(input),max([protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]));
next=prime+1;plotted=0;
figureHandle=figure('Name','Thrust stand electrical sanity sweep','NumberTitle','off', ...
    'CloseRequestFcn',@(source,~) setappdata(source,'Cancelled',true));
setappdata(figureHandle,'Cancelled',false);
emptyRun=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,numel(cfg.outputs)));
set(figureHandle,'UserData',struct('RawRun',emptyRun,'Completed',false));
cleanup=onCleanup(@() finish(figureHandle,cfg,commands,plantRoot));
layout=tiledlayout(figureHandle,3,1);
commandAxis=nexttile(layout);commandLine=animatedline(commandAxis);
ylabel(commandAxis,'ESC (us)');grid(commandAxis,'on');
voltageAxis=nexttile(layout);voltageLine=animatedline(voltageAxis);
ylabel(voltageAxis,'Bus voltage (V)');grid(voltageAxis,'on');
currentAxis=nexttile(layout);currentLine=animatedline(currentAxis);
ylabel(currentAxis,'Current (mA)');xlabel(currentAxis,'Time (s)');grid(currentAxis,'on');
linkaxes([commandAxis voltageAxis currentAxis],'x');
raw=acquisition.Firmware.read_interactive_hardware_run( ...
    cfg.mcu,protocol,input(1:prime),numel(input),protocol.preResponseCommandSampleCount, ...
    @command,@observe,@(~) limits(1),'thrust stand electrical sanity sweep',@(~,~) [],CloseOnStop=true);
completed=~raw.isPartial;
set(figureHandle,'UserData',struct('RawRun',raw,'Completed',completed));
if completed
    acquisition.RunValidator.validate_acquisition(raw,input,protocol,cfg.mcu.sampleRateHz,'electrical sweep');
end

    function value=command(~)
        value=input(next);
        next=next+1;
    end
    function stop=observe(run)
        set(figureHandle,'UserData',struct('RawRun',run,'Completed',false));
        stop=getappdata(figureHandle,'Cancelled');
        if stop || isempty(run.t), return; end
        samples=(plotted+1):numel(run.t);
        assert(all(isfinite(run.y(samples,:)),'all'), ...
            'ThrustSweep:InvalidTelemetry','INA226 measurements must be finite.');
        time=signals.RunData.elapsed_time_seconds(run.t);
        addpoints(commandLine,time(samples),run.u(samples));
        addpoints(voltageLine,time(samples),run.y(samples,1));
        addpoints(currentLine,time(samples),run.y(samples,2));
        plotted=numel(run.t);
    end
end

function finish(figureHandle,cfg,commands,plantRoot)
state=get(figureHandle,'UserData');
rawRun=state.RawRun;
completed=state.Completed;
recordedAtUTC=datetime('now','TimeZone','UTC');
electricalTelemetry=table();
if ~isempty(rawRun.t)
    electricalTelemetry=ThrustStandCalibrationAcquisition.electrical_telemetry(rawRun);
end
outputPath=fullfile(plantRoot,'electrical_sweep.mat');
save(outputPath,'cfg','commands','completed','recordedAtUTC','rawRun','electricalTelemetry');
writetable(electricalTelemetry,fullfile(plantRoot,'electrical_sweep.csv'));
if getappdata(figureHandle,'Cancelled')
    delete(figureHandle);
else
    set(figureHandle,'CloseRequestFcn','closereq');
end
fprintf('Electrical capture saved: %s (%d samples, completed: %d).\n', ...
    outputPath,height(electricalTelemetry),completed);
end
