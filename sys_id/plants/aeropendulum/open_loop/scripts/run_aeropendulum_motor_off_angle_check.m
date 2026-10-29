% Live manual angle check. Every transmitted command is motor-off.
scriptRoot = fileparts(mfilename('fullpath'));
plantRoot = fileparts(fileparts(scriptRoot));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
fprintf('Motor-off manual check: hold hanging still for 2 seconds, then rotate slowly, release gently, and leave at rest.\n');
fprintf('Close the window or press STOP AND SAVE to finish; maximum duration is 120 seconds.\n');
[rawRun,baselineRadians] = motor_off_check(cfg);
dataDirectory = fullfile(plantRoot,'data');
if ~isfolder(dataDirectory), mkdir(dataDirectory); end
outputPath = fullfile(dataDirectory,"aeropendulum_motor_off_check_"+ ...
    string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
save(outputPath,'cfg','rawRun','baselineRadians');
fprintf('Saved motor-off check: %s\n',outputPath);

function [rawRun,baseline] = motor_off_check(cfg)
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
assert(isscalar(cfg.actuators),'MotorOffCheck:ActuatorCount','One ESC is required.');
motorOff = double(signals.ActuatorInput.lower_limit(cfg.actuators));
fs = double(cfg.mcu.sampleRateHz);
stopRequested = false;
baseline = NaN;
lastRefresh = tic;
window = uifigure('Name','Aeropendulum motor-off angle check','Position',[100 100 950 700], ...
    'CloseRequestFcn',@request_stop);
cleanup = onCleanup(@() delete(window));
layout = uigridlayout(window,[5 1]);
layout.RowHeight = {45,35,'1x','1x',40};
uilabel(layout,'Text','Hold hanging still for 2 s. Then move slowly, release gently, and observe return/drift.');
status = uilabel(layout,'Text',sprintf('Connecting; motor-off only: %.0f us.',motorOff));
absoluteAxes = uiaxes(layout); grid(absoluteAxes,'on');
ylabel(absoluteAxes,'Absolute pitch (deg)');xlabel(absoluteAxes,'Seconds');
absoluteTraces = plot(absoluteAxes,NaN,NaN,NaN,NaN,':');
legend(absoluteAxes,'Operational filtered pitch','Sensor pitch before measurement filter (diagnostic)');
relativeAxes = uiaxes(layout); grid(relativeAxes,'on');
ylabel(relativeAxes,'Filtered angle from initial hanging (deg)');xlabel(relativeAxes,'Seconds');
relativeTrace = plot(relativeAxes,NaN,NaN);
uibutton(layout,'Text','STOP AND SAVE','ButtonPushedFcn',@request_stop);
drawnow;
rawRun = acquisition.Firmware.read_interactive_hardware_run( ...
    cfg.mcu,protocol,motorOff,round(120*fs), ...
    max(protocol.initialCommandPrimeCount,ceil(.5*fs)), ...
    @(~) motorOff,@refresh_and_stop,@(~) repmat(motorOff,round(.5*fs),1), ...
    'aeropendulum motor-off manual angle check');

    function request_stop(~,~)
        stopRequested = true;
        status.Text = 'Finishing motor-off capture and saving...';
    end

    function stop = refresh_and_stop(run)
        stop = stopRequested;
        if isempty(run.t) || toc(lastRefresh)<.1 || stopRequested, return; end
        lastRefresh = tic;
        elapsed = signals.RunData.elapsed_time_seconds(run.t);
        filtered = double(signals.RunData.primary_output(run));
        if any(~isfinite(filtered)) || any(double(run.u(:))~=motorOff)
            status.Text = 'Invalid measurement or unexpected command echo; stopping and saving.';
            stopRequested = true;
            stop = true;
            return
        end
        if isnan(baseline) && elapsed(end)>=2
            baseline = median(filtered(elapsed<=2));
        end
        absoluteTraces(1).XData = elapsed;
        absoluteTraces(1).YData = rad2deg(filtered);
        if size(run.y,2)>=2
            absoluteTraces(2).XData = elapsed;
            absoluteTraces(2).YData = rad2deg(double(run.y(:,2)));
        end
        if isfinite(baseline)
            excursion = atan2(sin(filtered-baseline),cos(filtered-baseline));
            relativeTrace.XData = elapsed;
            relativeTrace.YData = rad2deg(excursion);
            status.Text = sprintf('Motor-off %.0f us | %.1f s | Pitch %.2f ° (%.4f rad) | From initial hanging %+.2f ° (%+.4f rad)', ...
                motorOff,elapsed(end),rad2deg(filtered(end)),filtered(end),rad2deg(excursion(end)),excursion(end));
        else
            status.Text = sprintf('Motor-off %.0f us | Hold hanging still: %.1f / 2.0 s',motorOff,elapsed(end));
        end
        stop = stopRequested || elapsed(end)>=119;
    end
end
