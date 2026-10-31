% Guided manual ringdowns: motor-off commands only; no automatic model fitting.
setup_sys_id_paths;
scriptRoot=fileparts(mfilename('fullpath'));
plantRoot=fileparts(fileparts(scriptRoot));
cfg=config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
saved=load(fullfile(plantRoot,'data','aeropendulum_open_loop.mat'),'cfg','systemDynamics');
assert(isequaln(saved.cfg.outputs,cfg.outputs) && ...
    isequaln(saved.cfg.measurementFilter,cfg.measurementFilter) && ...
    saved.cfg.mcu.sampleRateHz==cfg.mcu.sampleRateHz, ...
    'Ringdown:MeasurementContract','Saved dynamics must use the current output, filter and sampling configuration.');
dynamics=saved.systemDynamics;
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
assert(isscalar(cfg.actuators),'Ringdown:ActuatorCount','One ESC is required.');
answer=inputdlg({'Release angles from hanging (degrees, separated by spaces):'}, ...
    'Manual motor-off ringdown',[1 70]);
if isempty(answer), return; end
targets=str2double(regexp(strtrim(answer{1}),'\s+','split'));
validateattributes(targets,{'numeric'},{'vector','nonempty','positive','finite'});
session=string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
fprintf('Guided manual ringdowns. All commands are motor-off; lift by hand only after the hanging baseline is ready.\n');
fprintf('Wait for RELEASE NOW, let go without pushing, then leave the pendulum untouched. STOP saves a partial capture.\n');
for trial=1:numel(targets)
    capture=AeropendulumRingdown(cfg,dynamics,targets(trial));
    plan=capture.Plan;
    role="training";
    if trial==numel(targets), role="held-out"; end
    path=fullfile(plantRoot,'data',"aeropendulum_guided_ringdown_"+session+"_"+trial+".mat");
    save(path,'cfg','dynamics','plan','trial','role');
    fprintf('Trial %d/%d: %.2f degrees from hanging (%s).\n',trial,numel(targets),targets(trial),role);
    rawRun=guided_capture(cfg,protocol,capture,@acquisition.Firmware.read_interactive_hardware_run);
    % Preserve the complete baseline/hold/cue/release record before quality checks.
    save(path,'rawRun','-append');
    if capture.Phase=="Complete"
        acquisition.RunValidator.validate_acquisition(rawRun,rawRun.requestedInput,protocol, ...
            cfg.mcu.sampleRateHz,'guided motor-off ringdown');
    end
    result=capture.analyze(rawRun);
    save(path,'result','-append');
    fprintf('Saved %s\nUsable: %d. %s\n',path,result.Usable,result.Reason);
    if ismember(capture.Phase,["Cancelled","Rejected"]), break; end
end

function raw=guided_capture(cfg,protocol,capture,readRun)
stopRequested=false;
previousPhase="";
lastRefresh=tic;
window=uifigure('Name','Guided motor-off ringdown','Position',[100 100 900 600], ...
    'CloseRequestFcn',@request_stop);
cleanup=onCleanup(@() delete(window));
layout=uigridlayout(window,[4 1]);
layout.RowHeight={65,35,'1x',45};
guidance=uilabel(layout,'Text','Leave hanging, hands off, while the baseline is measured.', ...
    'FontSize',22,'WordWrap','on');
status=uilabel(layout,'Text',sprintf('Motor-off only: %.0f us. Target %.2f degrees.', ...
    capture.Plan.MotorOff,capture.Plan.TargetDegrees));
plotAxes=uiaxes(layout);grid(plotAxes,'on');
xlabel(plotAxes,'Seconds');ylabel(plotAxes,'Filtered elevation from hanging (degrees)');
trace=plot(plotAxes,NaN,NaN);
yline(plotAxes,capture.Plan.TargetDegrees,'--','Target');
yline(plotAxes,capture.Plan.TargetDegrees+rad2deg(capture.Plan.BandRadians),':');
yline(plotAxes,capture.Plan.TargetDegrees-rad2deg(capture.Plan.BandRadians),':');
uibutton(layout,'Text','STOP AND SAVE','ButtonPushedFcn',@request_stop);
drawnow;
raw=readRun( ...
    cfg.mcu,protocol,capture.Plan.MotorOff,capture.Plan.MaximumSampleCount, ...
    max(protocol.initialCommandPrimeCount,ceil(capture.Plan.SampleRateHz/2)), ...
    @(~) capture.Plan.MotorOff,@observe,@(~) capture.Plan.MotorOff, ...
    'guided motor-off ringdown',@(~,~) [],CloseOnStop=true);

    function request_stop(~,~)
        stopRequested=true;
        guidance.Text='Finishing motor-off capture and saving...';
    end

    function stop=observe(run)
        if stopRequested
            capture.cancel();stop=true;return
        end
        stop=capture.observe(run);
        changed=capture.Phase~=previousPhase;
        if changed
            fprintf('%s: %s\n',capture.Phase,capture.Reason);
            previousPhase=capture.Phase;
            if capture.Phase=="Release", beep; end
        end
        if isempty(run.t) || (~changed && toc(lastRefresh)<.1), return; end
        lastRefresh=tic;
        guidance.Text=capture.Reason;
        if window.Theme.BaseColorStyle=="dark"
            guidance.FontColor=[1 1 1];
        else
            guidance.FontColor=[0 0 0];
        end
        if capture.Phase=="Position"
            difference=rad2deg(capture.AngleRadians)-capture.Plan.TargetDegrees;
            if difference < -rad2deg(capture.Plan.BandRadians)
                guidance.Text='Raise gently toward the target band.';
            elseif difference > rad2deg(capture.Plan.BandRadians)
                guidance.Text='Lower gently toward the target band.';
            else
                guidance.Text='Inside the band — hold still and wait for RELEASE NOW.';
            end
        elseif capture.Phase=="Release"
            guidance.FontColor=[0 .5 0];
        end
        elapsed=signals.RunData.elapsed_time_seconds(run.t);
        if isfinite(capture.BaselineRadians)
            trace.XData=elapsed;
            trace.YData=rad2deg(capture.BaselineRadians-unwrap(double(signals.RunData.primary_output(run))));
        end
        status.Text=sprintf('Motor-off %.0f us | Target %.2f +/- %.2f degrees | Actual %.2f degrees | Rate %.2f deg/s', ...
            capture.Plan.MotorOff,capture.Plan.TargetDegrees,rad2deg(capture.Plan.BandRadians), ...
            rad2deg(capture.AngleRadians),rad2deg(capture.RateRadiansPerSecond));
        if changed, drawnow; else, drawnow limitrate; end
    end
end
