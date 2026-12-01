clear; clc; close all;
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_position','config.json'));
ui = figure('Name','DC motor position control — radians from startup','NumberTitle','off');
axesHandle = axes('Parent',ui,'Position',[.12 .30 .82 .62]);
hold(axesHandle,'on'); grid(axesHandle,'on');
xlabel(axesHandle,'Time (s)'); ylabel(axesHandle,'Angle from startup (rad)');
measured = animatedline(axesHandle,'Color',[0 .447 .741]);
referenceLine = animatedline(axesHandle,'Color',[.85 .325 .098]);
legend(axesHandle,{'Filtered angle','Applied reference'},'Location','best');
setappdata(ui,'reference',0); setappdata(ui,'stop',false);
uicontrol(ui,'Style','text','Units','normalized','Position',[.12 .16 .44 .05], ...
    'String','Target below measured angle (rad; reverse only)');
target = uicontrol(ui,'Style','edit','Units','normalized','Position',[.57 .16 .18 .06], ...
    'String','0','Callback',@(source,~) set_reference(ui,source));
uicontrol(ui,'Style','pushbutton','Units','normalized','Position',[.76 .16 .18 .06], ...
    'String','Apply','Callback',@(~,~) set_reference(ui,target));
uicontrol(ui,'Style','pushbutton','Units','normalized','Position',[.76 .06 .18 .07], ...
    'String','Stop','Callback',@(~,~) setappdata(ui,'stop',true));
callbacks = struct('StopRequested',@() ~isvalid(ui) || getappdata(ui,'stop'), ...
    'ReadReference',@() getappdata(ui,'reference'), ...
    'Update',@(y,t,r,n) plot_samples(measured,referenceLine,y,t,r,n));
closedLoopRun = run_motor_reference(cfg,0,callbacks,uint32(hex2dec('434C5032')));
dataRoot = fullfile(root,'sys_id','plants','dc_motor_position','data');
if ~isfolder(dataRoot), mkdir(dataRoot); end
closedLoopSavedAt = datetime('now','TimeZone','UTC');
save(fullfile(dataRoot,'dc_motor_position_closed_loop.mat'),'cfg','closedLoopRun','closedLoopSavedAt');
fprintf('Position controller disabled: %s\n',closedLoopRun.StopReason);

function set_reference(ui,control)
value = str2double(control.String);
if ~isscalar(value) || ~isfinite(value)
    control.String = string(getappdata(ui,'reference'));
    return
end
setappdata(ui,'reference',value);
end

function count=plot_samples(measured,referenceLine,y,t,r,previous)
indices=previous+1:numel(y);
addpoints(measured,t(indices),y(indices));
addpoints(referenceLine,t(indices),r(indices));
count=numel(y);
drawnow limitrate;
end
