% Command positive elevation from hanging: 0° = hanging, 90° = horizontal.
% Requires deployed closed-loop firmware implementing the CLA2 schema below.
scriptRoot = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(fileparts(fileparts(scriptRoot))));
addpath(repoRoot);
setup_sys_id_paths;
cfg = config.ProjectConfig.build_cfg(fullfile( ...
    repoRoot, "sys_id", "plants", "aeropendulum", "config.json"));

initialReferenceRadians = 0;
referenceLimitsRadians = [0 deg2rad(cfg.controller.maximumAngleDegrees)];
validateattributes(referenceLimitsRadians, {'double'}, {'finite', 'increasing'});
assert(referenceLimitsRadians(2) <= pi/2, "AngleReference:InvalidRange", ...
    "Reference range must stay within 0–90° (0–%.4f rad).", pi/2);
assert(isfile(fullfile(cfg.closedLoopMCUProject.path, "platformio.ini")), ...
    "AngleReference:MissingFirmwareProject", ...
    "Aeropendulum closed-loop firmware project is missing at %s. Generate and deploy the controller and a CLA2-compatible runtime first.", ...
    cfg.closedLoopMCUProject.path);

fprintf("Reference range: 0–%.1f° (0–%.4f rad).\n", ...
    rad2deg(referenceLimitsRadians(2)), referenceLimitsRadians(2));
closedLoopRun = run_session( ...
    cfg, referenceLimitsRadians, initialReferenceRadians, repoRoot);
angleRadians=closedLoopRun.FilteredAngleRadians;
referenceRadians=closedLoopRun.ReferenceRadians;
timeSeconds=closedLoopRun.TimeSeconds;
fprintf("Received %d filtered angle samples.\n", numel(angleRadians));
if ~isempty(angleRadians)
    fprintf("Final angle: %.2f° (%.4f rad).\n", rad2deg(angleRadians(end)), angleRadians(end));
end

function run = run_session(cfg, limits, initial, repoRoot)
client = tcpclient(char(cfg.mcu.host), cfg.mcu.port, ...
    Timeout=cfg.mcu.timeoutSeconds,ByteOrder="little-endian");
% Timestamp, applied command, filtered angle, averaged bus voltage and current.
receivedSampleCount=0;
telemetry=zeros(4096,5);
references=zeros(4096,1);
stopReason="User stopped";
connectionCleanup=onCleanup(@() finish_session(client));
write(client, build_request(initial), "uint8");
validate_header(read_exactly(client, 20, cfg.mcu.timeoutSeconds));
[controlFigure, telemetryAxes, angleLine, referenceLine] = make_reference_ui(limits, initial);
lastReference=initial;
lastReceive=tic;
lastSend=tic;
sampleBytes=18;
try
    while isgraphics(controlFigure) && ~getappdata(controlFigure,"stopRequested")
        drawnow;
        if ~isgraphics(controlFigure), break; end
        requestedReference=getappdata(controlFigure,"referenceRadians");
        if abs(requestedReference-lastReference)>=deg2rad(0.1) || toc(lastSend)>=0.5
            write(client,typecast(single(requestedReference),"uint8"),"uint8");
            lastSend=tic;
            lastReference=requestedReference;
        end
        count=floor(client.NumBytesAvailable/sampleBytes);
        if count==0
            assert(toc(lastReceive)<=cfg.mcu.timeoutSeconds, ...
                "AngleReference:TelemetryTimeout","Sampled telemetry timed out.");
            pause(0.002);
            continue
        end
        bytes=reshape(uint8(read(client,sampleBytes*count,"uint8")),sampleBytes,count);
        indices=receivedSampleCount+(1:count);
        if indices(end)>size(telemetry,1)
            telemetry(2*indices(end),5)=0;
            references(2*indices(end),1)=0;
        end
        telemetry(indices,1)=double(typecast(reshape(bytes(1:4,:),[],1),'uint32'));
        telemetry(indices,2)=double(typecast(reshape(bytes(5:6,:),[],1),'uint16'));
        outputs=reshape(double(typecast(reshape(bytes(7:18,:),[],1),'single')),3,[]).';
        assert(all(isfinite(outputs),'all'),"AngleReference:InvalidTelemetry", ...
            "Firmware returned a nonfinite angle, bus voltage or current.");
        telemetry(indices,3:5)=outputs;
        references(indices)=lastReference;
        receivedSampleCount=indices(end);
        times=telemetry_time_seconds(telemetry(1:receivedSampleCount,1));
        addpoints(angleLine,times(indices),rad2deg(outputs(:,1)));
        addpoints(referenceLine,times(indices),repmat(rad2deg(lastReference),count,1));
        if times(end)>30, xlim(telemetryAxes,[times(end)-30 times(end)]); end
        title(telemetryAxes,sprintf("Angle %.2f° | Bus %.2f V | Current %.1f mA", ...
            rad2deg(outputs(end,1)),outputs(end,2),outputs(end,3)));
        lastReceive=tic;
        drawnow limitrate;
    end
catch failure
    stopReason=string(failure.identifier)+": "+string(failure.message);
    rethrow(failure); % Cleanup saves the partial real capture and disconnects.
end
assert(receivedSampleCount>0,'AngleReference:MissingCapture','No hardware telemetry was received.');
run=recorded_run();

    function run = recorded_run()
        values=telemetry(1:receivedSampleCount,:);
        run=struct('TimestampUs',uint32(values(:,1)), ...
            'TimeSeconds',telemetry_time_seconds(values(:,1)), ...
            'EscPulseWidthUs',values(:,2),'FilteredAngleRadians',values(:,3), ...
            'BusVoltageVolts',values(:,4),'CurrentMilliamps',values(:,5), ...
            'ReferenceRadians',references(1:receivedSampleCount),'StopReason',stopReason);
    end
    function finish_session(connection)
        delete(connection); % Stop the actuator before persisting the capture.
        closedLoopRun=recorded_run();
        dataRoot=fullfile(repoRoot,'sys_id','plants','aeropendulum','data');
        if ~isfolder(dataRoot), mkdir(dataRoot); end
        path=fullfile(dataRoot,'aeropendulum_closed_loop.mat');
        recordedAtUTC=datetime('now','TimeZone','UTC');
        save(path,'cfg','closedLoopRun','recordedAtUTC');
        fprintf('Saved sampled angle and electrical telemetry: %s\n',path);
    end
end

function seconds = telemetry_time_seconds(timestampUs)
if isempty(timestampUs), seconds=zeros(0,1); return; end
seconds=[0;cumsum(mod(diff(timestampUs),2^32))*1e-6];
end

function bytes = build_request(referenceRadians)
% Same framing as the shared motor reference client; CLA2 distinguishes angle/radian data.
% uint32 magic, uint16 version/config bytes, uint32 count/endian/schema,
% single initial reference. Runtime updates are single radians, little endian.
[~, ~, endian] = computer;
assert(endian == 'L', "AngleReference:UnsupportedEndian", ...
    "The closed-loop protocol requires a little-endian host.");
bytes = [typecast(uint32(hex2dec("434C5131")), "uint8"), ...
    typecast(uint16([1 4]), "uint8"), ...
    typecast(uint32([0 hex2dec("01020304") hex2dec("434C4132")]), "uint8"), ...
    typecast(single(referenceRadians), "uint8")];
end

function validate_header(bytes)
magic = typecast(bytes(1:4), "uint32");
version = typecast(bytes(5:6), "uint16");
sampleBytesOrStatus = typecast(bytes(7:8), "uint16");
if magic == uint32(hex2dec("434C4531"))
    error("AngleReference:ControllerRejectedRun", ...
        "Closed-loop firmware rejected the run. Status code: %d.", sampleBytesOrStatus);
end
assert(magic == uint32(hex2dec("434C5231")) && version == 1 && ...
    sampleBytesOrStatus == 18 && ...
    typecast(bytes(13:16), "uint32") == uint32(hex2dec("01020304")) && ...
    typecast(bytes(17:20), "uint32") == uint32(hex2dec("434C4132")), ...
    "AngleReference:InvalidResponseSchema", ...
    "Expected CLA2: timestamp, applied ESC command, filtered elevation, bus voltage and current.");
end

function bytes = read_exactly(client, count, timeoutSeconds)
bytes = zeros(1, count, "uint8");
received = 0;
started = tic;
while received < count
    available = min(client.NumBytesAvailable, count-received);
    if available > 0
        bytes(received+(1:available)) = uint8(read(client, available, "uint8"));
        received = received+available;
    else
        assert(toc(started) <= timeoutSeconds, "AngleReference:HeaderTimeout", ...
            "Timed out waiting for the closed-loop response header.");
        pause(0.005);
    end
end
end

function [window, telemetryAxes, angleLine, referenceLine] = make_reference_ui(limits, initial)
window = figure(Name="Aeropendulum angle reference", NumberTitle="off", ...
    MenuBar="none", ToolBar="none", Position=[200 200 800 520]);
setappdata(window, "stopRequested", false);
setappdata(window, "referenceRadians", initial);
label = uicontrol(window, Style="text", Units="normalized", ...
    Position=[0.08 0.90 0.65 0.05], HorizontalAlignment="left", ...
    String=sprintf("Reference: %.2f° (%.4f rad)", rad2deg(initial), initial));
slider = uicontrol(window, Style="slider", Units="normalized", ...
    Position=[0.08 0.83 0.65 0.05], Min=rad2deg(limits(1)), ...
    Max=rad2deg(limits(2)), Value=rad2deg(initial), ...
    Callback=@(source, ~) update_reference(window, label, source.Value));
listener = addlistener(slider, "ContinuousValueChange", ...
    @(source, ~) update_reference(window, label, source.Value));
setappdata(window, "sliderListener", listener);
uicontrol(window, Style="pushbutton", String="Stop", Units="normalized", ...
    Position=[0.78 0.84 0.15 0.07], ...
    Callback=@(~, ~) setappdata(window, "stopRequested", true));
telemetryAxes = axes(Parent=window, Position=[0.1 0.12 0.85 0.63]);
hold(telemetryAxes, "on");
grid(telemetryAxes, "on");
xlabel(telemetryAxes, "Time (s)");
ylabel(telemetryAxes, "Elevation from hanging (°)");
xlim(telemetryAxes, [0 30]);
ylim(telemetryAxes, rad2deg(limits)+[-5 5]);
angleLine = animatedline(telemetryAxes, Color=[0 0.447 0.741], LineWidth=1.2);
referenceLine = animatedline(telemetryAxes, Color=[0.85 0.325 0.098], LineStyle="--");
legend(telemetryAxes, [angleLine referenceLine], {"Filtered angle", "Sent reference"});
end

function update_reference(window, label, degrees)
radians = deg2rad(degrees);
setappdata(window, "referenceRadians", radians);
label.String = sprintf("Reference: %.2f° (%.4f rad)", degrees, radians);
end
