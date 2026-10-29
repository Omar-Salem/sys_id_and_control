% Command positive elevation from hanging: 0° = hanging, 90° = horizontal.
% Requires deployed closed-loop firmware implementing the CLA1 schema below.
scriptRoot = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(fileparts(fileparts(fileparts(scriptRoot)))));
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
    "Aeropendulum closed-loop firmware project is missing at %s. Generate and deploy the controller and a CLA1-compatible runtime first.", ...
    cfg.closedLoopMCUProject.path);

fprintf("Reference range: 0–%.1f° (0–%.4f rad).\n", ...
    rad2deg(referenceLimitsRadians(2)), referenceLimitsRadians(2));
[angleRadians, referenceRadians, timeSeconds] = run_session( ...
    cfg, referenceLimitsRadians, initialReferenceRadians);
fprintf("Received %d filtered angle samples.\n", numel(angleRadians));
if ~isempty(angleRadians)
    fprintf("Final angle: %.2f° (%.4f rad).\n", rad2deg(angleRadians(end)), angleRadians(end));
end

function [angleRadians, referenceRadians, timeSeconds] = run_session(cfg, limits, initial)
client = tcpclient(char(cfg.mcu.host), cfg.mcu.port, ...
    Timeout=cfg.mcu.timeoutSeconds);
% Disconnect on Stop, window close, or error; firmware must stop on disconnect.
connectionCleanup = onCleanup(@() delete(client));
write(client, build_request(initial), "uint8");
validate_header(read_exactly(client, 20, cfg.mcu.timeoutSeconds));

[controlFigure, telemetryAxes, angleLine, referenceLine] = ...
    make_reference_ui(limits, initial);
angleRadians = zeros(4096, 1);
referenceRadians = zeros(4096, 1);
receivedSampleCount = 0;
lastReference = initial;
lastReceive = tic;
lastSend = tic;
while isgraphics(controlFigure) && ~getappdata(controlFigure, "stopRequested")
    drawnow;
    if ~isgraphics(controlFigure), break; end
    requestedReference = getappdata(controlFigure, "referenceRadians");
    if abs(requestedReference - lastReference) >= deg2rad(0.1) || toc(lastSend) >= 0.5
        write(client, typecast(single(requestedReference), "uint8"), "uint8");
        lastSend = tic;
        changed = requestedReference ~= lastReference;
        lastReference = requestedReference;
        if changed
            fprintf("Reference: %.2f° (%.4f rad).\n", rad2deg(lastReference), lastReference);
        end
    end
    sampleCount = floor(client.NumBytesAvailable / 4);
    if sampleCount == 0
        assert(toc(lastReceive) <= cfg.mcu.timeoutSeconds, ...
            "AngleReference:TelemetryTimeout", "Filtered angle telemetry timed out.");
        pause(0.002);
        continue
    end
    bytes = uint8(read(client, 4 * sampleCount, "uint8"));
    samples = double(typecast(bytes(:).', "single")).';
    assert(all(isfinite(samples)), "AngleReference:InvalidTelemetry", ...
        "Firmware returned a nonfinite filtered elevation angle.");
    indices = receivedSampleCount + (1:sampleCount);
    if indices(end) > numel(angleRadians)
        capacity = max(indices(end), 2 * numel(angleRadians));
        angleRadians(capacity, 1) = 0;
        referenceRadians(capacity, 1) = 0;
    end
    angleRadians(indices) = samples;
    referenceRadians(indices) = lastReference;
    timeSeconds = (indices - 1) / cfg.mcu.sampleRateHz;
    addpoints(angleLine, timeSeconds, rad2deg(samples));
    addpoints(referenceLine, timeSeconds, ...
        repmat(rad2deg(lastReference), size(timeSeconds)));
    receivedSampleCount = indices(end);
    lastReceive = tic;
    if timeSeconds(end) > 30
        xlim(telemetryAxes, [timeSeconds(end)-30 timeSeconds(end)]);
    end
    title(telemetryAxes, sprintf("Filtered angle: %.2f° (%.4f rad)", ...
        rad2deg(samples(end)), samples(end)));
    drawnow limitrate;
end
angleRadians = angleRadians(1:receivedSampleCount);
referenceRadians = referenceRadians(1:receivedSampleCount);
timeSeconds = (0:receivedSampleCount-1).' / cfg.mcu.sampleRateHz;
end

function bytes = build_request(referenceRadians)
% Same framing as the DC motor client; CLA1 distinguishes angle/radian data.
% uint32 magic, uint16 version/config bytes, uint32 count/endian/schema,
% single initial reference. Runtime updates are single radians, little endian.
[~, ~, endian] = computer;
assert(endian == 'L', "AngleReference:UnsupportedEndian", ...
    "The closed-loop protocol requires a little-endian host.");
bytes = [typecast(uint32(hex2dec("434C5131")), "uint8"), ...
    typecast(uint16([1 4]), "uint8"), ...
    typecast(uint32([0 hex2dec("01020304") hex2dec("434C4131")]), "uint8"), ...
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
    sampleBytesOrStatus == 4 && ...
    typecast(bytes(13:16), "uint32") == uint32(hex2dec("01020304")) && ...
    typecast(bytes(17:20), "uint32") == uint32(hex2dec("434C4131")), ...
    "AngleReference:InvalidResponseSchema", ...
    "Expected CLA1: one filtered positive elevation angle in radians per sample, streamed at the configured MCU sample rate.");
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
