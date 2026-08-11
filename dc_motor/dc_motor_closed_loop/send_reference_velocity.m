 % clear; clc;close all;

repoRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
addpath(fullfile(repoRoot, "open_loop"));
configPath = fullfile(repoRoot, "open_loop", "plants", "dc_motor", "config.json");
cfg = core.ProjectConfig.build_cfg(configPath);

initialReferenceVelocityRadPerSec = 10;
% Paste the printed deadzone threshold here after profiling, if needed.
minimumReferenceVelocityRadPerSec = 0;
maximumReferenceVelocityRadPerSec = 30;
referenceVelocityLimitsRadPerSec = ...
    [minimumReferenceVelocityRadPerSec maximumReferenceVelocityRadPerSec];
validate_reference_limits( ...
    initialReferenceVelocityRadPerSec, ...
    referenceVelocityLimitsRadPerSec);
mcuHost = read_required_mcu_host(cfg.mcu);
mcuPort = cfg.mcu.port;
sampleRateHz = double(cfg.mcu.sampleRateHz);
referenceCommandDeadbandRadPerSec = 0.01;

headerTimeoutSeconds = double(cfg.mcu.timeoutSeconds);
validate_positive_scalar(headerTimeoutSeconds, "cfg.mcu.timeoutSeconds");
controlUi = make_reference_control_ui( ...
    initialReferenceVelocityRadPerSec, ...
    referenceVelocityLimitsRadPerSec);

client = connect_to_mcu(mcuHost, mcuPort, headerTimeoutSeconds);
requestBytes = build_closed_loop_request( ...
    single(initialReferenceVelocityRadPerSec));

write(client, requestBytes, "uint8");

responseHeader = read_response_header(client, headerTimeoutSeconds);
if responseHeader.magic == uint32(hex2dec("434C4531"))
    error("ClosedLoopClient:ControllerRejectedRun", ...
        "Closed-loop run rejected by firmware. Status code: %d", ...
        responseHeader.sampleBytesOrStatus);
end

validate_response_header(responseHeader);

telemetryUi = make_live_telemetry_ui( ...
    referenceVelocityLimitsRadPerSec, ...
    initialReferenceVelocityRadPerSec);
velocityRadPerSec = read_velocity_response_with_runtime_reference( ...
    client, ...
    controlUi, ...
    telemetryUi, ...
    sampleRateHz, ...
    initialReferenceVelocityRadPerSec, ...
    referenceCommandDeadbandRadPerSec);
clear client

fprintf("Received %d velocity samples.\n", numel(velocityRadPerSec));
if ~isempty(velocityRadPerSec)
    fprintf("Final velocity: %.6g rad/s\n", velocityRadPerSec(end));
end

function client = connect_to_mcu(endpoint, port, timeoutSeconds)
endpoint = strtrim(string(endpoint));

try
    client = tcpclient( ...
        char(endpoint), ...
        double(port), ...
        "Timeout", ...
        timeoutSeconds);
    fprintf("Connected to MCU endpoint %s:%d\n", endpoint, port);
catch connectionError
    error("ClosedLoopClient:McuConnectionFailed", ...
        "Could not connect to MCU endpoint %s:%d. Last error: %s", ...
        endpoint, ...
        port, ...
        connectionError.message);
end
end

function endpoint = read_required_mcu_host(mcu)
if ~any(strcmp(fieldnames(mcu), "host"))
    error("ClosedLoopClient:MissingMcuEndpoint", ...
        "MCU config must define mcu.host.");
end

endpoint = strtrim(string(mcu.host));

if strlength(endpoint) == 0
    error("ClosedLoopClient:MissingMcuEndpoint", ...
        "MCU config must define a nonempty mcu.host.");
end
end

function validate_reference_limits(initialReferenceVelocity, referenceLimits)
if numel(referenceLimits) ~= 2 || any(~isfinite(referenceLimits)) || ...
        referenceLimits(2) <= referenceLimits(1)
    error("ClosedLoopClient:InvalidReferenceLimits", ...
        "Reference velocity limits must be finite increasing values.");
end

if ~isscalar(initialReferenceVelocity) || ~isfinite(initialReferenceVelocity) || ...
        initialReferenceVelocity < referenceLimits(1) || ...
        initialReferenceVelocity > referenceLimits(2)
    error("ClosedLoopClient:InvalidInitialReference", ...
        "Initial reference velocity must be finite and inside the configured limits.");
end
end

function validate_positive_scalar(value, valueName)
if ~isscalar(value) || ~isfinite(value) || value <= 0
    error("ClosedLoopClient:InvalidPositiveScalar", ...
        "%s must be a positive finite scalar.", ...
        valueName);
end
end

function controlUi = make_reference_control_ui(initialReferenceVelocity, referenceLimits)
controlUi.figure = figure( ...
    Name="Closed-loop reference control", ...
    NumberTitle="off", ...
    MenuBar="none", ...
    ToolBar="none", ...
    Position=[200 200 420 130]);

setappdata(controlUi.figure, "stopRequested", false);
setappdata( ...
    controlUi.figure, ...
    "referenceVelocityRadPerSec", ...
    double(initialReferenceVelocity));

uicontrol( ...
    Parent=controlUi.figure, ...
    Style="text", ...
    String="Reference velocity (rad/s)", ...
    Position=[20 88 180 22], ...
    HorizontalAlignment="left");

controlUi.valueLabel = uicontrol( ...
    Parent=controlUi.figure, ...
    Style="text", ...
    String=sprintf("%.2f", initialReferenceVelocity), ...
    Position=[320 88 80 22], ...
    HorizontalAlignment="right");

controlFigure = controlUi.figure;
valueLabel = controlUi.valueLabel;
controlUi.slider = uicontrol( ...
    Parent=controlUi.figure, ...
    Style="slider", ...
    Min=referenceLimits(1), ...
    Max=referenceLimits(2), ...
    Value=initialReferenceVelocity, ...
    Position=[20 54 380 24], ...
    Callback=@(source, ~) update_reference_control( ...
        controlFigure, ...
        valueLabel, ...
        source.Value));

controlUi.sliderListener = addlistener( ...
    controlUi.slider, ...
    "ContinuousValueChange", ...
    @(source, ~) update_reference_control( ...
        controlFigure, ...
        valueLabel, ...
        source.Value));

uicontrol( ...
    Parent=controlUi.figure, ...
    Style="pushbutton", ...
    String="Stop", ...
    Position=[320 14 80 28], ...
    Callback=@(~, ~) setappdata(controlUi.figure, "stopRequested", true));
end

function update_reference_control(controlFigure, valueLabel, referenceVelocity)
if ~isvalid(controlFigure) || ~isvalid(valueLabel)
    return
end

setappdata(controlFigure, "referenceVelocityRadPerSec", double(referenceVelocity));
valueLabel.String = sprintf("%.2f", referenceVelocity);
end

function telemetryUi = make_live_telemetry_ui(referenceLimits, initialReferenceVelocity)
telemetryUi.figure = figure( ...
    Name="Live closed-loop telemetry", ...
    NumberTitle="off");
telemetryUi.axes = axes(Parent=telemetryUi.figure);
telemetryUi.visibleHistorySeconds = 30;
hold(telemetryUi.axes, "on");
grid(telemetryUi.axes, "on");
xlim(telemetryUi.axes, [0 telemetryUi.visibleHistorySeconds]);
ylim(telemetryUi.axes, referenceLimits + [-1 1]);
xlabel(telemetryUi.axes, "Time (s)");
ylabel(telemetryUi.axes, "Velocity (rad/s)");
title(telemetryUi.axes, "Closed-loop velocity response");

telemetryUi.velocityLine = animatedline( ...
    telemetryUi.axes, ...
    Color=[0 0.4470 0.7410], ...
    LineWidth=1.2);
telemetryUi.referenceLine = plot( ...
    telemetryUi.axes, ...
    [0 0], ...
    double([initialReferenceVelocity initialReferenceVelocity]), ...
    Color=[0.8500 0.3250 0.0980], ...
    LineStyle="--", ...
    LineWidth=1.0);
telemetryUi.referenceLine.UserData = struct( ...
    "changeTimes", 0, ...
    "changeValues", double(initialReferenceVelocity), ...
    "latestTime", 0);
legend( ...
    telemetryUi.axes, ...
    ["measured velocity", "reference velocity"], ...
    Location="best");
end

function requestBytes = build_closed_loop_request(referenceVelocityRadPerSec)
requestMagic = uint32(hex2dec("434C5131"));
protocolVersion = uint16(1);
runConfigBytes = uint16(4);
endianMarker = uint32(hex2dec("01020304"));
schemaId = uint32(hex2dec("434C4431"));

requestBytes = [
    encode_uint32(requestMagic)
    encode_uint16(protocolVersion)
    encode_uint16(runConfigBytes)
    encode_uint32(0)
    encode_uint32(endianMarker)
    encode_uint32(schemaId)
    encode_single(referenceVelocityRadPerSec)
];
end

function header = read_response_header(client, timeoutSeconds)
headerBytes = read_exactly(client, 20, timeoutSeconds);

offset = 1;
[header.magic, offset] = decode_uint32(headerBytes, offset);
[header.version, offset] = decode_uint16(headerBytes, offset);
[header.sampleBytesOrStatus, offset] = decode_uint16(headerBytes, offset);
[header.resultSampleCount, offset] = decode_uint32(headerBytes, offset);
[header.endianMarker, offset] = decode_uint32(headerBytes, offset);
[header.schemaId, ~] = decode_uint32(headerBytes, offset);
end

function validate_response_header(header)
responseMagic = uint32(hex2dec("434C5231"));
protocolVersion = uint16(1);
velocitySampleBytes = uint16(4);
endianMarker = uint32(hex2dec("01020304"));
schemaId = uint32(hex2dec("434C4431"));

if header.magic ~= responseMagic
    error("ClosedLoopClient:InvalidResponseMagic", ...
        "Unexpected response magic: 0x%s", dec2hex(header.magic));
end

if header.version ~= protocolVersion
    error("ClosedLoopClient:InvalidProtocolVersion", ...
        "Unexpected protocol version: %d", header.version);
end

if header.sampleBytesOrStatus ~= velocitySampleBytes
    error("ClosedLoopClient:InvalidSampleSize", ...
        "Unexpected response sample size: %d bytes", header.sampleBytesOrStatus);
end

if header.endianMarker ~= endianMarker || header.schemaId ~= schemaId
    error("ClosedLoopClient:InvalidResponseSchema", ...
        "Unexpected closed-loop response schema.");
end
end

function velocityRadPerSec = read_velocity_response_with_runtime_reference( ...
    client, controlUi, telemetryUi, sampleRateHz, ...
    lastSentReference, commandDeadband)
velocityRadPerSec = zeros(4096, 1);
receivedSampleCount = 0;
plottedSampleCount = 0;

while true
    drawnow;

    if ~isvalid(controlUi.figure) || ...
            ~isvalid(telemetryUi.figure) || ...
            getappdata(controlUi.figure, "stopRequested")
        break
    end

    currentReference = getappdata(controlUi.figure, "referenceVelocityRadPerSec");

    if abs(currentReference - lastSentReference) >= commandDeadband
        write(client, encode_single(currentReference), "uint8");
        referenceChangeTimeSeconds = ...
            sample_boundary_time_seconds(receivedSampleCount, sampleRateHz);
        update_reference_trace( ...
            telemetryUi.referenceLine, ...
            referenceChangeTimeSeconds, ...
            currentReference, ...
            referenceChangeTimeSeconds);
        lastSentReference = currentReference;
    end

    availableByteCount = client.NumBytesAvailable;

    if availableByteCount >= 4
        [velocityRadPerSec, receivedSampleCount] = ...
            read_available_velocity_samples( ...
                client, ...
                velocityRadPerSec, ...
                receivedSampleCount);
        plottedSampleCount = update_live_velocity_plot( ...
            telemetryUi, ...
            velocityRadPerSec, ...
            receivedSampleCount, ...
            plottedSampleCount, ...
            sampleRateHz);
        continue
    end

    pause(0.002);
end

velocityRadPerSec = velocityRadPerSec(1:receivedSampleCount);
if isvalid(telemetryUi.figure)
    latestMeasuredTimeSeconds = ...
        latest_sample_time_seconds(receivedSampleCount, sampleRateHz);
    extend_reference_trace(telemetryUi.referenceLine, latestMeasuredTimeSeconds);
end
end

function plottedSampleCount = update_live_velocity_plot( ...
    telemetryUi, velocityRadPerSec, receivedSampleCount, plottedSampleCount, ...
    sampleRateHz)
if receivedSampleCount <= plottedSampleCount
    return
end

newSampleIndices = (plottedSampleCount + 1):receivedSampleCount;
timeSeconds = (newSampleIndices - 1).' / sampleRateHz;
newVelocityRadPerSec = velocityRadPerSec(newSampleIndices);
addpoints(telemetryUi.velocityLine, timeSeconds, newVelocityRadPerSec(:));

latestTimeSeconds = timeSeconds(end);
extend_reference_trace(telemetryUi.referenceLine, latestTimeSeconds);
if latestTimeSeconds > telemetryUi.visibleHistorySeconds
    xlim( ...
        telemetryUi.axes, ...
        [latestTimeSeconds - telemetryUi.visibleHistorySeconds, latestTimeSeconds]);
end

plottedSampleCount = receivedSampleCount;
drawnow limitrate;
end

function update_reference_trace( ...
    referenceLine, changeTimeSeconds, referenceVelocity, latestTimeSeconds)
if ~isvalid(referenceLine)
    return
end

referenceTrace = referenceLine.UserData;
changeTimeSeconds = max( ...
    double(changeTimeSeconds), ...
    referenceTrace.changeTimes(end));
referenceVelocity = double(referenceVelocity);

if referenceVelocity ~= referenceTrace.changeValues(end)
    referenceTrace.changeTimes(end + 1, 1) = changeTimeSeconds;
    referenceTrace.changeValues(end + 1, 1) = referenceVelocity;
end

referenceTrace.latestTime = max([ ...
    referenceTrace.latestTime, ...
    double(latestTimeSeconds), ...
    changeTimeSeconds]);
redraw_reference_trace(referenceLine, referenceTrace);
end

function extend_reference_trace(referenceLine, latestTimeSeconds)
if ~isvalid(referenceLine)
    return
end

referenceTrace = referenceLine.UserData;
referenceTrace.latestTime = max( ...
    referenceTrace.latestTime, ...
    double(latestTimeSeconds));
redraw_reference_trace(referenceLine, referenceTrace);
end

function redraw_reference_trace(referenceLine, referenceTrace)
changeTimes = double(referenceTrace.changeTimes(:));
changeValues = double(referenceTrace.changeValues(:));
latestTime = max(referenceTrace.latestTime, changeTimes(end));
plotPointCount = 2 * numel(changeTimes);
plotTimes = zeros(plotPointCount, 1);
plotValues = zeros(plotPointCount, 1);

plotTimes(1) = changeTimes(1);
plotValues(1) = changeValues(1);
writeIndex = 1;

for changeIndex = 2:numel(changeTimes)
    plotTimes(writeIndex + 1) = changeTimes(changeIndex);
    plotValues(writeIndex + 1) = changeValues(changeIndex - 1);
    plotTimes(writeIndex + 2) = changeTimes(changeIndex);
    plotValues(writeIndex + 2) = changeValues(changeIndex);
    writeIndex = writeIndex + 2;
end

plotTimes(end) = latestTime;
plotValues(end) = changeValues(end);
referenceLine.XData = plotTimes;
referenceLine.YData = plotValues;
referenceLine.UserData = referenceTrace;
end

function timeSeconds = sample_boundary_time_seconds(sampleCount, sampleRateHz)
timeSeconds = double(sampleCount) / double(sampleRateHz);
end

function timeSeconds = latest_sample_time_seconds(sampleCount, sampleRateHz)
if sampleCount <= 0
    timeSeconds = 0;
    return
end

timeSeconds = (double(sampleCount) - 1) / double(sampleRateHz);
end

function [velocityRadPerSec, receivedSampleCount] = ...
    read_available_velocity_samples(client, velocityRadPerSec, receivedSampleCount)
sampleByteCount = 4;

while client.NumBytesAvailable >= sampleByteCount
    receivedSampleCount = receivedSampleCount + 1;

    if receivedSampleCount > numel(velocityRadPerSec)
        velocityRadPerSec(2 * numel(velocityRadPerSec), 1) = 0;
    end

    sampleBytes = uint8(read(client, sampleByteCount, "uint8"));
    velocityRadPerSec(receivedSampleCount) = ...
        double(typecast(sampleBytes(:).', "single"));
end
end

function bytes = read_exactly(client, byteCount, timeoutSeconds)
bytes = zeros(byteCount, 1, "uint8");
receivedByteCount = 0;
startTime = tic;

while receivedByteCount < byteCount
    availableByteCount = client.NumBytesAvailable;

    if availableByteCount > 0
        readByteCount = min(availableByteCount, byteCount - receivedByteCount);
        chunk = read(client, readByteCount, "uint8");
        bytes(receivedByteCount + (1:numel(chunk))) = uint8(chunk(:));
        receivedByteCount = receivedByteCount + numel(chunk);
        continue
    end

    if toc(startTime) > timeoutSeconds
        error("ClosedLoopClient:ReadTimeout", ...
            "Timed out waiting for %d response bytes.", byteCount);
    end

    pause(0.005);
end
end

function bytes = encode_uint32(value)
bytes = typecast(uint32(value), "uint8").';
end

function bytes = encode_uint16(value)
bytes = typecast(uint16(value), "uint8").';
end

function bytes = encode_single(value)
bytes = typecast(single(value), "uint8").';
end

function [value, nextOffset] = decode_uint32(bytes, offset)
value = typecast(uint8(bytes(offset:(offset + 3))).', "uint32");
nextOffset = offset + 4;
end

function [value, nextOffset] = decode_uint16(bytes, offset)
value = typecast(uint8(bytes(offset:(offset + 1))).', "uint16");
nextOffset = offset + 2;
end
