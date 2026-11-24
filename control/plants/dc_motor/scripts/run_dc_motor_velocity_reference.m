clear; clc; close all;

scriptRoot = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(fileparts(fileparts(scriptRoot))));
sysIdRoot = fullfile(repoRoot, "sys_id");
addpath(fullfile(repoRoot, "sys_id", "open_loop"));
configPath = fullfile( ...
    sysIdRoot, "plants", "dc_motor", "config.json");
cfg = config.ProjectConfig.build_cfg(configPath);

referenceProfile = discover_reference_profile(cfg, sysIdRoot);
initialReferenceVelocityRadPerSec = ...
    referenceProfile.InitialReferenceVelocityRadPerSec;
minimumReferenceVelocityRadPerSec = ...
    referenceProfile.MinimumReferenceVelocityRadPerSec;
maximumReferenceVelocityRadPerSec = ...
    referenceProfile.MaximumReferenceVelocityRadPerSec;
referenceVelocityLimitsRadPerSec = ...
    [minimumReferenceVelocityRadPerSec maximumReferenceVelocityRadPerSec];
validate_reference_limits( ...
    initialReferenceVelocityRadPerSec, ...
    referenceVelocityLimitsRadPerSec);
mcuHost = read_required_mcu_host(cfg.mcu);
mcuPort = cfg.mcu.port;
referenceCommandDeadbandRadPerSec = 0.01;

headerTimeoutSeconds = cfg.mcu.timeoutSeconds;
telemetryUi = DcMotorReferenceUi.make_live_telemetry_ui( ...
    referenceVelocityLimitsRadPerSec, ...
    initialReferenceVelocityRadPerSec);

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

closedLoopRun = read_velocity_response_with_runtime_reference( ...
    client, ...
    telemetryUi, ...
    cfg.mcu.timeoutSeconds, ...
    initialReferenceVelocityRadPerSec, ...
    referenceCommandDeadbandRadPerSec);
clear client

velocityRadPerSec=closedLoopRun.FilteredVelocityRadPerSec;
dataRoot=fullfile(sysIdRoot,'plants','dc_motor','data');
if ~isfolder(dataRoot), mkdir(dataRoot); end
closedLoopSavedAt=datetime('now','TimeZone','UTC');
closedLoopPath=fullfile(dataRoot,'dc_motor_closed_loop.mat');
save(closedLoopPath,'cfg','closedLoopRun','closedLoopSavedAt','referenceVelocityLimitsRadPerSec');
performance=DcMotorControllerPerformance.analyze(cfg,closedLoopRun, ...
    referenceProfile.SystemDynamics.SettlingTime,referenceVelocityLimitsRadPerSec);
save(closedLoopPath,'performance','-append');
DcMotorReferenceUi.show_performance(telemetryUi,performance);
fprintf('Stop reason: %s\nSaved hardware performance evidence: %s\n', ...
    closedLoopRun.StopReason,closedLoopPath);

function client = connect_to_mcu(endpoint, port, timeoutSeconds)
endpoint = strtrim(string(endpoint));

try
    client = tcpclient( ...
        char(endpoint), ...
        port, ...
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

function referenceProfile = discover_reference_profile(cfg, sysIdRoot)
systemDynamics = load_validated_system_dynamics_cache(cfg, sysIdRoot);
referenceVelocityLimits = calculate_reference_velocity_limits( ...
    cfg.actuators, ...
    systemDynamics);
initialReferenceVelocity = calculate_initial_reference_velocity( ...
    referenceVelocityLimits);

referenceProfile = struct( ...
    "SystemDynamics",systemDynamics, ...
    "InitialReferenceVelocityRadPerSec", initialReferenceVelocity, ...
    "MinimumReferenceVelocityRadPerSec", referenceVelocityLimits(1), ...
    "MaximumReferenceVelocityRadPerSec", referenceVelocityLimits(2));

fprintf( ...
    "Discovered reference velocity limits: %.6g -> %.6g rad/s\n", ...
    referenceProfile.MinimumReferenceVelocityRadPerSec, ...
    referenceProfile.MaximumReferenceVelocityRadPerSec);
fprintf( ...
    "Discovered initial reference velocity: %.6g rad/s\n", ...
    referenceProfile.InitialReferenceVelocityRadPerSec);
end

function systemDynamics = load_validated_system_dynamics_cache(cfg, sysIdRoot)
cachePath = fullfile( ...
    sysIdRoot, ...
    "open_loop", ...
    "resources", ...
    "dc_motor", ...
    "dc_motor_system_dynamics.mat");

if ~isfile(cachePath)
    error("ClosedLoopClient:MissingSystemDynamicsCache", ...
        "Run sys_id/plants/dc_motor/open_loop/scripts/run_dc_motor_open_loop.m first so closed-loop reference limits can be discovered from dc_motor_system_dynamics.mat.");
end

cacheVariables = string({whos("-file", cachePath).name});
requiredVariables = ["systemDynamics"; "systemDynamicsSignature"];
missingVariables = setdiff(requiredVariables, cacheVariables);

if ~isempty(missingVariables)
    error("ClosedLoopClient:InvalidSystemDynamicsCache", ...
        "System dynamics cache %s is missing variable '%s'.", ...
        cachePath, ...
        missingVariables(1));
end

cache = load(cachePath, "systemDynamics", "systemDynamicsSignature");
validate_system_dynamics_signature( ...
    cache.systemDynamicsSignature, ...
    cfg, ...
    cachePath);
systemDynamics = cache.systemDynamics;
end

function validate_system_dynamics_signature(signature, cfg, cachePath)
compare_numeric_signature_value( ...
    signature, ...
    "SampleRateHz", ...
    cfg.mcu.sampleRateHz, ...
    cachePath);
compare_numeric_signature_value( ...
    signature, ...
    "ActuatorLowerLimit", ...
    config.SignalConfig.primary_input_lower_limit(cfg), ...
    cachePath);
compare_numeric_signature_value( ...
    signature, ...
    "ActuatorUpperLimit", ...
    config.SignalConfig.primary_input_upper_limit(cfg), ...
    cachePath);
compare_string_signature_value( ...
    signature, ...
    "ActuatorUnits", ...
    config.SignalConfig.primary_input_units(cfg), ...
    cachePath);
compare_string_signature_value( ...
    signature, ...
    "ActuatorDataType", ...
    config.SignalConfig.primary_input_data_type(cfg), ...
    cachePath);
end

function compare_numeric_signature_value( ...
        signature, fieldName, expectedValue, cachePath)
actualValue = read_required_struct_value(signature, fieldName, cachePath);
actualValue = double(actualValue);
expectedValue = double(expectedValue);
tolerance = max(eps(expectedValue), 1.0e-9);

if ~isscalar(actualValue) || ~isfinite(actualValue) || ...
        abs(actualValue - expectedValue) > tolerance
    error("ClosedLoopClient:StaleSystemDynamicsCache", ...
        "System dynamics cache %s was built for %s=%.9g, but the active config resolves to %.9g. Rerun open-loop profiling after config changes.", ...
        cachePath, ...
        fieldName, ...
        actualValue, ...
        expectedValue);
end
end

function compare_string_signature_value( ...
        signature, fieldName, expectedValue, cachePath)
actualValue = string(read_required_struct_value(signature, fieldName, cachePath));
expectedValue = string(expectedValue);

if ~isscalar(actualValue) || actualValue ~= expectedValue
    error("ClosedLoopClient:StaleSystemDynamicsCache", ...
        "System dynamics cache %s was built for %s=%s, but the active config resolves to %s. Rerun open-loop profiling after config changes.", ...
        cachePath, ...
        fieldName, ...
        actualValue, ...
        expectedValue);
end
end

function value = read_required_struct_value(payload, fieldName, sourcePath)
if ~isstruct(payload) || ~any(string(fieldnames(payload)) == fieldName)
    error("ClosedLoopClient:InvalidSystemDynamicsCache", ...
        "System dynamics cache %s is missing field '%s'.", ...
        sourcePath, ...
        fieldName);
end

value = payload.(char(fieldName));
end

function referenceVelocityLimits = calculate_reference_velocity_limits( ...
        actuatorCfg, systemDynamics)
inputLimits = signals.ActuatorInput.configured_input_limits(actuatorCfg);
plantGain = read_required_finite_scalar( ...
    systemDynamics, ...
    "Gain", ...
    "systemDynamics.Gain");
baselineCommand = read_required_finite_scalar( ...
    systemDynamics, ...
    "BaselineCommand", ...
    "systemDynamics.BaselineCommand");
baselineOutput = read_required_finite_scalar( ...
    systemDynamics, ...
    "YInitial", ...
    "systemDynamics.YInitial");

rawReferenceLimits = baselineOutput + plantGain * ...
    (inputLimits - baselineCommand);
referenceVelocityLimits = sort(rawReferenceLimits(:)).';

if referenceVelocityLimits(1) >= 0 || referenceVelocityLimits(2) <= 0
    error("ClosedLoopClient:InvalidDiscoveredReferenceLimits", ...
        "Discovered reference velocity limits must straddle zero; got %.6g -> %.6g rad/s.", ...
        referenceVelocityLimits(1), ...
        referenceVelocityLimits(2));
end
end

function value = read_required_finite_scalar(payload, fieldName, description)
if ~isstruct(payload) || ~any(string(fieldnames(payload)) == fieldName)
    error("ClosedLoopClient:InvalidSystemDynamicsCache", ...
        "Cached systemDynamics is missing field '%s'.", ...
        fieldName);
end

value = payload.(char(fieldName));

if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value)
    error("ClosedLoopClient:InvalidSystemDynamicsCache", ...
        "%s must be a finite scalar.", ...
        description);
end

value = double(value);
end

function initialReferenceVelocity = calculate_initial_reference_velocity( ...
        referenceVelocityLimits)
initialReferenceVelocity = mean(referenceVelocityLimits);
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

function requestBytes = build_closed_loop_request(referenceVelocityRadPerSec)
requestMagic = uint32(hex2dec("434C5131"));
protocolVersion = uint16(2);
runConfigBytes = uint16(4);
endianMarker = uint32(hex2dec("01020304"));
schemaId = uint32(hex2dec("434C4432"));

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
protocolVersion = uint16(2);
velocitySampleBytes = uint16(16);
endianMarker = uint32(hex2dec("01020304"));
schemaId = uint32(hex2dec("434C4432"));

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

function run = read_velocity_response_with_runtime_reference( ...
    client, telemetryUi, timeoutSeconds, lastSentReference, commandDeadband)
sampleByteCount=16;
samples=zeros(4096,4);
received=0;
plotted=0;
lastData=tic;
stopReason="User stopped";
while true
    drawnow;
    if ~isvalid(telemetryUi.figure) || ...
            getappdata(telemetryUi.figure,"stopRequested")
        break
    end
    currentReference=single(getappdata(telemetryUi.figure,"referenceVelocityRadPerSec"));
    try
        if abs(currentReference-lastSentReference)>=commandDeadband
            write(client,encode_single(currentReference),"uint8");
            lastSentReference=currentReference;
        end
        count=floor(client.NumBytesAvailable/sampleByteCount);
        if count>0
            bytes=reshape(uint8(read(client,count*sampleByteCount,"uint8")),sampleByteCount,count);
            indices=received+(1:count);
            if indices(end)>size(samples,1), samples(2*indices(end),4)=0; end
            samples(indices,1)=double(typecast(reshape(bytes(1:4,:),[],1),'uint32'));
            for channel=2:4
                rows=(channel-1)*4+(1:4);
                samples(indices,channel)=double(typecast(reshape(bytes(rows,:),[],1),'single'));
            end
            received=received+count;
            lastData=tic;
            times=telemetry_time_seconds(samples(1:received,1));
            plotted=DcMotorReferenceUi.update_live_velocity_plot( ...
                telemetryUi,samples(1:received,2),times,samples(1:received,3),plotted);
        elseif toc(lastData)>timeoutSeconds
            stopReason="Telemetry timed out";
            break
        else
            pause(.002);
        end
    catch streamError
        stopReason=string(streamError.identifier)+": "+string(streamError.message);
        break
    end
end
samples=samples(1:received,:);
run=struct('TimestampUs',uint32(samples(:,1)), ...
    'TimeSeconds',telemetry_time_seconds(samples(:,1)), ...
    'FilteredVelocityRadPerSec',samples(:,2),'ReferenceRadPerSec',samples(:,3), ...
    'PwmCommand',samples(:,4),'StopReason',stopReason);
end

function time = telemetry_time_seconds(timestampUs)
if isempty(timestampUs), time=zeros(0,1); return; end
time=[0;cumsum(mod(diff(timestampUs),2^32))]*1e-6;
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
