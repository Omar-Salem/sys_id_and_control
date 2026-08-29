clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);
resourceFolder = prepare_resource_folder(plantRoot);
noiseProfileCommandLimit = noise_profile_command_limit(cfg);

%% Stage 1: quantify motor and free-body vibration noise within the operating limit.
noiseProfile = load_or_run_noise_profile( ...
    cfg, ...
    protocol, ...
    resourceFolder, ...
    noiseProfileCommandLimit);

%% Stage 2: calibrate the pitch horizon trigger command.
horizonTriggerCommand = run_horizon_calibration_or_stop(cfg, protocol);
if isempty(horizonTriggerCommand)
    return
end

%% Stage 3: fit the low-order dynamics from horizon-bounded step candidates.
systemDynamics = run_system_dynamics(cfg, protocol, horizonTriggerCommand);

%% Stage 4: audit the configured sample rate against fitted dynamics.
sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics);

%% Stage 5: audit repeatability under a horizon-bounded dynamic command.
repeatability = run_repeatability( ...
    cfg, ...
    protocol, ...
    systemDynamics, ...
    horizonTriggerCommand);

%% Stage 6: map output range until the pitch-angle stop threshold is reached.
outputRange = run_output_range(cfg, protocol, systemDynamics);

function horizonTriggerCommand = run_horizon_calibration_or_stop(cfg, protocol)
try
    horizonTriggerCommand = run_horizon_calibration(cfg, protocol);
catch calibrationError
    if is_horizon_calibration_error(calibrationError)
        emit_horizon_calibration_error(cfg, calibrationError);
        horizonTriggerCommand = [];
        return
    end

    rethrow(calibrationError);
end
end

function horizonTriggerCommand = run_horizon_calibration(cfg, protocol)
baselineCommand = cfg.actuator.lowerLimit;
calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
horizonTriggerCommand = calibrator.run(baselineCommand);
end

function tf = is_horizon_calibration_error(calibrationError)
handledErrorIdentifiers = [
    "Aeropendulum:HorizonNotReached"
    "Aeropendulum:BaselineAtHorizon"
    "Aeropendulum:HorizonTriggerNotRepeatable"
];
tf = any(string(calibrationError.identifier) == handledErrorIdentifiers);
end

function emit_horizon_calibration_error(cfg, calibrationError)
message = sprintf([ ...
    '\n===================================================\n' ...
    '    AEROPENDULUM VALIDATION ERROR                  \n' ...
    '===================================================\n' ...
    'Reason                    : %s\n' ...
    'Configured actuator range : %.0f -> %.0f %s\n' ...
    'Full-scale actuator range : %.0f -> %.0f %s\n' ...
    'Operating limit           : %.2f%%\n' ...
    'Calibration target        : abs <= %.2f%%\n' ...
    'MCU sign-change deadband  : abs <= %.2f%%\n' ...
    'Later validation stages were not run because they need a measured horizon trigger.\n' ...
    '\nCheck before retrying:\n' ...
    '  1. Confirm ESC/motor power and propeller orientation.\n' ...
    '  2. Confirm pitch moves toward 0 as command increases.\n' ...
    '  3. Increase actuator.operatingLimitPercent only if the rig is safe at the higher command.\n' ...
    '==================================================='], ...
    calibrationError.message, ...
    cfg.actuator.lowerLimit, ...
    cfg.actuator.upperLimit, ...
    cfg.actuator.units, ...
    cfg.actuator.fullScaleLowerLimit, ...
    cfg.actuator.fullScaleUpperLimit, ...
    cfg.actuator.units, ...
    cfg.actuator.operatingLimitPercent, ...
    cfg.systemDynamicsInput.horizonCalibration.targetPitchMagnitudePercent, ...
    cfg.mcuSafety.horizonSignChangeDeadbandPercent);

backtraceState = warning("query", "backtrace");
warning("off", "backtrace");
warning(calibrationError.identifier, "%s", message);
warning(backtraceState.state, "backtrace");
end

function systemDynamics = run_system_dynamics(cfg, protocol, horizonTriggerCommand)
systemDynamicsPolicy = AeropendulumSystemDynamicsInputPolicy(horizonTriggerCommand);
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
end

function sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics)
sampleRateAuditAnalysis = SampleRateAudit(cfg, systemDynamics);
sampleRateAudit = sampleRateAuditAnalysis.run();
end

function noiseProfile = load_or_run_noise_profile( ...
        cfg, protocol, resourceFolder, commandLimit)
cachePath = noise_profile_cache_path(resourceFolder);
noiseProfileSignature = noise_profile_signature(cfg, protocol, commandLimit);

if isfile(cachePath)
    cacheVariables = string({whos("-file", cachePath).name});
    hasCachePayload = any(cacheVariables == "noiseProfile") && ...
        any(cacheVariables == "noiseProfileSignature");

    if hasCachePayload
        cache = load( ...
            cachePath, ...
            "noiseProfile", ...
            "noiseProfileSignature");

        if signatures_match( ...
                cache.noiseProfileSignature, ...
                noiseProfileSignature)
            fprintf( ...
                "Loaded cached aeropendulum noise profile from %s\n", ...
                cachePath);
            response = strtrim(input( ...
                "Press Enter to reuse cached noise profile, or type r to reacquire: ", ...
                "s"));
            if ~strcmpi(response, "r")
                noiseProfile = cache.noiseProfile;
                return
            end
        else
            fprintf("Aeropendulum noise profile cache is stale; reacquiring.\n");
        end
    end
end

noiseProfile = run_noise_profile(cfg, protocol, commandLimit);
save(cachePath, "noiseProfile", "noiseProfileSignature");
fprintf("Saved aeropendulum noise profile cache: %s\n", cachePath);
end

function noiseProfile = run_noise_profile(cfg, protocol, commandLimit)
noiseProfileAnalysis = AeropendulumNoiseProfileAnalysis( ...
    cfg, ...
    protocol, ...
    commandLimit);
noiseProfile = noiseProfileAnalysis.run();
end

function commandLimit = noise_profile_command_limit(cfg)
commandLimit = core.ActuatorInput.upper_limit(cfg.actuator);
end

function cachePath = noise_profile_cache_path(resourceFolder)
cachePath = fullfile(resourceFolder, "aeropendulum_noise_profile.mat");
end

function resourceFolder = prepare_resource_folder(plantRoot)
sysIdRoot = fileparts(fileparts(fileparts(plantRoot)));
resourceFolder = fullfile(sysIdRoot, "resources", "aeropendulum");

if ~isfolder(resourceFolder)
    mkdir(resourceFolder);
end
end

function signature = noise_profile_signature(cfg, protocol, commandLimit)
signature = struct( ...
    "CacheVersion", 1, ...
    "McuHost", string(cfg.mcu.host), ...
    "McuPort", cfg.mcu.port, ...
    "SampleRateHz", cfg.mcu.sampleRateHz, ...
    "ActuatorDataType", string(cfg.actuator.dataType), ...
    "ActuatorUnits", string(cfg.actuator.units), ...
    "ActuatorLowerLimit", core.ActuatorInput.lower_limit(cfg.actuator), ...
    "ActuatorCommandLimit", commandLimit, ...
    "OperatingLimitPercent", cfg.actuator.operatingLimitPercent, ...
    "OutputName", string(cfg.output.name), ...
    "OutputUnits", string(cfg.output.units), ...
    "OutputSignalType", string(cfg.output.signalType), ...
    "ProtocolVersion", protocol.protocolVersion, ...
    "CommandColumnCount", protocol.commandColumnCount, ...
    "OutputColumnCount", protocol.outputColumnCount);
end

function matches = signatures_match(cachedSignature, signature)
if ~isstruct(cachedSignature) || ~isstruct(signature)
    matches = false;
    return
end

cachedFields = string(fieldnames(cachedSignature));
signatureFields = fieldnames(signature);
matches = true;

for fieldIndex = 1:numel(signatureFields)
    fieldName = signatureFields{fieldIndex};
    if ~any(cachedFields == string(fieldName)) || ...
            ~isequaln(cachedSignature.(fieldName), signature.(fieldName))
        matches = false;
        return
    end
end
end

function repeatability = run_repeatability( ...
        cfg, protocol, systemDynamics, horizonTriggerCommand)
repeatabilityPolicy = AeropendulumRepeatabilityPolicy(horizonTriggerCommand);
repeatabilityAnalysis = RepeatabilityAnalysis( ...
    repeatabilityPolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
repeatability = repeatabilityAnalysis.run();
end

function outputRange = run_output_range(cfg, protocol, systemDynamics)
outputRangePolicy = AeropendulumOutputRangePolicy();
outputRangeAnalysis = OutputRangeAnalysis( ...
    outputRangePolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
outputRange = outputRangeAnalysis.run();
end
