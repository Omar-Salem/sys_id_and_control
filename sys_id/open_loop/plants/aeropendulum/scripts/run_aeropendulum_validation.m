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

%% Stage 2: use the configured actuator command limit.
commandLimit = configured_command_limit(cfg);

%% Stage 3: fit the low-order dynamics from bounded step candidates.
systemDynamics = run_system_dynamics(cfg, protocol, commandLimit);

%% Stage 4: audit the configured sample rate against fitted dynamics.
sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics);

%% Stage 5: audit repeatability under a bounded dynamic command.
repeatability = run_repeatability( ...
    cfg, ...
    protocol, ...
    systemDynamics, ...
    commandLimit);

%% Stage 6: map output range until the pitch-angle stop threshold is reached.
outputRange = run_output_range(cfg, protocol, systemDynamics);

function commandLimit = configured_command_limit(cfg)
commandLimit = core.ActuatorInput.upper_limit(cfg.actuator);
fprintf( ...
    "Aeropendulum command limit: %.0f %s (configured actuator upper limit).\n", ...
    commandLimit, ...
    char(string(cfg.actuator.units)));
end

function systemDynamics = run_system_dynamics(cfg, protocol, commandLimit)
systemDynamicsPolicy = AeropendulumSystemDynamicsInputPolicy(commandLimit);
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
        cfg, protocol, systemDynamics, commandLimit)
repeatabilityPolicy = AeropendulumRepeatabilityPolicy(commandLimit);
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
