clc;
clear;
close all;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    dataRoot = fullfile(plantRoot, "data");
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);

    %% Stage 1: fit the low-order step response used to size later experiments.
    dynamicsPlanner = SystemDynamicsPlanner( ...
        @(cfg, protocol) DcMotorVelocitySystemDynamicsInputPolicy().plan(cfg, protocol), cfg, protocol);
    dynamicsAcquisition = SystemDynamicsAcquisition(cfg, protocol);
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg, @(dataset) FopdtStepResponseFitter().run(dataset));
    dynamicsPlan = dynamicsPlanner.run();
    systemDynamics = dynamicsAnalysis.run_candidate(dynamicsPlan, dynamicsAcquisition);
    save_system_dynamics_cache(dataRoot, cfg, systemDynamics);

    %% Stage 2: find the DC motor velocity plant breakaway and hold commands.
    deadzoneDiscovery = DeadzoneDiscovery(DcMotorVelocityDeadzonePolicy(), cfg, protocol, systemDynamics, ...
        @acquisition.RunAcquisition.acquire_raw_run);
    deadzone = deadzoneDiscovery.run();

    evidencePath = fullfile(dataRoot, 'dc_motor_velocity_open_loop.mat');
    result = run_linear_identification(cfg, protocol, systemDynamics, DcMotorVelocityIdentificationPolicy(), evidencePath);
    result.deadzone = deadzone;
    result.validationSavedAt = datetime('now','TimeZone','UTC');
    save(evidencePath, '-struct', 'result');
    fprintf('Saved hardware open-loop evidence: %s\n', evidencePath);

    print_script_elapsed_time("DC motor velocity open-loop", scriptTimer, "completed");
catch scriptError
    print_script_elapsed_time("DC motor velocity open-loop", scriptTimer, "failed");
    rethrow(scriptError);
end

function print_script_elapsed_time(scriptName, scriptTimer, completionState)
elapsedSeconds = toc(scriptTimer);
fprintf("\n%s %s in %.2f seconds.\n", ...
    scriptName, ...
    completionState, ...
    elapsedSeconds);
end

function save_system_dynamics_cache(dataRoot, cfg, systemDynamics)
if ~isfolder(dataRoot)
    mkdir(dataRoot);
end

systemDynamicsSignature = build_system_dynamics_signature(cfg);
cachePath = fullfile(dataRoot, "dc_motor_velocity_system_dynamics.mat");
save(cachePath, "systemDynamics", "systemDynamicsSignature");
fprintf("Saved DC motor velocity system dynamics cache: %s\n", cachePath);
end

function signature = build_system_dynamics_signature(cfg)
signature = struct( ...
    "CacheVersion", 1, ...
    "SampleRateHz", cfg.mcu.sampleRateHz, ...
    "ActuatorLowerLimit", config.SignalConfig.primary_input_lower_limit(cfg), ...
    "ActuatorUpperLimit", config.SignalConfig.primary_input_upper_limit(cfg), ...
    "ActuatorUnits", string(config.SignalConfig.primary_input_units(cfg)), ...
    "ActuatorDataType", string(config.SignalConfig.primary_input_data_type(cfg)), ...
    "SystemDynamicsPolicy", "DcMotorVelocitySystemDynamicsInputPolicy", ...
    "SystemDynamicsPreStepDurationSeconds", ...
    SystemDynamicsPlanner.DefaultPreStepDurationSeconds, ...
    "SystemDynamicsStepDurationSeconds", ...
    SystemDynamicsPlanner.DefaultStepDurationSeconds);
end
