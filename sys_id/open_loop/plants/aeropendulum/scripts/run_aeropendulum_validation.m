clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
openLoopRoot = fileparts(fileparts(plantRoot));
identificationRoot = fullfile(openLoopRoot, "identification");
validationRoot = fullfile(openLoopRoot, "validation");
classRoot = fullfile(plantRoot, "classes");
addpath(openLoopRoot);
addpath(identificationRoot);
addpath(validationRoot);
addpath(plantRoot);
addpath(classRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

%% Stage 1: calibrate the pitch horizon trigger command.
horizonTriggerCommand = run_horizon_calibration(cfg, protocol);

%% Stage 2: quantify motor and free-body vibration noise before fitting dynamics.
noiseProfile = run_noise_profile(cfg, protocol, horizonTriggerCommand);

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

function horizonTriggerCommand = run_horizon_calibration(cfg, protocol)
baselineCommand = cfg.actuator.lowerLimit;
calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
horizonTriggerCommand = calibrator.run(baselineCommand);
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

function noiseProfile = run_noise_profile(cfg, protocol, horizonTriggerCommand)
noiseProfileAnalysis = AeropendulumNoiseProfileAnalysis( ...
    cfg, ...
    protocol, ...
    horizonTriggerCommand);
noiseProfile = noiseProfileAnalysis.run();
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
