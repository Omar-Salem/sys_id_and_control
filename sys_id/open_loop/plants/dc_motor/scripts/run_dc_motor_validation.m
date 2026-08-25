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
addpath(classRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

%% Stage 1: validate output signal sanity against a monotonic staircase.
outputSanity = run_output_sanity(cfg, protocol);

%% Stage 2: quantify steady sensor noise before identification work.
noiseProfile = run_noise_profile(cfg, protocol);

%% Stage 3: fit the low-order dynamics required to size validation inputs.
systemDynamics = run_system_dynamics(cfg, protocol);

%% Stage 4: audit the configured sample rate against fitted dynamics.
sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics);

%% Stage 5: audit repeatability under the DC motor dynamic validation command.
repeatability = run_repeatability(cfg, protocol, systemDynamics);

%% Stage 6: map output range across the DC motor actuator envelope.
outputRange = run_output_range(cfg, protocol, systemDynamics);

function systemDynamics = run_system_dynamics(cfg, protocol)
systemDynamicsPolicy = DcMotorSystemDynamicsInputPolicy();
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
end

function sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics)
sampleRateAuditAnalysis = SampleRateAudit(cfg, systemDynamics);
sampleRateAudit = sampleRateAuditAnalysis.run();
end

function outputSanity = run_output_sanity(cfg, protocol)
expectedResponseDirection = 1;
outputSanityAnalysis = OutputSanityAnalysis( ...
    cfg, ...
    protocol, ...
    expectedResponseDirection);
outputSanity = outputSanityAnalysis.run();
end

function noiseProfile = run_noise_profile(cfg, protocol)
noiseProfilePolicy = DcMotorNoiseProfilePolicy();
noiseProfileAnalysis = NoiseProfileAnalysis( ...
    noiseProfilePolicy, ...
    cfg, ...
    protocol);
noiseProfile = noiseProfileAnalysis.run();
end

function repeatability = run_repeatability(cfg, protocol, systemDynamics)
repeatabilityPolicy = DcMotorRepeatabilityPolicy();
repeatabilityAnalysis = RepeatabilityAnalysis( ...
    repeatabilityPolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
repeatability = repeatabilityAnalysis.run();
end

function outputRange = run_output_range(cfg, protocol, systemDynamics)
outputRangePolicy = DcMotorOutputRangePolicy();
outputRangeAnalysis = OutputRangeAnalysis( ...
    outputRangePolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
outputRange = outputRangeAnalysis.run();
end
