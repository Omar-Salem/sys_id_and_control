clc;
clear;
close all;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(scriptRoot);
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);

    %% Stage 1: validate output signal sanity against a monotonic staircase.
    outputSanity = run_output_sanity(cfg, protocol);

    %% Stage 2: quantify steady sensor noise across operating points.
    noiseProfile = run_noise_profile(cfg, protocol);
    require_clean_signal(noiseProfile);

    %% Stage 3: fit the low-order dynamics required to size validation inputs.
    systemDynamics = run_system_dynamics(cfg, protocol);

    %% Stage 4: audit the configured sample rate against fitted dynamics.
    sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics);

    %% Stage 5: audit repeatability under the DC motor dynamic validation command.
    repeatability = run_repeatability(cfg, protocol, systemDynamics);

    %% Stage 6: map output range across the DC motor actuator envelope.
    outputRange = run_output_range(cfg, protocol, systemDynamics);

    print_script_elapsed_time("DC motor validation", scriptTimer, "completed");
catch scriptError
    print_script_elapsed_time("DC motor validation", scriptTimer, "failed");
    rethrow(scriptError);
end

function print_script_elapsed_time(scriptName, scriptTimer, completionState)
elapsedSeconds = toc(scriptTimer);
fprintf("\n%s %s in %.2f seconds.\n", ...
    scriptName, ...
    completionState, ...
    elapsedSeconds);
end

function systemDynamics = run_system_dynamics(cfg, protocol)
planner = SystemDynamicsPlanner( ...
    DcMotorSystemDynamicsInputPolicy(), cfg, protocol);
acquisition = SystemDynamicsAcquisition(cfg, protocol);
analysis = SystemDynamicsAnalysis(cfg);
plan = planner.run();
systemDynamics = analysis.run_candidates(plan, acquisition);
end

function sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics)
sampleRateAuditAnalysis = SampleRateAudit(cfg, systemDynamics);
sampleRateAudit = sampleRateAuditAnalysis.run();
end

function outputSanity = run_output_sanity(cfg, protocol)
outputSanityAnalysis = OutputSanityAnalysis( ...
    cfg, ...
    protocol);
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

function require_clean_signal(noiseProfile)
if noiseProfile.SignalIsClean
    return
end

error("NoiseProfile:SignalNotClean", ...
    "The measured signal is not clean enough to use. Run the measurement-filter design script.");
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
