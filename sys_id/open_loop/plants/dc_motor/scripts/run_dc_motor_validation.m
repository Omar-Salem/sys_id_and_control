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
    % outputSanity = run_output_sanity(cfg, protocol);

    %% Stage 2: quantify steady sensor noise across operating points.
    noiseProfile = run_noise_profile(cfg, protocol);

    %% Stage 3: fit the low-order dynamics required to size validation inputs.
    systemDynamics = run_system_dynamics(cfg, protocol);
    plot_dynamics_band_vs_noise( ...
        noiseProfile, ...
        systemDynamics, ...
        config.SignalConfig.primary_output_units(cfg));
    require_clean_signal(noiseProfile);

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

function plot_dynamics_band_vs_noise(noiseProfile, systemDynamics, outputUnits)
frequencyHz = noiseProfile.Spectrum.FrequencyHz(:);
powerDensity = noiseProfile.Spectrum.MeanPowerDensity(:);
powerDensityDb = 10 * log10(max(powerDensity, realmin));
plantBandwidthHz = max(double(systemDynamics.BandwidthHz(:)));
guardBandwidthHz = max(double(systemDynamics.BandwidthUpperConfidenceHz(:)));

figure("Name", "Dynamics Band vs Measured Noise", "NumberTitle", "off");
noiseAxes = axes();
noiseLine = plot(noiseAxes, frequencyHz, powerDensityDb, ...
    "LineWidth", 1.5, "DisplayName", "Steady-state noise");
hold(noiseAxes, "on");
verticalLimits = ylim(noiseAxes);
protectedRegion = patch(noiseAxes, ...
    [0, guardBandwidthHz, guardBandwidthHz, 0], ...
    [verticalLimits(1), verticalLimits(1), verticalLimits(2), verticalLimits(2)], ...
    [0.85, 0.92, 1.00], ...
    "FaceAlpha", 0.20, ...
    "EdgeColor", "none", ...
    "DisplayName", "Protected dynamics band");
plantBoundary = xline(noiseAxes, plantBandwidthHz, "-", ...
    "Fitted bandwidth", "LineWidth", 1.2, ...
    "DisplayName", "Fitted bandwidth");
guardBoundary = xline(noiseAxes, guardBandwidthHz, "--", ...
    "Upper confidence boundary", "LineWidth", 1.2, ...
    "DisplayName", "Upper confidence boundary");
uistack(noiseLine, "top");
xlabel(noiseAxes, "Frequency (Hz)");
ylabel(noiseAxes, sprintf("Noise PSD (dB %s^2/Hz)", outputUnits));
title(noiseAxes, "Measured Noise Relative to the Fitted Dynamics Band");
legend(noiseAxes, ...
    [noiseLine, protectedRegion, plantBoundary, guardBoundary], ...
    "Location", "best");
grid(noiseAxes, "on");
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
