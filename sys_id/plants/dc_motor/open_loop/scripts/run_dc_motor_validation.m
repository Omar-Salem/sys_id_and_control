clc;
clear;
close all;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);

    %% Stage 1: validate output signal sanity against a monotonic staircase.
    outputSanity = run_output_sanity(cfg, protocol);

    %% Stage 2: fit the low-order dynamics required to size validation inputs.
    systemDynamics = run_system_dynamics(cfg, protocol);

    %% Stage 3: gate noise amplitude and spectrum across the identified plant band.
    noiseProfile = run_noise_profile(cfg, protocol, systemDynamics);
    plot_dynamics_band_vs_output_spectra( ...
        noiseProfile, ...
        systemDynamics, ...
        config.SignalConfig.primary_input_units(cfg), ...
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
systemDynamics = analysis.run_candidate(plan, acquisition);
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

function noiseProfile = run_noise_profile(cfg, protocol, systemDynamics)
noiseProfilePolicy = DcMotorNoiseProfilePolicy();
noiseProfileAnalysis = NoiseProfileAnalysis( ...
    noiseProfilePolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
noiseProfile = noiseProfileAnalysis.run();
end

function require_clean_signal(noiseProfile)
if noiseProfile.SignalIsClean
    return
end

failedCriteria = strings(0, 1);
if ~noiseProfile.Checks.OutputFinite
    failedCriteria(end + 1) = "output contains non-finite samples";
end
if ~noiseProfile.Checks.ResponseSpanUsable
    failedCriteria(end + 1) = "response span is too small relative to noise";
end
if ~noiseProfile.Checks.NoiseAmplitudeClean
    failedCriteria(end + 1) = "P95 RMS noise exceeds its response-span limit";
end
if ~noiseProfile.Checks.SpectralBandResolved
    failedCriteria(end + 1) = "plant bandwidth is unresolved by the noise-profile spectrum";
elseif ~noiseProfile.Checks.InBandNoiseClean
    failedCriteria(end + 1) = "in-band RMS noise exceeds its response-span limit";
end
error("NoiseProfile:SignalNotClean", ...
    "Noise profile failed: %s. Review the measured signal and filter design before continuing.", ...
    char(strjoin(failedCriteria, ", ")));
end

function plot_dynamics_band_vs_output_spectra( ...
        noiseProfile, systemDynamics, inputUnits, outputUnits)
spectrum = noiseProfile.Spectrum;
nyquistHz = spectrum.SampleRateHz / 2;
plantBandwidthHz = min(max(double(systemDynamics.BandwidthHz(:))), nyquistHz);
confidenceBoundaryHz = noiseProfile.Metrics.SpectralBandUpperHz;

figure("Name", "Dynamics Band vs Measured Output", "NumberTitle", "off");
layout = tiledlayout(2, 1, "TileSpacing", "compact");

amplitudeAxes = nexttile(layout);
amplitudeLines = plot(amplitudeAxes, spectrum.FrequencyHz, ...
    spectrum.LevelAmplitude, "LineWidth", 1.5);
hold(amplitudeAxes, "on");
amplitudeLimits = ylim(amplitudeAxes);
fittedRegion = patch(amplitudeAxes, ...
    [0, plantBandwidthHz, plantBandwidthHz, 0], ...
    [amplitudeLimits(1), amplitudeLimits(1), amplitudeLimits(2), amplitudeLimits(2)], ...
    [1.00, 1.00, 1.00], "FaceAlpha", 0.20, "EdgeColor", "none");
confidenceRegion = patch(amplitudeAxes, ...
    [plantBandwidthHz, confidenceBoundaryHz, ...
    confidenceBoundaryHz, plantBandwidthHz], ...
    [amplitudeLimits(1), amplitudeLimits(1), amplitudeLimits(2), amplitudeLimits(2)], ...
    [0.75, 0.00, 0.75], "FaceAlpha", 0.24, "EdgeColor", "none");
uistack([fittedRegion, confidenceRegion], "bottom");
legend(amplitudeAxes, ...
    [amplitudeLines; fittedRegion; confidenceRegion], ...
    [compose("Command %.4g %s", spectrum.InputLevels, inputUnits); ...
    "Fitted bandwidth"; "Upper confidence boundary"], ...
    "Location", "northeast");
xlabel(amplitudeAxes, "Frequency (Hz)");
ylabel(amplitudeAxes, sprintf("Amplitude (%s)", outputUnits));
if noiseProfile.Checks.SpectralBandResolved
    spectralGateSummary = sprintf( ...
        "0 to %.2f Hz RMS noise: %.2f%% of span (limit %.2f%%): %s", ...
        noiseProfile.Metrics.SpectralBandUpperHz, ...
        100 * noiseProfile.Metrics.InBandNoiseRatio, ...
        100 * noiseProfile.Metrics.MaximumInBandNoiseToResponseSpanRatio, ...
        reporting.StatusText.pass_fail(noiseProfile.Checks.InBandNoiseClean));
else
    spectralGateSummary = sprintf( ...
        "In-band spectral check failed: frequency resolution is insufficient");
end
title(amplitudeAxes, [ ...
    "Steady-window residual amplitude spectrum"; string(spectralGateSummary)]);
grid(amplitudeAxes, "on");

spectrogramAxes = nexttile(layout);
axes(spectrogramAxes);
steadyResiduals = vertcat(noiseProfile.SegmentStats.Residual);
pspectrum(steadyResiduals, spectrum.SampleRateHz, ...
    "spectrogram", "TimeResolution", 0.1);
hold(spectrogramAxes, "on");
fittedBoundary = yline(spectrogramAxes, plantBandwidthHz, "-", ...
    "Color", [0.00, 0.00, 0.00], "LineWidth", 2.0);
confidenceBoundary = yline(spectrogramAxes, confidenceBoundaryHz, "--", ...
    "Color", [0.75, 0.00, 0.75], "LineWidth", 2.0);
legend(spectrogramAxes, [fittedBoundary; confidenceBoundary], ...
    ["Fitted bandwidth"; "Upper confidence boundary"], ...
    "Location", "northeast");
title(spectrogramAxes, ...
    "Concatenated steady-window residual spectrogram");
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
