function result = run_motor_validation(cfg, outputIndices, acquireRun, options)
% Validate selected motors; unselected actuator columns are commanded to zero.
arguments
    cfg struct
    outputIndices (1, :) double {mustBeInteger, mustBePositive} = 1:numel(cfg.actuators)
    acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
    options.ActuatorIndices (1, :) double {mustBeInteger, mustBePositive} = 1:numel(cfg.actuators)
    options.Label (1, 1) string = ""
    options.ThrowOnFailure (1, 1) logical = true
end

validate_motor_channels(cfg, outputIndices, options.ActuatorIndices);
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
rawRuns = struct('OutputSanity', {cell(0, 1)}, 'SystemDynamics', {cell(0, 1)}, ...
    'NoiseProfile', {cell(0, 1)}, 'Repeatability', {cell(0, 1)}, 'OutputRange', {cell(0, 1)});
result = struct('Protocol', protocol, ...
    'InputNames', {config.SignalConfig.input_names(cfg)}, ...
    'OutputNames', {config.SignalConfig.output_names(cfg)}, ...
    'ActuatorIndices', options.ActuatorIndices, 'ValidatedOutputIndices', outputIndices, ...
    'Label', options.Label, 'Passed', false, ...
    'Failure', struct('Identifier', "", 'Message', "", 'Stage', ""), ...
    'OutputSanity', [], 'SystemDynamics', [], 'NoiseProfile', [], ...
    'SampleRateAudit', [], 'Repeatability', [], 'OutputRange', [], 'RawRuns', rawRuns);
workflowTimer = tic;
try
    %% Stage 1: output sanity for each measured velocity.
    currentStage = "OutputSanity";
    result.OutputSanity = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, readRun, channel) ...
            run(OutputSanityAnalysis(channelCfg, channelProtocol, readRun)));

    %% Stage 2: fit each velocity response to the same motor step.
    currentStage = "SystemDynamics";
    result.SystemDynamics = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, readRun, channel) ...
            run_system_dynamics(channelCfg, channelProtocol, readRun));

    %% Stage 3: evaluate noise against each wheel's fitted bandwidth.
    currentStage = "NoiseProfile";
    result.NoiseProfile = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, readRun, channel) run(NoiseProfileAnalysis( ...
            DcMotorNoiseProfilePolicy(), channelCfg, channelProtocol, result.SystemDynamics(channel), readRun)));
    for channel = 1:numel(outputIndices)
        plot_dynamics_band_vs_output_spectra(result.NoiseProfile(channel), result.SystemDynamics(channel), ...
            string(cfg.actuators(options.ActuatorIndices(channel)).units), string(cfg.outputs(outputIndices(channel)).units));
        noiseFigure = gcf;
        outputName = string(cfg.outputs(outputIndices(channel)).name);
        if strlength(options.Label) > 0
            outputName = options.Label + ": " + outputName;
        end
        noiseFigure.Name = string(noiseFigure.Name) + " [" + outputName + "]";
        require_clean_signal(result.NoiseProfile(channel));
    end

    %% Stage 4: sample-rate checks use each wheel's own fitted dynamics.
    currentStage = "SampleRateAudit";
    audits = cell(1, numel(outputIndices));
    for channel = 1:numel(outputIndices)
        channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
        audit = SampleRateAudit(channelCfg, result.SystemDynamics(channel));
        audits{channel} = audit.run();
    end

    result.SampleRateAudit = [audits{:}];

    % Shared excitation covers the faster wheel; shared settling time allows
    % the slower wheel to settle before the next repeat or steady window.
    sharedDynamics = struct('BandwidthHz', max([result.SystemDynamics.BandwidthHz]), ...
        'SettlingTime', max([result.SystemDynamics.SettlingTime]));

    %% Stage 5: repeat the same two-tone command on the selected motors.
    currentStage = "Repeatability";
    result.Repeatability = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, readRun, channel) run(RepeatabilityAnalysis( ...
            DcMotorRepeatabilityPolicy(), channelCfg, channelProtocol, sharedDynamics, readRun)));

    %% Stage 6: measure each output range using the shared settling time.
    currentStage = "OutputRange";
    result.OutputRange = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, readRun, channel) run(OutputRangeAnalysis( ...
            DcMotorOutputRangePolicy(), channelCfg, channelProtocol, sharedDynamics, readRun)));

    result.RawRuns = rawRuns;
    result.Passed = true;
    fprintf('\nMotor validation completed in %.2f seconds.\n', toc(workflowTimer));
catch validationError
    result.RawRuns = rawRuns;
    result.Failure = struct('Identifier', string(validationError.identifier), ...
        'Message', string(validationError.message), 'Stage', currentStage);
    fprintf('\nMotor validation failed at %s in %.2f seconds.\n', currentStage, toc(workflowTimer));
    if options.ThrowOnFailure
        rethrow(validationError);
    end
    fprintf('%s: %s\n', validationError.identifier, validationError.message);
end

    function hardwareRun = capture_run(fullCfg, fullProtocol, commands, runName)
        hardwareRun = acquireRun(fullCfg, fullProtocol, commands, runName);
        rawRuns.(currentStage){end + 1, 1} = hardwareRun;
    end
end

function validate_motor_channels(cfg, outputIndices, actuatorIndices)
if numel(outputIndices) ~= numel(actuatorIndices) || isempty(actuatorIndices) || ...
        any(actuatorIndices > numel(cfg.actuators)) || ...
        numel(unique(actuatorIndices)) ~= numel(actuatorIndices) || ...
        any(outputIndices > numel(cfg.outputs)) || numel(unique(outputIndices)) ~= numel(outputIndices)
    error('MotorValidation:InvalidChannelPairs', ...
        'Choose one distinct velocity output per selected actuator; indices must be distinct and in range.');
end
limits = signals.ActuatorInput.configured_input_limits(cfg.actuators(actuatorIndices));
if any(limits ~= limits(1, :), 'all')
    error('MotorValidation:UnequalActuatorLimits', ...
        'Simultaneous motor validation requires equal actuator command limits.');
end
end

function cfg = channel_config(cfg, outputIndices, actuatorIndices, channel)
cfg.actuators = cfg.actuators(actuatorIndices(channel));
cfg.outputs = cfg.outputs(outputIndices(channel));
end

function results = run_stage(cfg, protocol, outputIndices, acquireRun, options, analyze)
% Acquire each experiment once, then analyze its paired output columns.
rawRuns = cell(0, 1);
channelResults = cell(1, numel(outputIndices));
for channel = 1:numel(outputIndices)
    runIndex = 0;
    channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
    channelProtocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        channelCfg.actuators, channelCfg.outputs);
    outputName = string(channelCfg.outputs.name);
    fprintf('\n%s Validating %s -> %s\n', options.Label, string(channelCfg.actuators.name), outputName);
    previousFigures = findall(groot, 'Type', 'figure');
    figureCleanup = onCleanup(@() label_new_figures(previousFigures, options.Label, outputName));
    channelResults{channel} = analyze(channelCfg, channelProtocol, @read_channel_run, channel);
    if runIndex ~= numel(rawRuns)
        error('MotorValidation:ExperimentCountMismatch', ...
            'Motor channels requested different experiment counts.');
    end
    clear figureCleanup;
end
results = [channelResults{:}];

    function rawRun = read_channel_run(~, ~, appliedInput, runName)
        runIndex = runIndex + 1;
        if channel == 1
            commands = zeros(numel(appliedInput), numel(cfg.actuators));
            commands(:, options.ActuatorIndices) = repmat(appliedInput(:), 1, numel(options.ActuatorIndices));
            commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, commands);
            hardwareRun = acquireRun(cfg, protocol, commands, runName);
            acquisition.RunValidator.validate_acquisition( ...
                hardwareRun, commands, protocol, cfg.mcu.sampleRateHz, runName);
            rawRuns{runIndex, 1} = hardwareRun;
        end
        if runIndex > numel(rawRuns) || ...
                ~isequal(rawRuns{runIndex}.u(:, options.ActuatorIndices(channel)), appliedInput(:))
            error('MotorValidation:SharedCommandMismatch', ...
                'Motor channels must request the same simultaneous experiment commands.');
        end
        rawRun = rawRuns{runIndex};
        % Preserve existing single-motor raw diagnostics as well as its primary
        % output. Multi-motor analyses receive only their paired scalar signals.
        if numel(cfg.actuators) > 1 || outputIndices(channel) ~= 1
            rawRun.u = rawRun.u(:, options.ActuatorIndices(channel));
            rawRun.y = rawRun.y(:, outputIndices(channel));
        end
    end
end

function label_new_figures(previousFigures, label, outputName)
if strlength(label) > 0
    outputName = label + ": " + outputName;
end
newFigures = setdiff(findall(groot, 'Type', 'figure'), previousFigures);
for figureHandle = newFigures.'
    figureHandle.Name = string(figureHandle.Name) + " [" + outputName + "]";
end
end

function result = run_system_dynamics(cfg, protocol, acquireRun)
planner = SystemDynamicsPlanner(DcMotorSystemDynamicsInputPolicy(), cfg, protocol);
acquirer = SystemDynamicsAcquisition(cfg, protocol, acquireRun);
analysis = SystemDynamicsAnalysis(cfg);
result = analysis.run_candidate(planner.run(), acquirer);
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
