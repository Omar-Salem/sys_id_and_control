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
    'OutputSanity', [], 'SystemDynamics', [], 'SampleRateAudit', [], ...
    'NoiseProfile', [], 'Repeatability', [], 'OutputRange', [], 'RawRuns', rawRuns);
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

    %% Stage 3: sample-rate checks use each wheel's own fitted dynamics.
    currentStage = "SampleRateAudit";
    audits = cell(1, numel(outputIndices));
    for channel = 1:numel(outputIndices)
        channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
        audit = SampleRateAudit(channelCfg, result.SystemDynamics(channel));
        audits{channel} = audit.run();
    end

    result.SampleRateAudit = [audits{:}];

    %% Stage 4: evaluate noise against each wheel's fitted bandwidth.
    currentStage = "NoiseProfile";
    result.NoiseProfile = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, readRun, channel) run(NoiseProfileAnalysis( ...
            DcMotorNoiseProfilePolicy(), channelCfg, channelProtocol, result.SystemDynamics(channel), readRun)));
    noiseFigures = containers.Map('KeyType', 'char', 'ValueType', 'any');
    for channel = 1:numel(outputIndices)
        previousFigures = findall(groot, 'Type', 'figure');
        noiseProfile = result.NoiseProfile(channel);
        labels = compose("Command %.4g %s", noiseProfile.Spectrum.InputLevels, ...
            string(cfg.actuators(options.ActuatorIndices(channel)).units));
        NoiseProfileAnalysis.plot_dynamics_band(noiseProfile.Spectrum, labels, ...
            vertcat(noiseProfile.SegmentStats.Residual), result.SystemDynamics(channel), ...
            noiseProfile, string(cfg.outputs(outputIndices(channel)).units));
        organize_new_figures(previousFigures, options.Label, ...
            string(cfg.outputs(outputIndices(channel)).name), noiseFigures, channel, numel(outputIndices));
        NoiseProfileAnalysis.require_clean_signal(result.NoiseProfile(channel));
    end

    % Shared excitation covers the faster wheel; shared settling time allows
    % the slower wheel to settle before the next repeat or steady window.
    sharedDynamics = struct('BandwidthHz', max([result.SystemDynamics.BandwidthHz]), ...
        'SettlingTime', max([result.SystemDynamics.SettlingTime]));

    %% Stage 5: repeat the same two-tone command on the selected motors.
    currentStage = "Repeatability";
    result.Repeatability = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, readRun, channel) run(RepeatabilityAnalysis( ...
            TwoToneRepeatabilityPolicy(), channelCfg, channelProtocol, sharedDynamics, readRun)));

    %% Stage 6: measure each output range using the shared settling time.
    currentStage = "OutputRange";
    result.OutputRange = run_output_range( ...
        cfg, protocol, outputIndices, @capture_run, options, sharedDynamics);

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
        any(outputIndices > numel(cfg.outputs)) || numel(unique(outputIndices)) ~= numel(outputIndices) || ...
        any(~ismember(outputIndices, config.SignalConfig.operational_output_indices(cfg)))
    error('MotorValidation:InvalidChannelPairs', ...
        'Choose one distinct operational velocity output per selected actuator; indices must be distinct and in range.');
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
groupedFigures = containers.Map('KeyType', 'char', 'ValueType', 'any');
for channel = 1:numel(outputIndices)
    runIndex = 0;
    channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
    channelProtocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        channelCfg.actuators, channelCfg.outputs);
    outputName = string(channelCfg.outputs.name);
    fprintf('\n%s Validating %s -> %s\n', options.Label, string(channelCfg.actuators.name), outputName);
    previousFigures = findall(groot, 'Type', 'figure');
    figureCleanup = onCleanup(@() organize_new_figures( ...
        previousFigures, options.Label, outputName, groupedFigures, channel, numel(outputIndices)));
    try
        channelResults{channel} = analyze(channelCfg, channelProtocol, @read_channel_run, channel);
    catch channelError
        context = sprintf("%s -> %s (actuator %d, output %d)", ...
            channelCfg.actuators.name, outputName, ...
            options.ActuatorIndices(channel), outputIndices(channel));
        if strlength(options.Label) > 0
            context = options.Label + ": " + context;
        end
        contextualError = MException(channelError.identifier, '%s: %s', context, channelError.message);
        contextualError = addCause(contextualError, channelError);
        throw(contextualError);
    end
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

function results = run_output_range(cfg, protocol, outputIndices, acquireRun, options, dynamics)
channelCount = numel(outputIndices);
fullRuns = cell(0, 1);
firstCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, 1);
firstProtocol = acquisition.Firmware.build_firmware_protocol_contract(firstCfg.actuators, firstCfg.outputs);
analysis = OutputRangeAnalysis(DcMotorOutputRangePolicy(), firstCfg, firstProtocol, dynamics, @capture);
fprintf('\n%s Acquiring output range for all selected motors simultaneously.\n', options.Label);
acquiredData = analysis.acquire();
channelResults = cell(1, channelCount);
groupedFigures = containers.Map('KeyType', 'char', 'ValueType', 'any');
for channel = 1:channelCount
    channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
    channelProtocol = acquisition.Firmware.build_firmware_protocol_contract(channelCfg.actuators, channelCfg.outputs);
    channelData = acquiredData;
    for runIndex = 1:numel(fullRuns)
        rawRun = fullRuns{runIndex};
        if numel(cfg.actuators) > 1 || outputIndices(channel) ~= 1
            rawRun.u = rawRun.u(:, options.ActuatorIndices(channel));
            rawRun.y = rawRun.y(:, outputIndices(channel));
        end
        channelData.RawRuns{runIndex} = rawRun;
    end
    outputSegments = cellfun(@signals.RunData.primary_output, channelData.RawRuns, 'UniformOutput', false);
    channelData.MeasuredOutput = vertcat(outputSegments{:});
    outputName = string(channelCfg.outputs.name);
    fprintf('\n%s Output range results: %s -> %s\n', ...
        options.Label, string(channelCfg.actuators.name), outputName);
    previousFigures = findall(groot, 'Type', 'figure');
    figureCleanup = onCleanup(@() organize_new_figures( ...
        previousFigures, options.Label, outputName, groupedFigures, channel, channelCount));
    analysis = OutputRangeAnalysis(DcMotorOutputRangePolicy(), channelCfg, channelProtocol, dynamics, acquireRun);
    channelResults{channel} = analysis.analyze(channelData);
    clear figureCleanup;
end
results = [channelResults{:}];

    function rawRun = capture(~, ~, appliedInput, runName)
        commands = zeros(numel(appliedInput), numel(cfg.actuators));
        commands(:, options.ActuatorIndices) = repmat(appliedInput(:), 1, channelCount);
        commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, commands);
        rawRun = acquireRun(cfg, protocol, commands, runName);
        acquisition.RunValidator.validate_acquisition(rawRun, commands, protocol, cfg.mcu.sampleRateHz, runName);
        fullRuns{end + 1, 1} = rawRun;
        if numel(cfg.actuators) > 1 || outputIndices(1) ~= 1
            rawRun.u = rawRun.u(:, options.ActuatorIndices(1));
            rawRun.y = rawRun.y(:, outputIndices(1));
        end
    end
end

function organize_new_figures(previousFigures, label, outputName, groupedFigures, channel, channelCount)
newFigures = setdiff(findall(groot, 'Type', 'figure'), previousFigures);
for sourceFigure = newFigures.'
    if channelCount == 1
        channelLabel = outputName;
        if strlength(label) > 0
            channelLabel = label + ": " + outputName;
        end
        sourceFigure.Name = string(sourceFigure.Name) + " [" + channelLabel + "]";
        continue
    end

    plotName = sourceFigure.Name;
    if ~isKey(groupedFigures, plotName)
        figureName = string(plotName);
        if strlength(label) > 0
            figureName = figureName + " [" + label + "]";
        end
        groupedFigures(plotName) = figure('Name', figureName, 'NumberTitle', 'off');
    end
    groupedFigure = groupedFigures(plotName);
    motorPanel = uipanel(groupedFigure, 'Title', outputName, ...
        'Units', 'normalized', 'Position', [(channel - 1) / channelCount, 0, 1 / channelCount, 1]);
    children = sourceFigure.Children;
    for child = children.'
        child.Parent = motorPanel;
    end
    delete(sourceFigure);
end
end

function result = run_system_dynamics(cfg, protocol, acquireRun)
planner = SystemDynamicsPlanner(DcMotorSystemDynamicsInputPolicy(), cfg, protocol);
acquirer = SystemDynamicsAcquisition(cfg, protocol, acquireRun);
analysis = SystemDynamicsAnalysis(cfg);
result = analysis.run_candidate(planner.run(), acquirer);
end
