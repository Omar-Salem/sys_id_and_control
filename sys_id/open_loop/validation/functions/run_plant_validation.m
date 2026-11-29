function result = run_plant_validation(cfg, outputIndices, policies, acquireRun, readInteractive, options)
% Validate explicit filtered response channels using shared stages and plant policies.
arguments
    cfg struct
    outputIndices (1,:) double {mustBeInteger,mustBePositive}
    policies struct
    acquireRun (1,1) function_handle
    readInteractive (1,1) function_handle
    options struct
end

validate_response_channels(cfg, outputIndices, options.ActuatorIndices);
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
rawRuns = struct('OutputSanity', {cell(0, 1)}, 'SystemDynamics', {cell(0, 1)}, ...
    'NoiseProfile', {cell(0, 1)}, 'Repeatability', {cell(0, 1)}, ...
    'PoweredRepeatability', {cell(0, 1)}, 'OutputRange', {cell(0, 1)});
result = struct('Protocol', protocol, ...
    'InputNames', {config.SignalConfig.input_names(cfg)}, ...
    'OutputNames', {config.SignalConfig.output_names(cfg)}, ...
    'ActuatorIndices', options.ActuatorIndices, 'ValidatedOutputIndices', outputIndices, ...
    'Label', options.Label, 'Passed', false, ...
    'Failure', struct('Identifier', "", 'Message', "", 'Stage', ""), ...
    'OutputSanity', [], 'SystemDynamics', [], 'SampleRateAudit', [], ...
    'NoiseProfile', [], 'Repeatability', [], 'PoweredRepeatability', [], ...
    'RepeatabilityFailures', struct('Stage',{},'Identifier',{},'Message',{},'QualificationRequired',{}), ...
    'OutputRange', [], 'RawRuns', rawRuns);
workflowTimer = tic;
try
    %% Stage 1: output sanity for each selected response.
    currentStage = "OutputSanity";
    result.OutputSanity = run_output_sanity(cfg, protocol, outputIndices, @capture_run, options, policies.OutputSanityDelta);

    %% Stage 2: fit each selected response to its configured actuator step.
    currentStage = "SystemDynamics";
    result.SystemDynamics = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg,channelProtocol,channel) plan_system_dynamics( ...
            channelCfg,channelProtocol,channel,policies.SystemDynamicsInput), ...
        @(channelCfg, channelProtocol, readRun, channel) ...
            run_system_dynamics(channelCfg, channelProtocol, readRun,policies.SystemDynamicsInput,policies.Fitter));

    %% Stage 3: sample-rate checks use each channel's own fitted dynamics.
    currentStage = "SampleRateAudit";
    audits = cell(1, numel(outputIndices));
    for channel = 1:numel(outputIndices)
        channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
        audit = SampleRateAudit(channelCfg, result.SystemDynamics(channel));
        audits{channel} = audit.run();
    end

    result.SampleRateAudit = [audits{:}];

    %% Stage 4: evaluate noise against each channel's fitted bandwidth.
    currentStage = "NoiseProfile";
    result.NoiseProfile = run_stage( ...
        cfg, protocol, outputIndices, @capture_run, options, ...
        @(channelCfg, channelProtocol, channel) plan(NoiseProfileAnalysis( ...
            policies.NoiseProfile, channelCfg, channelProtocol, result.SystemDynamics(channel), acquireRun)), ...
        @(channelCfg, channelProtocol, readRun, channel) run(NoiseProfileAnalysis( ...
            policies.NoiseProfile, channelCfg, channelProtocol, result.SystemDynamics(channel), readRun)));
    noiseFigures = containers.Map('KeyType', 'char', 'ValueType', 'any');
    for channel = 1:numel(outputIndices)
        previousFigures = findall(groot, 'Type', 'figure');
        noiseProfile = result.NoiseProfile(channel);
        labels = compose("Command %.4g %s", noiseProfile.Spectrum.InputLevels, ...
            string(cfg.actuators(options.ActuatorIndices(channel)).units));
        reporting.NoiseProfileReport.plot_dynamics_band(noiseProfile.Spectrum, labels, ...
            vertcat(noiseProfile.SegmentStats.Residual), result.SystemDynamics(channel), ...
            noiseProfile, string(cfg.outputs(outputIndices(channel)).units));
        organize_new_figures(previousFigures, options.Label, ...
            string(cfg.outputs(outputIndices(channel)).name), noiseFigures, channel, numel(outputIndices));
        NoiseProfileAnalysis.require_clean_signal(result.NoiseProfile(channel));
    end

    % Shared excitation covers the faster response; shared settling time allows
    % the slower response to settle before the next repeat or steady window.
    sharedDynamics = struct('BandwidthHz', max([result.SystemDynamics.BandwidthHz]), ...
        'SettlingTime', max([result.SystemDynamics.SettlingTime]));

    %% Stage 5: repeat two-tone commands within each motor's configured limits.
    firstRepeatabilityError = [];
    for profile = ["Repeatability", "PoweredRepeatability"]
        currentStage = profile;
        selectedPolicies = cell(1,numel(outputIndices));
        for channel = 1:numel(outputIndices)
            channelCfg = channel_config(cfg,outputIndices,options.ActuatorIndices,channel);
            if profile == "Repeatability"
                selectedPolicies{channel} = policies.Repeatability;
            else
                selectedPolicies{channel} = policies.PoweredRepeatability(channelCfg,result.OutputSanity(channel));
            end
        end
        if all(cellfun(@isempty,selectedPolicies)), continue; end
        assert(~any(cellfun(@isempty,selectedPolicies)), 'PlantValidation:ProfileMismatch', ...
            'All simultaneously selected channels must request the same repeatability profiles.');
        fprintf('%s qualification required: %d.\n',profile,policies.RepeatabilityRequired(profile));
        try
            reports = run_stage( ...
                cfg, protocol, outputIndices, @capture_run, options, ...
                @(channelCfg, channelProtocol, channel) plan(RepeatabilityAnalysis( ...
                    selectedPolicies{channel}, channelCfg, channelProtocol, sharedDynamics, acquireRun)), ...
                @(channelCfg, channelProtocol, readRun, channel) run(RepeatabilityAnalysis( ...
                    selectedPolicies{channel}, channelCfg, channelProtocol, sharedDynamics, readRun), ...
                    ResultObserver=@(partial) retain_repeatability(partial, channel)));
            for channel = 1:numel(reports)
                retain_repeatability(reports(channel), channel);
            end
        catch repeatabilityError
            if ~strcmp(repeatabilityError.identifier,'SYSID:RepeatabilityCriticalFailure')
                rethrow(repeatabilityError);
            end
            result.RepeatabilityFailures(end+1) = struct('Stage',profile, ...
                'Identifier',string(repeatabilityError.identifier),'Message',string(repeatabilityError.message), ...
                'QualificationRequired',policies.RepeatabilityRequired(profile));
            if policies.RepeatabilityRequired(profile) && isempty(firstRepeatabilityError)
                firstRepeatabilityError = repeatabilityError;
            elseif ~policies.RepeatabilityRequired(profile)
                fprintf('Diagnostic repeatability rejection retained; it does not gate qualification.\n');
            end
        end
    end
    if ~isempty(firstRepeatabilityError)
        requiredFailure = find([result.RepeatabilityFailures.QualificationRequired],1);
        currentStage = result.RepeatabilityFailures(requiredFailure).Stage;
        rethrow(firstRepeatabilityError);
    end

    %% Stage 6: measure each output range using the shared settling time.
    currentStage = "OutputRange";
    result.OutputRange = run_output_range( ...
        cfg,protocol,outputIndices,readInteractive,@retain_range_run,options, ...
        sharedDynamics,result.NoiseProfile,result.OutputSanity,policies.OutputRange);

    result.RawRuns = rawRuns;
    result.Passed = true;
    fprintf('\nPlant validation completed in %.2f seconds.\n', toc(workflowTimer));
catch validationError
    result.RawRuns = rawRuns;
    result.Failure = struct('Identifier', string(validationError.identifier), ...
        'Message', string(validationError.message), 'Stage', currentStage);
    fprintf('\nPlant validation failed at %s in %.2f seconds.\n', currentStage, toc(workflowTimer));
    if options.ThrowOnFailure
        rethrow(validationError);
    end
    fprintf('%s: %s\n', validationError.identifier, validationError.message);
end

    function hardwareRun = capture_run(fullCfg, fullProtocol, commands, runName)
        hardwareRun = acquireRun(fullCfg, fullProtocol, commands, runName);
        rawRuns.(currentStage){end + 1, 1} = hardwareRun;
        policies.ValidateCapture(hardwareRun,fullCfg,runName);
    end

    function retain_range_run(raw)
        rawRuns.(currentStage)={raw};
        policies.ValidateCapture(raw,cfg,currentStage);
    end

    function retain_repeatability(partial, channel)
        % The analysis publishes its report before a failed verdict throws.
        partial.QualificationRequired = policies.RepeatabilityRequired(currentStage);
        partial.CommandRange = [min(partial.ActiveInput),max(partial.ActiveInput)];
        if channel == 1
            result.(currentStage) = partial;
        else
            result.(currentStage)(channel) = partial;
        end
    end
end

function validate_response_channels(cfg, outputIndices, actuatorIndices)
if numel(outputIndices) ~= numel(actuatorIndices) || isempty(actuatorIndices) || ...
        any(actuatorIndices > numel(cfg.actuators)) || ...
        numel(unique(actuatorIndices)) ~= numel(actuatorIndices) || ...
        any(outputIndices > numel(cfg.outputs)) || numel(unique(outputIndices)) ~= numel(outputIndices) || ...
        any([cfg.outputs(outputIndices).signalRole]==config.OutputSignalRole.Diagnostic)
    error('PlantValidation:InvalidChannelPairs', ...
        'Choose one distinct filtered, non-diagnostic response output per selected actuator; indices must be distinct and in range.');
end
end

function cfg = channel_config(cfg, outputIndices, actuatorIndices, channel)
cfg.actuators = cfg.actuators(actuatorIndices(channel));
cfg.outputs = cfg.outputs(outputIndices(channel));
end

function results = run_output_sanity(cfg, protocol, outputIndices, acquireRun, options, deltaPolicy)
channelCount = numel(outputIndices);
analyses = cell(1, channelCount);
plans = cell(1, channelCount);
for channel = 1:channelCount
    channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
    analyses{channel} = OutputSanityAnalysis(channelCfg);
    plans{channel} = analyses{channel}.plan();
end
commands = zeros(numel(plans{1}.InputVector), numel(cfg.actuators));
fprintf('\n===================================================\n');
fprintf('    OUTPUT SANITY ACQUISITION\n');
fprintf('===================================================\n');
fprintf('MCU endpoint: %s:%d\n', acquisition.Firmware.describe_mcu_endpoint(cfg.mcu), cfg.mcu.port);
fprintf('Selected motors run simultaneously. Command levels for this test:\n');
for channel = 1:channelCount
    channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
    inputPlan = plans{channel};
    if numel(inputPlan.InputVector) ~= size(commands, 1)
        error('PlantValidation:ExperimentTimingMismatch', 'Motor experiments must have the same sample count.');
    end
    commands(:, options.ActuatorIndices(channel)) = inputPlan.InputVector;
    fprintf('  %s -> %s (%s):\n    %s\n', ...
        string(channelCfg.actuators.name), string(channelCfg.outputs.name), string(channelCfg.actuators.units), ...
        strjoin(compose('%.4g', inputPlan.InputLevels), ' -> '));
end
fprintf('Sample rate: %.2f Hz | Plateau duration: %.2f s | Steady window: final %.0f%%\n', ...
    cfg.mcu.sampleRateHz, plans{1}.PlateauDurationSeconds, 100 * plans{1}.SteadyWindowFraction);
fprintf('Acquiring...\n');
commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, commands);
hardwareRun = acquireRun(cfg, protocol, commands, "output sanity staircase");
acquisition.RunValidator.validate_acquisition(hardwareRun, commands, protocol, cfg.mcu.sampleRateHz, "output sanity staircase");
fprintf('Acquisition complete.\n');
channelResults = cell(1, channelCount);
groupedFigures = containers.Map('KeyType', 'char', 'ValueType', 'any');
for channel = 1:channelCount
    rawRun = hardwareRun;
    if numel(cfg.actuators) > 1 || outputIndices(channel) ~= 1
        rawRun.u = rawRun.u(:, options.ActuatorIndices(channel));
        rawRun.y = rawRun.y(:, outputIndices(channel));
    end
    previousFigures = findall(groot, 'Type', 'figure');
    figureCleanup = onCleanup(@() organize_new_figures(previousFigures, options.Label, ...
        string(cfg.outputs(outputIndices(channel)).name), groupedFigures, channel, channelCount));
    channelResults{channel} = analyses{channel}.analyze(rawRun, deltaPolicy);
    clear figureCleanup;
end
results = [channelResults{:}];
fprintf('\n===================================================\n');
fprintf('    OUTPUT SANITY RESULTS\n');
fprintf('===================================================\n');
rowNames = {'Status', 'Finite samples', 'Signal not stuck', 'Plausible sample delta', ...
    'Follows input', 'Gain', 'R squared', 'Steady noise band / response', 'Minimum steady coverage'};
comparison = strings(numel(rowNames), channelCount);
for channel = 1:channelCount
    result = results(channel);
    checks = result.Checks;
    metrics = result.Metrics;
    comparison(:, channel) = [string(reporting.StatusText.pass_fail(result.Passed)); ...
        compose('%d/%d', metrics.FiniteOutputCount, metrics.OutputSampleCount); ...
        string(reporting.StatusText.pass_fail(checks.SignalNotStuck)); ...
        string(reporting.StatusText.pass_fail(checks.DeltaPlausible)); ...
        string(reporting.StatusText.pass_fail(checks.ProportionalResponse)); ...
        compose('%.4g %s/%s', metrics.Gain, string(cfg.outputs(outputIndices(channel)).units), ...
            string(cfg.actuators(options.ActuatorIndices(channel)).units)); ...
        compose('%.3f', metrics.ResponseRSquared); ...
        compose('%.2f%%', 100 * metrics.SteadyNoiseBandRatio); ...
        compose('%.2f%%', 100 * metrics.MinimumSteadyThreeSigmaCoverage)];
end
disp(array2table(comparison, 'RowNames', rowNames, ...
    'VariableNames', cellstr(string({cfg.outputs(outputIndices).name}))));
failedChannel = find(~[results.Passed], 1);
if ~isempty(failedChannel)
    error('OutputSanity:ChecksFailed', '%s: %s -> %s (actuator %d, output %d): Output sanity failed. See comparison above.', ...
        options.Label, string(cfg.actuators(options.ActuatorIndices(failedChannel)).name), ...
        string(cfg.outputs(outputIndices(failedChannel)).name), ...
        options.ActuatorIndices(failedChannel), outputIndices(failedChannel));
end
end

function results = run_stage(cfg, protocol, outputIndices, acquireRun, options, planInput, analyze)
% Acquire each experiment once, then analyze its paired output columns.
rawRuns = cell(0, 1);
channelResults = cell(1, numel(outputIndices));
groupedFigures = containers.Map('KeyType', 'char', 'ValueType', 'any');
plannedInputs = cell(1, numel(outputIndices));
for channel = 1:numel(outputIndices)
    channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
    channelProtocol = acquisition.Firmware.build_firmware_protocol_contract(channelCfg.actuators, channelCfg.outputs);
    inputPlan = planInput(channelCfg, channelProtocol, channel);
    plannedInputs{channel} = inputPlan.InputVector(:);
end
if numel(unique(cellfun(@numel, plannedInputs))) ~= 1
    error('PlantValidation:ExperimentTimingMismatch', 'Motor experiments must have the same sample count.');
end
fprintf('\n%s Acquisition plan: all selected motors run together.\n', options.Label);
for channel = 1:numel(outputIndices)
    actuator = cfg.actuators(options.ActuatorIndices(channel));
    fprintf('  %s -> %s: planned command range %.4g to %.4g %s\n', ...
        string(actuator.name), string(cfg.outputs(outputIndices(channel)).name), ...
        min(plannedInputs{channel}), max(plannedInputs{channel}), string(actuator.units));
end
for channel = 1:numel(outputIndices)
    runIndex = 0;
    channelCfg = channel_config(cfg, outputIndices, options.ActuatorIndices, channel);
    channelProtocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        channelCfg.actuators, channelCfg.outputs);
    outputName = string(channelCfg.outputs.name);
    if channel == 1
        fprintf('\nAcquiring all selected motors; analyzing %s -> %s\n', ...
            string(channelCfg.actuators.name), outputName);
    else
        fprintf('\nAnalyzing recorded data: %s -> %s\n', string(channelCfg.actuators.name), outputName);
    end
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
        error('PlantValidation:ExperimentCountMismatch', ...
            'Motor channels requested different experiment counts.');
    end
    clear figureCleanup;
end
results = [channelResults{:}];

    function rawRun = read_channel_run(~, ~, appliedInput, runName)
        runIndex = runIndex + 1;
        if channel == 1
            commands = zeros(numel(appliedInput), numel(cfg.actuators));
            commands(:, options.ActuatorIndices) = [plannedInputs{:}];
            commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, commands);
            hardwareRun = acquireRun(cfg, protocol, commands, runName);
            acquisition.RunValidator.validate_acquisition( ...
                hardwareRun, commands, protocol, cfg.mcu.sampleRateHz, runName);
            rawRuns{runIndex, 1} = hardwareRun;
        end
        if runIndex > numel(rawRuns) || ...
                ~isequal(rawRuns{runIndex}.u(:, options.ActuatorIndices(channel)), appliedInput(:))
            error('PlantValidation:SharedCommandMismatch', ...
                'Requested motor commands must match that motor''s planned experiment.');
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

function results = run_output_range(cfg,protocol,outputIndices,readInteractive,retainRun,options,dynamics,noiseProfiles,sanity,rangePolicy)
channelCount=numel(outputIndices);
analyses=cell(1,channelCount);
plans=cell(1,channelCount);
for channel=1:channelCount
    channelCfg=channel_config(cfg,outputIndices,options.ActuatorIndices,channel);
    channelProtocol=acquisition.Firmware.build_firmware_protocol_contract(channelCfg.actuators,channelCfg.outputs);
    condition=rangePolicy.stop_condition(channelCfg);
    assert(~condition.Enabled,'OutputRange:StopConditionUnsupported', ...
        'Measured-settled output range requires a policy without an output-triggered stop.');
    analyses{channel}=OutputRangeAnalysis(rangePolicy,channelCfg,channelProtocol,dynamics,noiseProfiles(channel),sanity(channel));
    plans{channel}=analyses{channel}.plan();
end
levelCount=cellfun(@(plan)numel(plan.InputLevels),plans);
assert(all(levelCount==levelCount(1)),'PlantValidation:ExperimentCountMismatch', ...
    'Simultaneous output ranges must have the same command-level count.');
lead=protocol.commandChunkSampleCount;
prime=max([lead,protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]);
holdBudget=max(cellfun(@(plan)plan.MaximumHoldSampleCount,plans));
maximum=prime+levelCount(1)*(holdBudget+lead+1);
level=1;
current=zeros(1,numel(cfg.actuators));
for channel=1:channelCount
    current(options.ActuatorIndices(channel))=plans{channel}.InputLevels(level);
end
current=signals.ActuatorInput.cast_actuator_input_values(cfg.actuators,current);
previousCount=0;
completed=false;
timedOut=false;
failureDescription="";
fprintf('\nAdaptive continuous output range: %d levels; maximum observed hold %.3f s.\n', ...
    levelCount(1),holdBudget/cfg.mcu.sampleRateHz);
raw=readInteractive(cfg.mcu,protocol,current,maximum,lead,@command,@observe,@command, ...
    'measured-settled output range staircase',@(~,~) [],CloseOnStop=true);
retainRun(raw);
acquisition.RunValidator.validate_acquisition(raw,raw.requestedInput,protocol,cfg.mcu.sampleRateHz, ...
    'measured-settled output range staircase');
assert(~timedOut,'OutputRange:SettlingTimeout','%s',failureDescription);
assert(completed,'OutputRange:Incomplete','Acquisition ended before every command hold passed measured settling checks.');
channelResults=cell(1,channelCount);
groupedFigures=containers.Map('KeyType','char','ValueType','any');
for channel=1:channelCount
    projected=raw;
    projected.u=raw.u(:,options.ActuatorIndices(channel));
    projected.requestedInput=raw.requestedInput(:,options.ActuatorIndices(channel));
    projected.y=raw.y(:,outputIndices(channel));
    outputName=string(cfg.outputs(outputIndices(channel)).name);
    previousFigures=findall(groot,'Type','figure');
    figureCleanup=onCleanup(@() organize_new_figures( ...
        previousFigures,options.Label,outputName,groupedFigures,channel,channelCount));
    channelResults{channel}=analyses{channel}.analyze(projected);
    clear figureCleanup;
end
results=[channelResults{:}];

    function value=command(~)
        value=current;
    end

    function stop=observe(run)
        stop=false;
        n=numel(run.t);
        if n<=previousCount, return; end
        previousCount=n;
        retainRun(run);
        % Queued commands must be observed before assessing the next hold.
        if ~isequal(double(run.u(end,options.ActuatorIndices)),double(current(options.ActuatorIndices)))
            return
        end
        transition=find(any(diff(double(run.u(:,options.ActuatorIndices)),1,1)~=0,2),1,'last');
        first=1;
        if ~isempty(transition), first=transition+1; end
        settled=true;
        for selected=1:channelCount
            values=double(run.y(first:n,outputIndices(selected)));
            % Evaluate no later than the observed hold budget, even if a TCP
            % batch includes samples beyond its deadline.
            values=values(1:min(numel(values),plans{selected}.MaximumHoldSampleCount));
            check=analyses{selected}.assess_hold(values);
            settled=settled && check.Passed;
            if check.TimedOut
                timedOut=true;
                failureDescription=sprintf('%s at %.4g %s did not settle within the %.3f s recorded sanity hold.', ...
                    cfg.outputs(outputIndices(selected)).name,current(options.ActuatorIndices(selected)), ...
                    cfg.actuators(options.ActuatorIndices(selected)).units, ...
                    plans{selected}.MaximumHoldSampleCount/cfg.mcu.sampleRateHz);
                stop=true;
                return
            end
        end
        if ~settled, return; end
        fprintf('Output range level %d/%d settled after %.3f s.\n',level,levelCount(1),(n-first+1)/cfg.mcu.sampleRateHz);
        if level==levelCount(1)
            completed=true;
            stop=true;
            return
        end
        level=level+1;
        for selected=1:channelCount
            current(options.ActuatorIndices(selected))=plans{selected}.InputLevels(level);
        end
        current=signals.ActuatorInput.cast_actuator_input_values(cfg.actuators,current);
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
    legends = arrayfun(@(child) isa(child, 'matlab.graphics.illustration.Legend'), children);
    children = [children(~legends); children(legends)];
    for child = children.'
        child.Parent = motorPanel;
    end
    delete(sourceFigure);
end
end

function candidate = plan_system_dynamics(cfg, protocol, ~,inputPolicy)
planner = SystemDynamicsPlanner(inputPolicy, cfg, protocol);
inputPlan = planner.run();
candidate = inputPlan.Candidates(1);
end

function result = run_system_dynamics(cfg, protocol, acquireRun,inputPolicy,fitter)
planner = SystemDynamicsPlanner(inputPolicy, cfg, protocol);
acquirer = SystemDynamicsAcquisition(cfg, protocol, acquireRun);
analysis = SystemDynamicsAnalysis(cfg,@(dataset) fitter.run(dataset));
result = analysis.run_candidate(planner.run(), acquirer);
end
