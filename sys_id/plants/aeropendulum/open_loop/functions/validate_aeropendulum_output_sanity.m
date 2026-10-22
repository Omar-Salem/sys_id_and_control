function result = validate_aeropendulum_output_sanity(cfg, protocol, acquireRun)
% Increase ESC command by one full-scale percent until angle targets are reached.
arguments
    cfg struct
    protocol struct
    acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
end

targets = deg2rad([5, 10, 15]);
actuator = cfg.actuators;
baselineCommand = signals.ActuatorInput.lower_limit(actuator);
maximumCommand = signals.ActuatorInput.upper_limit(actuator);
commandIncrement = 0.01 * (actuator.fullScaleUpperLimit - actuator.fullScaleLowerLimit);
sampleRateHz = cfg.mcu.sampleRateHz;
preStepCount = round(SystemDynamicsPlanner.DefaultPreStepDurationSeconds * sampleRateHz);
holdCount = round(SystemDynamicsPlanner.DefaultStepDurationSeconds * sampleRateHz);
steadyCount = max(1, round(0.30 * holdCount));

baselineRun = capture(repmat(baselineCommand, preStepCount + holdCount, 1), ...
    "aeropendulum sanity baseline");
baselineSamples = double(baselineRun.y(end-steadyCount+1:end, 1));
baselineAngle = median(baselineSamples);
baselineNoiseSigma = 1.4826 * median(abs(baselineSamples - baselineAngle));
movementThreshold = max(deg2rad(cfg.validation.movementDiscovery.minimumMovementDegrees), ...
    cfg.validation.movementDiscovery.minimumResponseToNoiseRatio * baselineNoiseSigma);
plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
dataDirectory = fullfile(plantRoot, "data");
if ~isfolder(dataDirectory)
    mkdir(dataDirectory);
end
[cachedDeadzone, reusedArtifactPath] = load_confirmed_deadzone(dataDirectory, cfg);
startCommand = baselineCommand + commandIncrement;
if strlength(reusedArtifactPath) > 0
    % Recheck the last nonmoving command to retain a measured onset bracket.
    startCommand = max(startCommand, cachedDeadzone.LowerBoundUs);
    fprintf('Reusing deadzone from %s; staircase starts at %.0f us.\n', ...
        reusedArtifactPath, startCommand);
else
    fprintf('No matching confirmed deadzone found; starting from motor-off.\n');
end
timestamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss_SSS"));
artifactPath = fullfile(dataDirectory, "aeropendulum_deadzone_" + timestamp + ".mat");
fprintf('Hanging baseline pitch: %.5f rad.\n', baselineAngle);
rawRuns = {baselineRun};
commands = zeros(0, 1);
excursions = zeros(0, 1);
targetCommands = nan(size(targets));
targetExcursions = nan(size(targets));
nextTarget = 1;
deadzone = estimate_deadzone(commands, excursions, baselineCommand, movementThreshold);
persist_deadzone();
fprintf('Deadzone checkpoints: %s\n', artifactPath);
command = startCommand;
while command <= maximumCommand
    appliedInput = [repmat(baselineCommand, preStepCount, 1); ...
        repmat(command, holdCount, 1)];
    runName = string(sprintf('aeropendulum sanity step %.0f us', command));
    rawRun = capture(appliedInput, runName);
    rawRuns{end + 1, 1} = rawRun;
    steadyAngle = median(double(rawRun.y(end-steadyCount+1:end, 1)));
    excursion = baselineAngle - steadyAngle;
    commands(end + 1, 1) = command;
    excursions(end + 1, 1) = excursion;
    deadzone = estimate_deadzone(commands, excursions, baselineCommand, movementThreshold);
    persist_deadzone();
    fprintf('Sanity command %.0f us: pitch %.5f rad; baseline %.5f rad; excursion %.5f rad.\n', ...
        command, steadyAngle, baselineAngle, excursion);

    while nextTarget <= numel(targets) && excursion >= targets(nextTarget)
        targetCommands(nextTarget) = command;
        targetExcursions(nextTarget) = excursion;
        fprintf('Reached target %.5f rad at %.0f us.\n', targets(nextTarget), command);
        nextTarget = nextTarget + 1;
    end
    if nextTarget > numel(targets)
        break
    end
    command = command + commandIncrement;
end

if nextTarget <= numel(targets)
    error('AeropendulumSanity:TargetNotReached', ...
        'Target %.5f rad was not reached within the configured command limit of %.0f us.', ...
        targets(nextTarget), maximumCommand);
end
result = struct('Passed', true, 'BaselineAngleRadians', baselineAngle, ...
    'CommandIncrementUs', commandIncrement, 'CommandsUs', commands, ...
    'ExcursionsRadians', excursions, 'TargetAnglesRadians', targets, ...
    'TargetCommandsUs', targetCommands, 'TargetExcursionsRadians', targetExcursions, ...
    'RawRuns', {rawRuns}, 'Deadzone', deadzone, 'DeadzoneArtifactPath', artifactPath, ...
    'ReusedDeadzoneArtifactPath', reusedArtifactPath);

    function persist_deadzone()
        save(artifactPath, "cfg", "deadzone", "commands", "excursions", ...
            "baselineAngle", "baselineNoiseSigma", "rawRuns", "targets", ...
            "reusedArtifactPath", "cachedDeadzone");
    end

    function rawRun = capture(input, runName)
        input = signals.ActuatorInput.cast_actuator_input_values(actuator, input);
        rawRun = acquireRun(cfg, protocol, input, runName);
        acquisition.RunValidator.validate_acquisition( ...
            rawRun, input, protocol, sampleRateHz, runName);
        acquisition.RunValidator.validate_output_sanity( ...
            rawRun, runName, cfg.validation.outputSanity);
    end
end

function estimate = estimate_deadzone(commands, excursions, baselineCommand, threshold)
% Two consecutive moving plateaus confirm the rising-command breakaway estimate.
moving = excursions >= threshold;
confirmedIndex = find(moving(1:end-1) & moving(2:end), 1);
lastNonmoving = find(~moving, 1, 'last');
lowerBound = baselineCommand;
if ~isempty(lastNonmoving)
    lowerBound = commands(lastNonmoving);
end
upperBound = NaN;
confirmed = ~isempty(confirmedIndex);
if confirmed
    upperBound = commands(confirmedIndex);
    previousNonmoving = find(~moving(1:confirmedIndex-1), 1, 'last');
    lowerBound = baselineCommand;
    if ~isempty(previousNonmoving)
        lowerBound = commands(previousNonmoving);
    end
end
estimate = struct('Confirmed', confirmed, 'BaselineCommandUs', baselineCommand, ...
    'LowerBoundUs', lowerBound, 'BreakawayCommandUs', upperBound, ...
    'DeadzoneWidthUs', upperBound - baselineCommand, ...
    'MovementThresholdRadians', threshold, 'RequiredConsecutivePlateaus', 2, ...
    'Method', "Rising-command pendulum motion onset; no release/hysteresis estimate");
end

function [deadzone, artifactPath] = load_confirmed_deadzone(dataDirectory, cfg)
% Ignore partial or incompatible checkpoints and prefer the newest confirmed run.
deadzone = struct();
artifactPath = "";
files = dir(fullfile(dataDirectory, "aeropendulum_deadzone_*.mat"));
[~, order] = sort([files.datenum], 'descend');
for index = order
    candidatePath = fullfile(files(index).folder, files(index).name);
    try
        artifact = load(candidatePath, "cfg", "deadzone");
        if ~all(ismember(["cfg", "deadzone"], string(fieldnames(artifact)))) || ...
                ~isequaln(artifact.cfg, cfg)
            continue
        end
        candidate = artifact.deadzone;
        required = ["Confirmed", "LowerBoundUs", "BreakawayCommandUs", "BaselineCommandUs"];
        if ~isstruct(candidate) || ~isscalar(candidate) || ...
                ~all(ismember(required, string(fieldnames(candidate))))
            continue
        end
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        if ~isequal(candidate.Confirmed, true) || ...
                ~isscalar(candidate.LowerBoundUs) || ~isscalar(candidate.BreakawayCommandUs) || ...
                ~isfinite(candidate.LowerBoundUs) || ~isfinite(candidate.BreakawayCommandUs) || ...
                ~isequal(candidate.BaselineCommandUs, limits(1, 1)) || ...
                candidate.LowerBoundUs < limits(1, 1) || ...
                candidate.LowerBoundUs >= candidate.BreakawayCommandUs || ...
                candidate.BreakawayCommandUs > limits(1, 2)
            continue
        end
        deadzone = candidate;
        artifactPath = string(candidatePath);
        return
    catch loadError
        warning('AeropendulumSanity:UnreadableDeadzone', ...
            'Skipping deadzone checkpoint %s: %s', candidatePath, loadError.message);
    end
end
end
