function result = discover_aeropendulum_deadzone(cfg, protocol, thrustMap, acquireRun)
% Discover rising-command breakaway within the physics/thrust-map ceiling.
arguments
    cfg struct
    protocol struct
    thrustMap struct
    acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
end

actuator = cfg.actuators;
baselineCommand = signals.ActuatorInput.lower_limit(actuator);
% Derive the ceiling before any acquisition; a low PWM value is not evidence of safety.
stepSelection = select_aeropendulum_validation_step(cfg, thrustMap);
maximumCommand = min(signals.ActuatorInput.upper_limit(actuator), stepSelection.CommandUs);
commandIncrement = 0.01 * (actuator.fullScaleUpperLimit - actuator.fullScaleLowerLimit);
if baselineCommand + commandIncrement > maximumCommand
    error('AeropendulumSanity:NoSafeIncrement', ...
        'The first 1%% increment exceeds the physics/thrust-map ceiling of %.0f us.', maximumCommand);
end
fprintf('Deadzone physics/thrust-map ceiling: %.0f us.\n', maximumCommand);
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
if strlength(reusedArtifactPath) > 0 && cachedDeadzone.BreakawayCommandUs > maximumCommand
    fprintf('Cached breakaway exceeds the current physics ceiling; ignoring cached start.\n');
    cachedDeadzone = struct();
    reusedArtifactPath = "";
end
if strlength(reusedArtifactPath) > 0
    % Recheck the last nonmoving command to retain a measured onset bracket.
    startCommand = max(startCommand, cachedDeadzone.LowerBoundUs);
    fprintf('Reusing deadzone from %s; staircase starts at %.0f us.\n', ...
        reusedArtifactPath, startCommand);
else
    fprintf('No matching confirmed deadzone found; starting from motor-off.\n');
end
artifactPath = fullfile(dataDirectory, "aeropendulum_deadzone.mat");
fprintf('Hanging baseline pitch: %.5f rad.\n', baselineAngle);
rawRuns = {baselineRun};
commands = zeros(0, 1);
excursions = zeros(0, 1);
deadzone = estimate_deadzone(commands, excursions, baselineCommand, movementThreshold);
persist_deadzone();
fprintf('Deadzone checkpoints: %s\n', artifactPath);
command = startCommand;
while command <= maximumCommand
    input("Let the arm settle fully at hanging rest before the next bounded deadzone trial. Press Enter: ", "s");
    restRun = capture(repmat(baselineCommand, preStepCount + holdCount, 1), ...
        "aeropendulum sanity rest check");
    rawRuns{end + 1, 1} = restRun;
    restAngles = double(restRun.y(:, 1));
    rest = assess_aeropendulum_rest(restAngles(1:steadyCount), ...
        restAngles(end-steadyCount+1:end), sampleRateHz, ...
        cfg.validation.movementDiscovery.maximumRestSpanDegrees);
    offset = abs(median(restAngles(end-steadyCount+1:end)) - baselineAngle);
    if ~rest.IsAtRest || offset > rest.ThresholdRadians
        persist_deadzone();
        error('AeropendulumSanity:NotAtHangingRest', ...
            'The energy bound requires hanging rest; no powered trial was sent.');
    end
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
    fprintf('Deadzone command %.0f us: pitch %.5f rad; baseline %.5f rad; excursion %.5f rad.\n', ...
        command, steadyAngle, baselineAngle, excursion);

    if deadzone.Confirmed
        break
    end
    command = command + commandIncrement;
end

if ~deadzone.Confirmed
    error('AeropendulumDeadzone:NotFound', ...
        'No confirmed breakaway within the physics/thrust-map ceiling of %.0f us.', maximumCommand);
end
result = deadzone;
result.RawRuns = rawRuns;
result.ArtifactPath = artifactPath;
result.ReusedArtifactPath = reusedArtifactPath;
result.StepSelection = stepSelection;

    function persist_deadzone()
        save(artifactPath, "cfg", "deadzone", "commands", "excursions", ...
            "baselineAngle", "baselineNoiseSigma", "rawRuns", ...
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
files = dir(fullfile(dataDirectory, "aeropendulum_deadzone.mat"));
[~, order] = sort([files.datenum], 'descend');
for index = order
    candidatePath = fullfile(files(index).folder, files(index).name);
    try
        artifact = load(candidatePath, "cfg", "deadzone");
        if ~all(ismember(["cfg", "deadzone"], string(fieldnames(artifact)))) || ...
                ~isequaln(aeropendulum_deadzone_signature(artifact.cfg), ...
                    aeropendulum_deadzone_signature(cfg))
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
