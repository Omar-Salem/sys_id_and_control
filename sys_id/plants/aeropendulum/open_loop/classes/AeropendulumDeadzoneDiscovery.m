classdef AeropendulumDeadzoneDiscovery
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        AcquireRun
    end

    methods
        function obj = AeropendulumDeadzoneDiscovery(cfg, protocol, thrustMap, acquireRun)
        arguments
            cfg struct
            protocol struct
            thrustMap struct
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ThrustMap = thrustMap;
        obj.AcquireRun = acquireRun;
        end

        function result = run(obj)
            cfg = obj.Config;
            plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            dataDirectory = fullfile(plantRoot, "data");
            if ~isfolder(dataDirectory)
                mkdir(dataDirectory);
            end
            [cachedDeadzone, reusedArtifactPath] = load_confirmed_deadzone(dataDirectory, cfg);
            baseline = double(signals.ActuatorInput.lower_limit(cfg.actuators));
            selection = AeropendulumStepSafety.select_step(cfg, obj.ThrustMap);
            startCommand = baseline;
            if strlength(reusedArtifactPath) > 0 && cachedDeadzone.BreakawayCommandUs <= selection.CommandUs
                startCommand = cachedDeadzone.LowerBoundUs;
                fprintf('Reusing deadzone bracket from %s; starting at %.0f us.\n', reusedArtifactPath, startCommand);
            else
                reusedArtifactPath = "";
            end
            artifactPath = fullfile(dataDirectory, "aeropendulum_deadzone.mat");
            acquirer = AeropendulumStaircaseAcquisition(cfg, obj.Protocol, obj.ThrustMap, obj.AcquireRun);
            progress = acquirer.run(startCommand);
            result = deadzone_result(progress, baseline);
            result.RawRuns = {progress.RawRun};
            result.ArtifactPath = artifactPath;
            result.ReusedArtifactPath = reusedArtifactPath;
            result.StepSelection = progress.StepSelection;
            deadzone = result;
            commands = progress.CommandsUs;
            excursions = progress.ExcursionsRadians;
            baselineAngle = progress.BaselineAngleRadians;
            rawRuns = result.RawRuns;
            deadzoneSignature = AeropendulumDeadzoneDiscovery.signature(cfg);
            save(artifactPath, "cfg", "deadzone", "commands", "excursions", ...
                "baselineAngle", "rawRuns", "reusedArtifactPath", "cachedDeadzone", "deadzoneSignature");
            fprintf('Saved deadzone capture to %s\n', artifactPath);
            if ~result.Confirmed
                error('AeropendulumDeadzone:NotFound', ...
                    'No confirmed movement was found up to the energy-bounded command of %.0f us.', ...
                    progress.StepSelection.CommandUs);
            end
        end
    end
    methods (Static)
        function signature = signature(cfg)
        % Settings that affect pendulum deadzone measurements.
        actuatorFields = {'name', 'units', 'dataType', 'fullScaleLowerLimit', ...
            'fullScaleUpperLimit', 'lowerLimit', 'upperLimit'};
        outputFields = {'name', 'units', 'signalType'};
        movement = cfg.validation.movementDiscovery;
        signature = struct('Staircase', struct( ...
            'BaselineSeconds', AeropendulumStaircaseAcquisition.BaselineDurationSeconds, ...
            'PlateauSeconds', AeropendulumStaircaseAcquisition.PlateauDurationSeconds, ...
            'MeasurementWindowSeconds', AeropendulumStaircaseAcquisition.MeasurementWindowSeconds, ...
            'MotorOffTailSeconds', AeropendulumStaircaseAcquisition.MotorOffTailSeconds), ...
            'Rig', struct('MassKg', cfg.rig.massKg, ...
                'CenterOfMassArmMillimeters', cfg.rig.centerOfMassArmEstimateMillimeters, ...
                'MotorMomentArmMillimeters', cfg.rig.motorMomentArmMillimeters), ...
            'SupplyVoltageVolts', cfg.power.supplyVoltageVolts, ...
            'SampleRateHz', cfg.mcu.sampleRateHz, ...
            'Actuators', select_fields(cfg.actuators, actuatorFields), ...
            'Outputs', select_fields(cfg.outputs, outputFields), ...
            'MinimumMovementDegrees', movement.minimumMovementDegrees, ...
            'MinimumResponseToNoiseRatio', movement.minimumResponseToNoiseRatio);
        end

    end
end

function estimate = deadzone_result(state, baseline)
index = find(all(state.WindowExcursionsRadians >= state.MovementThresholdRadians, 2), 1);
breakaway = NaN;
lower = baseline;
if ~isempty(index)
    breakaway = state.CommandsUs(index);
    quiet = all(abs(state.WindowExcursionsRadians(1:index-1, :)) < state.MovementThresholdRadians, 2);
    previous = find(quiet, 1, 'last');
    if ~isempty(previous)
        lower = state.CommandsUs(previous);
    end
end
estimate = struct('Confirmed', ~isempty(index), 'BaselineCommandUs', baseline, ...
    'LowerBoundUs', lower, 'BreakawayCommandUs', breakaway, ...
    'DeadzoneWidthUs', breakaway - baseline, ...
    'MovementThresholdRadians', state.MovementThresholdRadians, 'RequiredConsecutiveWindows', 2, ...
    'Method', "Fixed ascending-command deadzone discovery; two observed moving windows");
end

function [deadzone, artifactPath] = load_confirmed_deadzone(dataDirectory, cfg)
% Load the fixed checkpoint only when its measurement settings still match.
deadzone = struct();
artifactPath = "";
candidatePath = fullfile(dataDirectory, "aeropendulum_deadzone.mat");
if ~isfile(candidatePath)
    return
end
try
    artifact = load(candidatePath, "deadzone", "deadzoneSignature");
    if ~all(ismember(["deadzone", "deadzoneSignature"], string(fieldnames(artifact)))) || ...
            ~isequaln(artifact.deadzoneSignature, ...
                AeropendulumDeadzoneDiscovery.signature(cfg))
        return
    end
    candidate = artifact.deadzone;
    required = ["Confirmed", "LowerBoundUs", "BreakawayCommandUs", "BaselineCommandUs"];
    if ~isstruct(candidate) || ~isscalar(candidate) || ...
            ~all(ismember(required, string(fieldnames(candidate))))
        return
    end
    limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
    if ~isequal(candidate.Confirmed, true) || ...
            ~isscalar(candidate.LowerBoundUs) || ~isscalar(candidate.BreakawayCommandUs) || ...
            ~isfinite(candidate.LowerBoundUs) || ~isfinite(candidate.BreakawayCommandUs) || ...
            ~isequal(candidate.BaselineCommandUs, limits(1, 1)) || ...
            candidate.LowerBoundUs < limits(1, 1) || ...
            candidate.LowerBoundUs >= candidate.BreakawayCommandUs || ...
            candidate.BreakawayCommandUs > limits(1, 2)
        return
    end
    deadzone = candidate;
    artifactPath = string(candidatePath);
catch loadError
    warning('AeropendulumDeadzone:UnreadableDeadzone', ...
        'Skipping deadzone checkpoint %s: %s', candidatePath, loadError.message);
end
end

function selected = select_fields(values, names)
selected = orderfields(rmfield(values, setdiff(fieldnames(values), names)));
end
