classdef AeropendulumDeadzoneDiscovery
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        StreamRun
    end

    methods
        function obj = AeropendulumDeadzoneDiscovery(cfg, protocol, thrustMap, streamRun)
        arguments
            cfg struct
            protocol struct
            thrustMap struct
            streamRun (1, 1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ThrustMap = thrustMap;
        obj.StreamRun = streamRun;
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
                fprintf('Reusing breakaway bracket from %s; starting at %.0f us.\n', reusedArtifactPath, startCommand);
            else
                reusedArtifactPath = "";
            end
            artifactPath = fullfile(dataDirectory, "aeropendulum_deadzone.mat");
            fprintf('Deadzone checkpoints: %s\n', artifactPath);
            acquisition = AeropendulumStaircaseAcquisition(cfg, obj.Protocol, obj.ThrustMap, obj.StreamRun);
            progress = acquisition.run("Deadzone", StartCommandUs=startCommand, OnProgress=@checkpoint);
            result = deadzone_result(progress, baseline);
            result.RawRuns = {progress.RawRun};
            result.ArtifactPath = artifactPath;
            result.ReusedArtifactPath = reusedArtifactPath;
            result.StepSelection = progress.StepSelection;
            if ~result.Confirmed
                error('AeropendulumDeadzone:NotFound', ...
                    'Continuous breakaway staircase stopped at %s without confirmed movement.', progress.StopReason);
            end

            function checkpoint(state, rawRun)
                deadzone = deadzone_result(state, baseline);
                commands = state.CommandsUs;
                excursions = state.ExcursionsRadians;
                baselineAngle = state.BaselineAngleRadians;
                rawRuns = {rawRun};
                save(artifactPath, "cfg", "deadzone", "commands", "excursions", ...
                    "baselineAngle", "rawRuns", "reusedArtifactPath", "cachedDeadzone");
            end
        end
    end
    methods (Static)
        function signature = signature(cfg)
        % Settings that affect pendulum breakaway measurements.
        actuatorFields = {'name', 'units', 'dataType', 'fullScaleLowerLimit', ...
            'fullScaleUpperLimit', 'lowerLimit', 'upperLimit'};
        outputFields = {'name', 'units', 'signalType'};
        movement = cfg.validation.movementDiscovery;
        signature = struct('Staircase', cfg.staircase, ...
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
estimate = struct('Confirmed', state.BreakawayConfirmed, 'BaselineCommandUs', baseline, ...
    'LowerBoundUs', state.LastNonmovingCommandUs, 'BreakawayCommandUs', state.BreakawayCommandUs, ...
    'DeadzoneWidthUs', state.BreakawayCommandUs - baseline, ...
    'MovementThresholdRadians', state.MovementThresholdRadians, 'RequiredConsecutiveWindows', 2, ...
    'StopReason', state.StopReason, 'Method', "Continuous ascending-command breakaway; two observed moving windows");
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
    artifact = load(candidatePath, "cfg", "deadzone");
    if ~all(ismember(["cfg", "deadzone"], string(fieldnames(artifact)))) || ...
            ~any(string(fieldnames(artifact.cfg)) == "staircase") || ...
            ~isequaln(AeropendulumDeadzoneDiscovery.signature(artifact.cfg), ...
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
