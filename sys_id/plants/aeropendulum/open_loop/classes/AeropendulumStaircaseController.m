classdef AeropendulumStaircaseController < handle
    % Feedback-driven monotone command sequence, evaluated only on echoed samples.
    properties (SetAccess = private)
        DesiredCommand
        Stopped = false
        StopReason = ""
        Revision = 0
    end
    properties (Access = private)
        Config
        Settings
        Selection
        Purpose
        BaselineCommand
        StartCommand
        MaximumCommand
        Increment
        BaselineAngle = NaN
        NoiseSigma = NaN
        MovementThreshold = NaN
        ProcessedCount = 0
        LastAssessmentCount = 0
        PlateauStart = 0
        EntryAngle = NaN
        LastAngle = NaN
        MovingChecks = 0
        LastNonmovingCommand
        BreakawayCommand = NaN
        WorkJoules = 0
        InertiaMinimum
        TorqueCeilings
        Levels
        Commands = zeros(0, 1)
        Excursions = zeros(0, 1)
        Durations = zeros(0, 1)
        ObservedCount = 0
    end
    methods
        function obj = AeropendulumStaircaseController(cfg, protocol, map, purpose, startCommand)
            arguments
                cfg struct
                protocol struct
                map struct
                purpose (1, 1) string {mustBeMember(purpose, ["Sanity", "Deadzone"])}
                startCommand (1, 1) double = signals.ActuatorInput.lower_limit(cfg.actuators)
            end
            obj.Config = cfg;
            obj.Settings = cfg.staircase;
            validate_settings(obj.Settings);
            obj.Selection = AeropendulumStepSafety.select_step(cfg, map);
            obj.BaselineCommand = double(signals.ActuatorInput.lower_limit(cfg.actuators));
            obj.MaximumCommand = min(double(signals.ActuatorInput.upper_limit(cfg.actuators)), obj.Selection.CommandUs);
            obj.Increment = .01 * (cfg.actuators.fullScaleUpperLimit - cfg.actuators.fullScaleLowerLimit);
            obj.StartCommand = max(obj.BaselineCommand + obj.Increment, startCommand);
            if obj.StartCommand > obj.MaximumCommand
                error('AeropendulumStaircase:NoSafeIncrement', ...
                    'No staircase increment fits below the physics/thrust-map ceiling of %.0f us.', obj.MaximumCommand);
            end
            obj.Levels = (obj.StartCommand:obj.Increment:obj.MaximumCommand).';
            obj.TorqueCeilings = zeros(size(obj.Levels));
            angle = deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees);
            factor = cfg.rig.motorMomentArmMillimeters / 1000 * ...
                (1 + cfg.safeStep.thrustMapRelativeUncertainty);
            for index = 1:numel(obj.Levels)
                obj.TorqueCeilings(index) = AeropendulumStepSafety.maximum_work( ...
                    map, obj.BaselineCommand, obj.Levels(index), factor);
            end
            obj.InertiaMinimum = cfg.rig.massKg * ...
                (.9 * cfg.rig.centerOfMassArmEstimateMillimeters / 1000)^2;
            obj.Purpose = purpose;
            obj.DesiredCommand = obj.BaselineCommand;
            obj.LastNonmovingCommand = obj.BaselineCommand;
            count = numel(obj.Levels);
            obj.Commands = nan(count, 1);
            obj.Excursions = nan(count, 1);
            obj.Durations = nan(count, 1);
            % The complete firmware startup prime remains motor-off.
            obj.Settings.baselineSeconds = max(obj.Settings.baselineSeconds, ...
                max(protocol.initialCommandPrimeCount, protocol.preResponseCommandSampleCount) / cfg.mcu.sampleRateHz);
            if obj.Selection.MaximumAllowedMotorWorkJoules <= 0 || angle <= 0
                error('AeropendulumStaircase:InvalidEnergyBudget', 'A positive energy budget is required.');
            end
        end

        function observe(obj, rawRun)
            count = numel(rawRun.t);
            if obj.Stopped || count <= obj.ProcessedCount
                return
            end
            fs = obj.Config.mcu.sampleRateHz;
            angles = double(rawRun.y(:, 1));
            if any(~isfinite(rawRun.y(:)))
                obj.stop("InvalidOutput");
                return
            end
            firstNew = obj.ProcessedCount + 1;
            obj.ProcessedCount = count;
            if isnan(obj.BaselineAngle)
                if any(double(rawRun.u(:, 1)) ~= obj.BaselineCommand)
                    obj.stop("CommandEchoMismatch");
                    return
                end
                if count < ceil(obj.Settings.baselineSeconds * fs)
                    return
                end
                baseline = angles(1:count);
                obj.BaselineAngle = median(baseline);
                obj.NoiseSigma = 1.4826 * median(abs(baseline - obj.BaselineAngle));
                restTolerance = deg2rad(obj.Config.validation.movementDiscovery.maximumRestSpanDegrees);
                filtered = movmedian(baseline, max(1, round(.1 * fs)));
                if diff(prctile(filtered, [5 95])) > max(restTolerance, 6 * obj.NoiseSigma)
                    obj.stop("NotAtHangingRest");
                    return
                end
                obj.MovementThreshold = max( ...
                    deg2rad(obj.Config.validation.movementDiscovery.minimumMovementDegrees), ...
                    obj.Config.validation.movementDiscovery.minimumResponseToNoiseRatio * obj.NoiseSigma);
                obj.LastAngle = angles(end);
                obj.EntryAngle = obj.BaselineAngle;
                fprintf('Hanging baseline pitch: %.5f rad. Starting continuous %s staircase.\n', ...
                    obj.BaselineAngle, lower(obj.Purpose));
                if ~obj.energy_available(obj.TorqueCeilings(1))
                    obj.stop("EnergyLimit");
                    return
                end
                obj.DesiredCommand = obj.StartCommand;
                obj.Revision = obj.Revision + 1;
                return
            end
            echoed = double(rawRun.u(firstNew:end, 1));
            if any(echoed > obj.DesiredCommand | echoed < obj.BaselineCommand)
                obj.stop("CommandEchoMismatch");
                return
            end
            % Do not credit damping or negative work. Sensor noise makes this
            % sampled absolute-path work estimate more conservative.
            torque = obj.current_torque();
            increments = abs(diff([obj.LastAngle; angles(firstNew:end)]));
            obj.WorkJoules = obj.WorkJoules + torque * sum(increments);
            obj.LastAngle = angles(end);
            if ~obj.energy_available(torque)
                obj.stop("EnergyLimit");
                return
            end
            excursionLimit = deg2rad(obj.Config.safeStep.maximumExcursionFromHangingDegrees);
            excursions = obj.BaselineAngle - angles(firstNew:end);
            crossing = find(abs(excursions) >= excursionLimit | ...
                (obj.Purpose == "Sanity" & excursions >= pi/4), 1);
            if ~isempty(crossing)
                index = firstNew + crossing - 1;
                command = double(rawRun.u(index, 1));
                if obj.Purpose == "Sanity" && excursionLimit >= pi/4 && ...
                        excursions(crossing) >= pi/4 && command > obj.BaselineCommand
                    first = find(double(rawRun.u(1:index, 1)) ~= command, 1, 'last') + 1;
                    if isempty(first)
                        first = 1;
                    end
                    obj.record(command, excursions(crossing), (index-first+1)/fs, "target cutoff reached");
                    obj.stop("TargetReached");
                else
                    obj.stop("ExcursionLimit");
                end
                return
            end
            if obj.PlateauStart == 0
                relative = find(double(rawRun.u(firstNew:end, 1)) == obj.DesiredCommand, 1);
                if isempty(relative)
                    return
                end
                obj.PlateauStart = firstNew + relative - 1;
                obj.LastAssessmentCount = obj.PlateauStart - 1;
            end
            if any(double(rawRun.u(max(firstNew, obj.PlateauStart):end, 1)) ~= obj.DesiredCommand)
                obj.stop("CommandEchoMismatch");
                return
            end
            samples = count - obj.PlateauStart + 1;
            elapsed = samples / fs;
            if elapsed < obj.Settings.minimumHoldSeconds || ...
                    count - obj.LastAssessmentCount < round(obj.Settings.measurementWindowSeconds * fs)
                return
            end
            obj.LastAssessmentCount = count;
            windowCount = max(3, round(obj.Settings.measurementWindowSeconds * fs));
            recent = angles(max(obj.PlateauStart, count-windowCount+1):count);
            pitch = median(recent);
            excursion = obj.BaselineAngle - pitch;
            movedAtLevel = abs(pitch - obj.EntryAngle) >= obj.MovementThreshold;
            moving = excursion >= obj.MovementThreshold;
            if obj.Purpose == "Deadzone" && moving
                obj.MovingChecks = obj.MovingChecks + 1;
                if obj.MovingChecks >= 2
                    obj.BreakawayCommand = obj.DesiredCommand;
                    obj.record(obj.DesiredCommand, excursion, elapsed, "breakaway confirmed");
                    obj.stop("BreakawayConfirmed");
                    return
                end
                return
            end
            obj.MovingChecks = 0;
            plateau = angles(obj.PlateauStart:count);
            observedMotion = max(abs(prctile(plateau, [5 95]) - obj.EntryAngle)) >= obj.MovementThreshold;
            noResponse = ~movedAtLevel && ~moving && ~observedMotion;
            settleCount = max(windowCount, round(obj.Settings.settlingWindowSeconds * fs));
            tail = angles(max(obj.PlateauStart, count-settleCount+1):count);
            settled = numel(tail) >= settleCount && ...
                diff(prctile(tail, [5 95])) <= max(6 * obj.NoiseSigma, obj.MovementThreshold / 2);
            if noResponse || settled
                reason = "response settled";
                if noResponse
                    reason = "no tangible response; advancing";
                    obj.LastNonmovingCommand = obj.DesiredCommand;
                end
                obj.record(obj.DesiredCommand, excursion, elapsed, reason);
                next = obj.DesiredCommand + obj.Increment;
                if next > obj.MaximumCommand
                    obj.stop("CommandCeiling");
                    return
                end
                index = find(obj.Levels >= next, 1);
                if ~obj.energy_available(obj.TorqueCeilings(index))
                    obj.stop("EnergyLimit");
                    return
                end
                obj.DesiredCommand = next;
                obj.EntryAngle = pitch;
                obj.PlateauStart = 0;
            elseif elapsed >= obj.Settings.maximumHoldSeconds
                obj.record(obj.DesiredCommand, excursion, elapsed, "response still moving");
                obj.stop("ResponseNotSettled");
            end
        end

        function result = result(obj)
            count = obj.ObservedCount;
            result = struct('BaselineAngleRadians', obj.BaselineAngle, ...
                'BaselineNoiseSigmaRadians', obj.NoiseSigma, ...
                'MovementThresholdRadians', obj.MovementThreshold, ...
                'CommandsUs', obj.Commands(1:count), 'ExcursionsRadians', obj.Excursions(1:count), ...
                'PlateauDurationsSeconds', obj.Durations(1:count), 'StopReason', obj.StopReason, ...
                'CommandIncrementUs', obj.Increment, 'StepSelection', obj.Selection, ...
                'CumulativeMotorWorkJoules', obj.WorkJoules, ...
                'BreakawayConfirmed', ~isnan(obj.BreakawayCommand), ...
                'BreakawayCommandUs', obj.BreakawayCommand, 'LastNonmovingCommandUs', obj.LastNonmovingCommand);
        end
    end
    methods (Access = private)
        function torque = current_torque(obj)
            if obj.DesiredCommand == obj.BaselineCommand
                torque = 0;
            else
                index = find(obj.Levels >= obj.DesiredCommand, 1);
                torque = obj.TorqueCeilings(index);
            end
        end

        function allowed = energy_available(obj, torque)
            % Parallel-axis lower bound on inertia; reserve energy for queued
            % commands, telemetry delay and motor rundown before incrementing.
            speed = sqrt(2 * obj.WorkJoules / obj.InertiaMinimum);
            horizon = obj.Settings.commandLeadSeconds + obj.Settings.stopLatencyAllowanceSeconds;
            angle = speed * horizon + .5 * torque / obj.InertiaMinimum * horizon^2;
            allowed = obj.WorkJoules + torque * angle < obj.Selection.MaximumAllowedMotorWorkJoules;
        end

        function record(obj, command, excursion, duration, reason)
            obj.ObservedCount = obj.ObservedCount + 1;
            obj.Commands(obj.ObservedCount) = command;
            obj.Excursions(obj.ObservedCount) = excursion;
            obj.Durations(obj.ObservedCount) = duration;
            obj.Revision = obj.Revision + 1;
            fprintf('%s command %.0f us: pitch %.5f rad; excursion %.5f rad after %.2f s (%s).\n', ...
                obj.Purpose, command, obj.BaselineAngle-excursion, excursion, duration, reason);
        end

        function stop(obj, reason)
            obj.Stopped = true;
            obj.StopReason = reason;
            obj.DesiredCommand = obj.BaselineCommand;
            obj.Revision = obj.Revision + 1;
        end
    end
end

function validate_settings(settings)
fields = {'baselineSeconds', 'minimumHoldSeconds', 'maximumHoldSeconds', ...
    'measurementWindowSeconds', 'settlingWindowSeconds', 'commandLeadSeconds', ...
    'stopLatencyAllowanceSeconds', 'motorOffTailSeconds'};
for index = 1:numel(fields)
    validateattributes(settings.(fields{index}), {'numeric'}, {'scalar', 'finite', 'positive'});
end
if settings.minimumHoldSeconds < settings.measurementWindowSeconds || ...
        settings.maximumHoldSeconds < settings.minimumHoldSeconds
    error('AeropendulumStaircase:InvalidTiming', 'Observation windows must fit within the plateau hold limits.');
end
end
