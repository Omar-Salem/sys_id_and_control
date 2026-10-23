classdef AeropendulumStaircaseAcquisition
    properties (Constant)
        BaselineDurationSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
        PlateauDurationSeconds = 0.4
        MeasurementWindowSeconds = 0.2
        MotorOffTailSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
    end
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        AcquireRun
    end

    methods
        function obj = AeropendulumStaircaseAcquisition(cfg, protocol, map, acquireRun)
            arguments
                cfg struct
                protocol struct
                map struct
                acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
            end
            obj.Config = cfg;
            obj.Protocol = protocol;
            obj.ThrustMap = map;
            obj.AcquireRun = acquireRun;
        end

        function result = run(obj, startCommandUs)
            arguments
                obj
                startCommandUs (1, 1) double = signals.ActuatorInput.lower_limit(obj.Config.actuators)
            end
            cfg = obj.Config;
            fs = cfg.mcu.sampleRateHz;
            selection = AeropendulumStepSafety.select_step(cfg, obj.ThrustMap);
            baseline = double(signals.ActuatorInput.lower_limit(cfg.actuators));
            increment = .01 * (cfg.actuators.fullScaleUpperLimit - cfg.actuators.fullScaleLowerLimit);
            first = min(selection.CommandUs, max(baseline + increment, startCommandUs));
            commands = unique([first:increment:selection.CommandUs, selection.CommandUs]).';
            commands = double(signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, commands));
            baselineCount = max(2, round(obj.BaselineDurationSeconds * fs));
            plateauCount = max(2, round(obj.PlateauDurationSeconds * fs));
            windowCount = max(1, round(obj.MeasurementWindowSeconds * fs));
            validateattributes(plateauCount, {'numeric'}, {'>=', 2 * windowCount});
            tailCount = max(1, round(obj.MotorOffTailSeconds * fs));
            powered = repelem(commands, plateauCount);
            input = [repmat(baseline, baselineCount, 1); powered(:); ...
                repmat(baseline, tailCount, 1)];
            input = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, input);
            fprintf('Staircase: %.0f to %.0f us; %.2f s per level; %.2f s total.\n', ...
                commands(1), commands(end), plateauCount/fs, numel(input)/fs);
            rawRun = obj.AcquireRun(cfg, obj.Protocol, input, "aeropendulum staircase");
            acquisition.RunValidator.validate_output_sanity(rawRun, ...
                "aeropendulum staircase", cfg.validation.outputSanity);

            pitch = double(rawRun.y(:, 1));
            rest = pitch(1:baselineCount);
            baselineAngle = median(rest);
            noiseSigma = 1.4826 * mad(rest, 1);
            movement = cfg.validation.movementDiscovery;
            if diff(prctile(rest, [5 95])) > max(deg2rad(movement.maximumRestSpanDegrees), 6 * noiseSigma)
                error('AeropendulumStaircase:NotAtHangingRest', 'The initial motor-off baseline is not stable.');
            end
            threshold = max(deg2rad(movement.minimumMovementDegrees), ...
                movement.minimumResponseToNoiseRatio * noiseSigma);
            ends = baselineCount + (1:numel(commands)).' * plateauCount;
            starts = ends - plateauCount + 1;
            windows = zeros(numel(commands), 2);
            for index = 1:numel(commands)
                last = ends(index);
                windows(index, 1) = baselineAngle - median(pitch(last-2*windowCount+1:last-windowCount));
                windows(index, 2) = baselineAngle - median(pitch(last-windowCount+1:last));
                fprintf('Staircase command %.0f us: pitch %.5f rad; excursion %.5f rad.\n', ...
                    commands(index), baselineAngle-windows(index, 2), windows(index, 2));
            end
            result = struct('CommandsUs', commands, 'ExcursionsRadians', windows(:, 2), ...
                'WindowExcursionsRadians', windows, 'BaselineAngleRadians', baselineAngle, ...
                'BaselineNoiseSigmaRadians', noiseSigma, 'MovementThresholdRadians', threshold, ...
                'PlateauStarts', starts, 'PlateauEnds', ends, 'StepSelection', selection, ...
                'InputVector', input, 'RawRun', rawRun);
        end
    end
end
