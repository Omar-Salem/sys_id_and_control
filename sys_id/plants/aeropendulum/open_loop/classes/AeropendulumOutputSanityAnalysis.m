classdef AeropendulumOutputSanityAnalysis
    properties (Constant)
        BaselineDurationSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
        PlateauDurationSeconds = 0.4
        MeasurementWindowSeconds = 0.2
        MotorOffTailSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
    end
    properties (Access = private)
        Config
        Protocol
        StepCommandUs
        AcquireRun
    end

    methods
        function obj = AeropendulumOutputSanityAnalysis(cfg, protocol, stepCommandUs, acquireRun)
        arguments
            cfg struct
            protocol struct
            stepCommandUs (1,1) double
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.StepCommandUs = stepCommandUs;
        obj.AcquireRun = acquireRun;
        end

        function result = run(obj)
            result = obj.capture();
            result.Checks = struct( ...
                'ResponseObserved', max(result.ExcursionsRadians) >= result.MovementThresholdRadians, ...
                'CorrectDirection', min(result.ExcursionsRadians) >= -result.MovementThresholdRadians);
            result.Passed = all(structfun(@(passed) passed, result.Checks));
            result.RawRuns = {result.RawRun};
            if ~result.Passed
                disp(result.Checks);
                error('AeropendulumSanity:ChecksFailed', ...
                    'Output sanity failed. Check the baseline-relative response and direction.');
            end
        end
        function result = capture(obj, startCommandUs)
            arguments
                obj
                startCommandUs (1, 1) double = signals.ActuatorInput.lower_limit(obj.Config.actuators)
            end
            cfg = obj.Config;
            fs = cfg.mcu.sampleRateHz;
            stepCommandUs = obj.StepCommandUs;
            limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
            assert(isequal(size(limits),[1 2]) && isscalar(stepCommandUs) && ...
                isfinite(stepCommandUs) && stepCommandUs>limits(1) && stepCommandUs<=limits(2), ...
                'AeropendulumStep:InvalidStepCommand','Staircase ceiling must be within configured actuator limits.');
            baseline = double(signals.ActuatorInput.lower_limit(cfg.actuators));
            increment = .01 * (cfg.actuators.fullScaleUpperLimit - cfg.actuators.fullScaleLowerLimit);
            first = min(stepCommandUs, max(baseline + increment, startCommandUs));
            commands = unique([first:increment:stepCommandUs, stepCommandUs]).';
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
                "aeropendulum staircase", cfg);

            pitch = double(signals.RunData.primary_output(rawRun));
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
            end
            result = struct('CommandsUs', commands, 'ExcursionsRadians', windows(:, 2), ...
                'WindowExcursionsRadians', windows, 'BaselineAngleRadians', baselineAngle, ...
                'BaselineNoiseSigmaRadians', noiseSigma, 'MovementThresholdRadians', threshold, ...
                'PlateauStarts', starts, 'PlateauEnds', ends, 'StepCommandUs', stepCommandUs, ...
                'InputVector', input, 'RawRun', rawRun);
        end
    end
end
