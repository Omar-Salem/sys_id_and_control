classdef AeropendulumRestGuard < handle
    properties (SetAccess = private)
        BaselineAngleRadians = NaN
    end

    properties (Access = private)
        AcquireRun
    end

    methods
        function obj = AeropendulumRestGuard(acquireRun)
            arguments
                acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
            end
            obj.AcquireRun = acquireRun;
        end

        function baseline = wait(obj, cfg, protocol)
            movement = cfg.validation.movementDiscovery;
            validateattributes(movement.maximumRestWaitSeconds, {'numeric'}, ...
                {'scalar', 'finite', '>=', 2});
            validateattributes(movement.maximumRestSpanDegrees, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            validateattributes(cfg.mcu.sampleRateHz, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            tolerance = deg2rad(movement.maximumRestSpanDegrees);
            count = max(2, round(2 * cfg.mcu.sampleRateHz));
            motorOff = signals.ActuatorInput.lower_limit(cfg.actuators);
            input = signals.ActuatorInput.cast_actuator_input_values( ...
                cfg.actuators, repmat(motorOff, count, 1));

            maximumAttempts = floor(movement.maximumRestWaitSeconds / 2);
            waitTimer = tic;
            fprintf('Checking hanging rest: 2 s motor-off captures; %.0f s elapsed-time limit.\n', ...
                movement.maximumRestWaitSeconds);
            for attempt = 1:maximumAttempts
                if toc(waitTimer) >= movement.maximumRestWaitSeconds
                    break
                end
                if attempt > 1
                    fprintf('Rest check %d/%d: acquiring filtered motor-off pitch...\n',attempt,maximumAttempts);
                end
                rawRun = obj.AcquireRun(cfg, protocol, input, ...
                    "aeropendulum hanging-rest check");
                pitch = double(signals.RunData.primary_output(rawRun));
                validateattributes(pitch, {'numeric'}, {'vector', 'nonempty', 'finite'});
                current = median(pitch);
                span = diff(prctile(pitch, [5 95]));
                stable = span <= tolerance;
                atBaseline = isnan(obj.BaselineAngleRadians) || ...
                    abs(current - obj.BaselineAngleRadians) <= tolerance;
                if toc(waitTimer) <= movement.maximumRestWaitSeconds && stable && atBaseline
                    if isnan(obj.BaselineAngleRadians)
                        obj.BaselineAngleRadians = current;
                        fprintf('Hanging baseline pitch: %.2f ° (%.5f rad).\n', rad2deg(current),current);
                    end
                    baseline = obj.BaselineAngleRadians;
                    return
                end
                offsetText = 'not established';
                if ~isnan(obj.BaselineAngleRadians)
                    offset = current - obj.BaselineAngleRadians;
                    offsetText = sprintf('%+.3f° (%+.5f rad)',rad2deg(offset),offset);
                end
                fprintf(['Rest check %d/%d, %.1f/%.0f s elapsed: pitch %.2f° (%.5f rad); ' ...
                    'span %.3f° (%.5f rad); baseline offset %s; ' ...
                    'limit %.3f° (%.5f rad). Stable=%d, at baseline=%d.\n'], ...
                    attempt,maximumAttempts,toc(waitTimer),movement.maximumRestWaitSeconds, ...
                    rad2deg(current),current,rad2deg(span),span,offsetText, ...
                    rad2deg(tolerance),tolerance,stable,atBaseline);
            end
            error('AeropendulumRest:Timeout', ...
                'Hanging rest was not confirmed after %.1f seconds elapsed (limit %.0f seconds); motor remains off. Inspect the reported filtered span and baseline offset.', ...
                toc(waitTimer),movement.maximumRestWaitSeconds);
        end

        function rawRun = acquire(obj, cfg, protocol, input, runName)
            obj.wait(cfg, protocol);
            rawRun = obj.AcquireRun(cfg, protocol, input, runName);
        end
    end
end
