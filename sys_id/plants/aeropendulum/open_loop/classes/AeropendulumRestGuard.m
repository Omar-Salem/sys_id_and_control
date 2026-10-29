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

            for attempt = 1:floor(movement.maximumRestWaitSeconds / 2)
                rawRun = obj.AcquireRun(cfg, protocol, input, ...
                    "aeropendulum hanging-rest check");
                pitch = double(signals.RunData.primary_output(rawRun));
                validateattributes(pitch, {'numeric'}, {'vector', 'nonempty', 'finite'});
                current = median(pitch);
                stable = diff(prctile(pitch, [5 95])) <= tolerance;
                atBaseline = isnan(obj.BaselineAngleRadians) || ...
                    abs(current - obj.BaselineAngleRadians) <= tolerance;
                if stable && atBaseline
                    if isnan(obj.BaselineAngleRadians)
                        obj.BaselineAngleRadians = current;
                        fprintf('Hanging baseline pitch: %.2f ° (%.5f rad).\n', rad2deg(current),current);
                    end
                    baseline = obj.BaselineAngleRadians;
                    return
                end
                if attempt == 1
                    fprintf('Waiting for hanging rest; checking motor-off pitch every 2 seconds.\n');
                end
            end
            error('AeropendulumRest:Timeout', ...
                'The arm did not settle at its hanging baseline within %.0f seconds; motor remains off.', ...
                movement.maximumRestWaitSeconds);
        end

        function rawRun = acquire(obj, cfg, protocol, input, runName)
            obj.wait(cfg, protocol);
            rawRun = obj.AcquireRun(cfg, protocol, input, runName);
        end
    end
end
