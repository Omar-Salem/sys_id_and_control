classdef AeropendulumBaselineGuard < handle
    properties (Constant)
        ObservationSeconds = 2
    end
    properties (SetAccess = private)
        BaselineOutput = NaN
        BaselineNoiseSigma = NaN
    end

    properties (Access = private)
        AcquireRun
        Tolerance
        MaximumWaitSeconds
    end

    methods (Static)
        function [current,span,stable,atBaseline]=rest_status(output,baseline,tolerance)
        validateattributes(output,{'numeric'},{'vector','nonempty','finite'});
        current=median(output);
        span=diff(prctile(output,[5 95]));
        stable=span<=tolerance;
        atBaseline=isnan(baseline) || abs(current-baseline)<=tolerance;
        end
    end

    methods
        function obj = AeropendulumBaselineGuard(tolerance,maximumWaitSeconds,acquireRun)
            arguments
                tolerance (1,1) double
                maximumWaitSeconds (1,1) double
                acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
            end
            obj.AcquireRun = acquireRun;
            obj.Tolerance=tolerance;
            obj.MaximumWaitSeconds=maximumWaitSeconds;
        end

        function baseline = wait(obj, cfg, protocol)
            validateattributes(obj.MaximumWaitSeconds,{'numeric'},{'scalar','finite','>=',obj.ObservationSeconds});
            validateattributes(obj.Tolerance,{'numeric'},{'scalar','finite','positive'});
            validateattributes(cfg.mcu.sampleRateHz,{'numeric'},{'scalar','finite','positive'});
            tolerance=obj.Tolerance;
            units=config.SignalConfig.primary_output_units(cfg);
            count = max(2, round(obj.ObservationSeconds * cfg.mcu.sampleRateHz));
            motorOff = signals.ActuatorInput.lower_limit(cfg.actuators);
            input = signals.ActuatorInput.cast_actuator_input_values( ...
                cfg.actuators, repmat(motorOff, count, 1));

            maximumAttempts = floor(obj.MaximumWaitSeconds / obj.ObservationSeconds);
            waitTimer = tic;
            fprintf('Checking baseline rest: %.0f s motor-off captures; %.0f s elapsed-time limit.\n', ...
                obj.ObservationSeconds,obj.MaximumWaitSeconds);
            for attempt = 1:maximumAttempts
                if toc(waitTimer) >= obj.MaximumWaitSeconds
                    break
                end
                if attempt > 1
                    fprintf('Rest check %d/%d: acquiring filtered reset output...\n',attempt,maximumAttempts);
                end
                rawRun = obj.AcquireRun(cfg, protocol, input, ...
                    "baseline rest check");
                output = double(signals.RunData.primary_output(rawRun));
                [current,span,stable,atBaseline]=AeropendulumBaselineGuard.rest_status( ...
                    output,obj.BaselineOutput,tolerance);
                if toc(waitTimer) <= obj.MaximumWaitSeconds && stable && atBaseline
                    if isnan(obj.BaselineOutput)
                        obj.BaselineOutput = current;
                        obj.BaselineNoiseSigma=1.4826*mad(output,1);
                        fprintf('Baseline output: %s.\n',format_output(current,units));
                    end
                    baseline = obj.BaselineOutput;
                    return
                end
                offsetText = 'not established';
                if ~isnan(obj.BaselineOutput)
                    offset = current - obj.BaselineOutput;
                    offsetText = format_output(offset,units);
                end
                fprintf(['Rest check %d/%d, %.1f/%.0f s elapsed: output %s; ' ...
                    'span %s; baseline offset %s; limit %s. Stable=%d, at baseline=%d.\n'], ...
                    attempt,maximumAttempts,toc(waitTimer),obj.MaximumWaitSeconds, ...
                    format_output(current,units),format_output(span,units),offsetText, ...
                    format_output(tolerance,units),stable,atBaseline);
            end
            error('AeropendulumBaselineGuard:Timeout', ...
                'Baseline rest was not confirmed after %.1f seconds elapsed (limit %.0f seconds); motor remains off. Inspect the reported filtered span and baseline offset.', ...
                toc(waitTimer),obj.MaximumWaitSeconds);
        end

        function rawRun = acquire(obj, cfg, protocol, input, runName)
            obj.wait(cfg, protocol);
            rawRun = obj.AcquireRun(cfg, protocol, input, runName);
        end
    end
end

function text = format_output(value,units)
if string(units)=="rad"
    text=sprintf('%.3f° (%.5f rad)',rad2deg(value),value);
else
    text=sprintf('%.5g %s',value,string(units));
end
end
