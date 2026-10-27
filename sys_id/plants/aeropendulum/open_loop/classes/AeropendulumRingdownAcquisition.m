classdef AeropendulumRingdownAcquisition
    properties (Access = private)
        Config
        Protocol
        ArtifactPath
        AcquireRun
    end

    methods
        function obj = AeropendulumRingdownAcquisition(cfg, protocol, artifactPath, acquireRun)
        arguments
            cfg
            protocol
            artifactPath
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ArtifactPath = artifactPath;
        obj.AcquireRun = acquireRun;
        end

        function [rawRun, ringdown] = run(obj)
        % Capture continuous motor-off decay before evaluating convergence.
        cfg = obj.Config;
        protocol = obj.Protocol;
        artifactPath = obj.ArtifactPath;
        settings = cfg.identification.ringdown;
        fs = cfg.mcu.sampleRateHz;
        interval = settings.checkIntervalSeconds;
        maximumDuration = settings.maximumCaptureDurationSeconds;
        tolerance = 0.05;
        requiredStableChecks = 2;
        validateattributes(interval, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(maximumDuration, {'numeric'}, {'scalar', 'finite', '>', interval});
        validateattributes(tolerance, {'numeric'}, {'scalar', 'finite', 'positive', '<', 1});
        validateattributes(requiredStableChecks, {'numeric'}, {'scalar', 'integer', 'positive'});
        coastCount = round(settings.motorOffSettlingSeconds * fs);
        validateattributes(coastCount, {'numeric'}, {'scalar', 'integer', 'nonnegative'});
        checkCount = max(1, round(interval * fs));
        nextCheck = coastCount + checkCount;
        previousParameters = [];
        previousPeakCount = 0;
        stableChecks = 0;
        converged = false;
        motorOff = signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, signals.ActuatorInput.lower_limit(cfg.actuators));
        commands = repmat(motorOff, round(maximumDuration * fs), 1);
        fprintf('Motor-off ringdown: capturing %.1f s continuously before convergence analysis.\n', ...
            maximumDuration);
        rawRun = obj.AcquireRun(cfg, protocol, commands, "aeropendulum motor-off ringdown");
        save(artifactPath, 'rawRun', 'cfg', '-append');
        checkpoints = unique([nextCheck:checkCount:numel(rawRun.t), numel(rawRun.t)]);
        checkpoint = rawRun;
        for sampleCount = checkpoints
            checkpoint.t = rawRun.t(1:sampleCount, :);
            checkpoint.u = rawRun.u(1:sampleCount, :);
            checkpoint.y = rawRun.y(1:sampleCount, :);
            if check_progress(checkpoint)
                break
            end
        end
        if ~converged
            error('AeropendulumRingdown:NotConverged', ...
                'Decay estimates did not stabilize within the %.0f-second timeout. Capture saved to %s.', ...
                maximumDuration, artifactPath);
        end
        decay = trim_coast(checkpoint);
        ringdown = AeropendulumRingdownAnalysis.run(decay, fs);
        save(artifactPath, 'ringdown', '-append');

            function stop = check_progress(run)
                stop = converged;
                if numel(run.t) < nextCheck
                    return
                end
                nextCheck = numel(run.t) + checkCount;
                rawCheckpoint = run;
                save(artifactPath, 'rawCheckpoint', '-append');
                decay = trim_coast(run);
                acquisition.RunValidator.validate_output_sanity( ...
                    decay, "motor-off ringdown", cfg);
                try
                    estimate = AeropendulumRingdownAnalysis.run(decay, fs, Report=false);
                catch analysisError
                    expected = ["AeropendulumDropTest:InsufficientRingdownPeaks", ...
                        "AeropendulumDropTest:UnresolvedDecay", ...
                        "AeropendulumDropTest:NonDecayingRingdown", ...
                        "AeropendulumDropTest:InvalidDampedPeriod"];
                    if ~any(string(analysisError.identifier) == expected)
                        rethrow(analysisError);
                    end
                    stableChecks = 0;
                    previousParameters = [];
                    previousPeakCount = 0;
                    % fprintf('Ringdown %.1f s: collecting usable decay peaks.\n', numel(run.t) / fs);
                    return
                end
                parameters = [estimate.gravityGainEstimate, estimate.dampingEstimate];
                peakCount = height(estimate.peakTable);
                if peakCount > previousPeakCount && ~isempty(previousParameters) && ...
                        all(abs(parameters - previousParameters) ./ max(abs(previousParameters), eps) <= tolerance)
                    stableChecks = stableChecks + 1;
                else
                    stableChecks = 0;
                end
                previousParameters = parameters;
                previousPeakCount = peakCount;
                % fprintf('Ringdown %.1f s: gravity %.4f, damping %.4f; stable checks %d/%d.\n', ...
                %     numel(run.t) / fs, parameters(1), parameters(2), stableChecks, requiredStableChecks);
                converged = stableChecks >= requiredStableChecks;
                stop = converged;
            end

            function decay = trim_coast(run)
                decay = run;
                decay.t = run.t(coastCount+1:end, :);
                decay.u = run.u(coastCount+1:end, :);
                decay.y = run.y(coastCount+1:end, :);
            end
        end
    end
end
