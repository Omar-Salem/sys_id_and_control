classdef AeropendulumRingdownAcquisition
    properties (Access = private)
        Config
        Protocol
        ArtifactPath
    end

    methods
        function obj = AeropendulumRingdownAcquisition(cfg, protocol, artifactPath)
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ArtifactPath = artifactPath;
        end

        function [rawRun, ringdown] = run(obj)
        % Observe continuous motor-off decay, checking parameter convergence periodically.
        cfg = obj.Config;
        protocol = obj.Protocol;
        artifactPath = obj.ArtifactPath;
        settings = cfg.ringdown;
        fs = cfg.mcu.sampleRateHz;
        interval = settings.checkIntervalSeconds;
        maximumDuration = settings.maximumCaptureDurationSeconds;
        tolerance = settings.parameterRelativeTolerance;
        requiredStableChecks = settings.requiredStableChecks;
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
        rawRun = acquisition.Firmware.read_interactive_hardware_run( ...
            cfg.mcu, protocol, motorOff, round(maximumDuration * fs), ...
            max(1, round(.1 * fs)), @(~) motorOff, @check_progress, ...
            @(~) repmat(motorOff, max(1, round(.1 * fs)), 1), "aeropendulum motor-off ringdown");
        save(artifactPath, 'rawRun', 'cfg', '-append');
        if ~converged
            error('AeropendulumRingdown:NotConverged', ...
                'Decay estimates did not stabilize within the %.0f-second timeout. Capture saved to %s.', ...
                maximumDuration, artifactPath);
        end
        decay = trim_coast(rawRun);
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
                    decay, "motor-off ringdown", cfg.validation.outputSanity);
                try
                    estimate = AeropendulumRingdownAnalysis.run(decay, fs, Report=false);
                catch analysisError
                    expected = ["AeropendulumDropTest:InsufficientRingdownPeaks", ...
                        "AeropendulumDropTest:NonDecayingRingdown", ...
                        "AeropendulumDropTest:InvalidDampedPeriod"];
                    if ~any(string(analysisError.identifier) == expected)
                        rethrow(analysisError);
                    end
                    stableChecks = 0;
                    previousParameters = [];
                    previousPeakCount = 0;
                    fprintf('Ringdown %.1f s: collecting usable decay peaks.\n', numel(run.t) / fs);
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
                fprintf('Ringdown %.1f s: gravity %.4f, damping %.4f; stable checks %d/%d.\n', ...
                    numel(run.t) / fs, parameters(1), parameters(2), stableChecks, requiredStableChecks);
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
