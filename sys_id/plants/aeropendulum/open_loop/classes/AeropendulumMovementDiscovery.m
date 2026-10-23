classdef AeropendulumMovementDiscovery
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        CommandCeiling
        OutputPath
    end

    methods
        function obj = AeropendulumMovementDiscovery(cfg, protocol, map, ceiling, outputPath)
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ThrustMap = map;
        obj.CommandCeiling = ceiling;
        obj.OutputPath = outputPath;
        end

        function discovery = run(obj)
        % Independent brief pulses, ascending from the first measured nonzero thrust.
        cfg = obj.Config;
        protocol = obj.Protocol;
        map = obj.ThrustMap;
        ceiling = obj.CommandCeiling;
        outputPath = obj.OutputPath;
        s = cfg.validation.movementDiscovery;
        validateattributes(s.pulseSeconds, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(s.commandIncrementUs, {'numeric'}, {'scalar','integer','positive'});
        validateattributes(s.prePulseSeconds, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(s.recoverySeconds, {'numeric'}, {'scalar','finite','>',1});
        validateattributes(s.minimumMovementDegrees, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(s.maximumRestSpanDegrees, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(s.maximumExcursionDegrees, {'numeric'}, ...
            {'scalar','finite','>',s.minimumMovementDegrees,'<=',cfg.safeStep.maximumExcursionFromHangingDegrees});
        fs = double(cfg.mcu.sampleRateHz);
        if round(s.prePulseSeconds*fs) < max( ...
                protocol.initialCommandPrimeCount, protocol.preResponseCommandSampleCount)
            error('MovementDiscovery:ShortBaseline', 'Motor-off baseline must cover the startup prime.');
        end
        baseline = double(signals.ActuatorInput.lower_limit(cfg.actuators));
        knots = ceil(map.breaks(:));
        thrust = ppval(map, knots) - ppval(map, baseline);
        knots = knots(knots > baseline & knots <= ceiling & thrust(:) > 0);
        if isempty(knots)
            error('MovementDiscovery:NoStartingCommand', 'No calibrated nonzero thrust below the command ceiling.');
        end
        validateattributes(s.minimumIdentificationResponseDegrees, {'numeric'}, ...
            {'scalar','finite','>',s.minimumMovementDegrees,'<',s.maximumExcursionDegrees});
        validateattributes(s.confirmationPulseCount, {'numeric'}, {'scalar','integer','>=',2});
        validateattributes(s.minimumResponseToNoiseRatio, {'numeric'}, {'scalar','finite','>=',9});
        validateattributes(s.responseWindowSeconds, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(s.startCommandUs, {'numeric'}, {'scalar','integer','finite','>=',baseline});
        commands = max(min(knots), s.startCommandUs):s.commandIncrementUs:ceiling;
        qualifiedCount = 0;
        discovery = struct('CommandUs', NaN, 'Trials', {{}}, 'Assessments', {{}}, 'RestAssessments', {{}});
        commandIndex = 1;
        while commandIndex <= numel(commands)
            command = commands(commandIndex);
            fprintf("Brief trial: %.0f us for %.2f s; confirmation %d/%d.\n", ...
                command, s.pulseSeconds, qualifiedCount+1, s.confirmationPulseCount);
            rawRun = acquire_pulse(command);
            discovery.Trials{end + 1} = rawRun;
            save(outputPath, 'discovery', '-append');
            acquisition.RunValidator.validate_output_sanity( ...
                rawRun, 'movement discovery', cfg.validation.outputSanity);
            if rawRun.recoveryStarted
                error('MovementDiscovery:Stopped', ...
                    'Movement or baseline guard stopped the pulse. Capture saved; no escalation.');
            end
            t = signals.RunData.elapsed_time_seconds(rawRun.t);
            y = unwrap(double(rawRun.y(:, 1)));
            pre = y(t < s.prePulseSeconds);
            tail = y(t >= t(end)-1);
            rest = AeropendulumResponseAssessment.rest(pre, tail, fs, s.maximumRestSpanDegrees);
            discovery.RestAssessments{end + 1} = rest;
            save(outputPath, 'discovery', '-append');
            fprintf('  Rest: baseline %.3f deg; recovery %.3f deg; offset %.3f deg; limit %.3f deg.\n', ...
                rad2deg(rest.BaselineSpanRadians), rad2deg(rest.RecoverySpanRadians), ...
                rad2deg(rest.ReturnOffsetRadians), rad2deg(rest.ThresholdRadians));
            if ~rest.IsAtRest
                error('MovementDiscovery:NotSettled', ...
                    ['Filtered rest check failed: baseline span %.3f deg, recovery span ' ...
                    '%.3f deg, return offset %.3f deg; limit %.3f deg. No escalation.'], ...
                    rad2deg(rest.BaselineSpanRadians), rad2deg(rest.RecoverySpanRadians), ...
                    rad2deg(rest.ReturnOffsetRadians), rad2deg(rest.ThresholdRadians));
            end
            assessment = AeropendulumResponseAssessment.pulse(rawRun, s, fs);
            discovery.Assessments{end + 1} = assessment;
            save(outputPath, 'discovery', '-append');
            fprintf('  Response %.3f deg; movement %.3f deg; qualification %.3f deg.\n', ...
                rad2deg(assessment.ResponseRadians), rad2deg(assessment.MovementThresholdRadians), ...
                rad2deg(assessment.QualificationThresholdRadians));
            if assessment.ResponseQualified
                qualifiedCount = qualifiedCount + 1;
                if qualifiedCount >= s.confirmationPulseCount
                    discovery.CommandUs = command;
                    save(outputPath, 'discovery', '-append');
                    fprintf('Repeatable identification-sized response at %.0f us.\n', command);
                    return
                end
                % Repeat at this level, with a full motor-off recovery, before accepting.
            else
                qualifiedCount = 0;
                commandIndex = commandIndex + 1;
                fprintf('  Response insufficient; next trial increases by %.0f us.\n', s.commandIncrementUs);
            end
        end
        error('MovementDiscovery:NoMovement', ...
            'No repeatable identification-sized response below the ceiling. Captures saved; no longer step will run.');

            function rawRun = acquire_pulse(command)
            preCount = round(s.prePulseSeconds*fs);
            pulseCount = round(s.pulseSeconds*fs);
            planned = [repmat(baseline, preCount, 1); ...
                repmat(command, pulseCount, 1); ...
                repmat(baseline, round(s.recoverySeconds*fs), 1)];
            planned = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, planned);
            primeCount = min(numel(planned), max( ...
                protocol.initialCommandPrimeCount, protocol.preResponseCommandSampleCount));
            nextIndex = primeCount + 1;
            rawRun = acquisition.Firmware.read_interactive_hardware_run( ...
                cfg.mcu, protocol, planned(1:primeCount), numel(planned), primeCount, ...
                @next_command, @stop_for_motion, ...
                @(~) repmat(baseline, round(.5*fs), 1), 'aeropendulum movement discovery');

                function value = next_command(~)
                value = planned(nextIndex);
                nextIndex = nextIndex + 1;
                end

                function stop = stop_for_motion(run)
                stop = false;
                if isempty(run.t)
                    return
                end
                times = signals.RunData.elapsed_time_seconds(run.t);
                angles = unwrap(double(run.y(:, 1)));
                if any(~isfinite(angles))
                    stop = true;
                    return
                end
                if times(end) >= s.prePulseSeconds
                    initial = angles(times < s.prePulseSeconds);
                    baselineRest = AeropendulumResponseAssessment.rest( ...
                        initial, initial, fs, s.maximumRestSpanDegrees);
                    stop = ~baselineRest.BaselineStable || ...
                        max(abs(angles-median(initial))) >= deg2rad(s.maximumExcursionDegrees);
                end
                end
            end
        end
    end
end
