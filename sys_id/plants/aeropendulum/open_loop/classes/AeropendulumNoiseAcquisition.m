classdef AeropendulumNoiseAcquisition
    % Adaptive stationary holds and repeated moving-operation noise captures.
    methods (Static)
        function capture = run(cfg, protocol, dynamics, profile, readRun, options)
        arguments
            cfg struct
            protocol struct
            dynamics struct
            profile struct
            readRun (1, 1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
            options.UseBackgroundAssessment (1,1) logical = true
        end
        fs = cfg.mcu.sampleRateHz;
        maximumWindows = cfg.validation.noiseProfile.steadyWindow.maximumObservationWindows;
        validateattributes(maximumWindows, {'numeric'}, {'scalar', 'integer', 'finite', '>=', 3});
        width = profile.WindowSampleCount;
        % Firmware primes startup independently; keep the live queue below one window.
        lead = max(1, min(ceil(.5*fs), width-1));
        tailCount = max(2, ceil(fs));
        maximumSamples = profile.HoldSampleCount+profile.SettlingSampleCount+ ...
            maximumWindows*width+2*lead+tailCount+protocol.preResponseCommandSampleCount;
        lastWindow = 0;
        decisionEnd = [];
        limitReached = false;
        pending = [];
        pendingEnd = [];
        pendingWindows = 0;
        assessmentCleanup = [];
        if options.UseBackgroundAssessment
            % Start workers before commands begin, not at the first live window.
            warmup = parfeval(backgroundPool,@() true,1);
            fetchOutputs(warmup);
        end
        fprintf('\nAdaptive free-step noise hold: %.0f us; check after 3 windows of %.2f s, maximum %d windows (%.2f s powered plus command lead).\n', ...
            dynamics.StepCommand, width/fs, maximumWindows, ...
            (profile.SettlingSampleCount+maximumWindows*width)/fs);
        raw = readRun(cfg.mcu, protocol, dynamics.BaselineCommand, maximumSamples, ...
            lead, @command, @should_stop, ...
            @motor_off_remainder, ...
            'aeropendulum adaptive free-step noise profile');
        acquisition.RunValidator.validate_acquisition(raw, raw.requestedInput, protocol, fs, ...
            'adaptive free-step noise profile');
        if isempty(decisionEnd)
            error('NoiseProfile:IncompleteHold', 'The observation ended without a stationarity decision.');
        end
        % Preserve queued powered samples as evidence as well as the decision interval.
        poweredEnd = find(double(raw.u(:)) == double(dynamics.StepCommand), 1, 'last');
        capture = make_capture(raw, poweredEnd);
        capture.DecisionEndIndex = decisionEnd;
        capture.ObservationLimitReached = limitReached;
        capture.MaximumObservationWindows = maximumWindows;
        if limitReached
            finalAssessment = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
                cfg,dynamics,make_capture(raw,decisionEnd));
            capture.ObservationLimitReached = ~finalAssessment.SteadyState.Established;
        end

            function value = command(run)
                value = dynamics.BaselineCommand;
                if numel(run.t) >= profile.HoldSampleCount
                    value = dynamics.StepCommand;
                end
            end

            function commands = motor_off_remainder(~)
                % The MCU request declares maximumSamples up front. A short
                % tail would empty its queue before that count and invalidate
                % the run, dropping the last result. Firmware clips this batch
                % to the remaining request count, completing it at motor-off.
                fprintf('  Finishing the declared request at motor-off; powered observation has ended.\n');
                commands = repmat(dynamics.BaselineCommand,maximumSamples,1);
            end

            function stop = should_stop(run)
                stop = false;
                start = find(double(run.u(:)) == double(dynamics.StepCommand), 1);
                if isempty(start)
                    return
                end
                completed = floor((numel(run.t)-start+1-profile.SettlingSampleCount)/width);
                completed = min(completed, maximumWindows);
                if completed >= maximumWindows
                    decisionEnd = start+profile.SettlingSampleCount+maximumWindows*width-1;
                    limitReached = true;
                    stop = true;
                    return
                end
                if ~isempty(pending)
                    if ~strcmp(pending.State,'finished'), return; end
                    assessment = fetchOutputs(pending);
                    pending = [];
                    stop = accept_assessment(assessment,pendingEnd,pendingWindows);
                    if stop, return; end
                end
                if completed < 3 || completed <= lastWindow
                    return
                end
                lastWindow = completed;
                ending = start+profile.SettlingSampleCount+completed*width-1;
                observed = make_capture(run, ending);
                if options.UseBackgroundAssessment
                    pendingEnd = ending;
                    pendingWindows = completed;
                    pending = parfeval(backgroundPool, ...
                        @AeropendulumNoiseProfileAnalysis.analyze_captures,1,cfg,dynamics,observed);
                    job = pending;
                    assessmentCleanup = onCleanup(@() cancel(job));
                else
                    % Deterministic hardware-free simulation of window decisions.
                    assessment = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg,dynamics,observed);
                    stop = accept_assessment(assessment,ending,completed);
                end
            end

            function stop = accept_assessment(assessment,ending,completed)
                stop = false;
                fprintf('  Powered observation: %d/%d complete windows; %s\n', ...
                    completed, maximumWindows, assessment.SteadyState.Reason);
                if assessment.SteadyState.Established || completed >= maximumWindows
                    decisionEnd = ending;
                    limitReached = ~assessment.SteadyState.Established;
                    stop = true;
                else
                    disp(assessment.SteadyState.Diagnostics(end, :));
                    fprintf('  Continuing the same powered hold for one additional window.\n');
                end
            end

            function result = make_capture(run, ending)
                start = find(double(run.u(:)) == double(dynamics.StepCommand), 1);
                if isempty(start) || isempty(ending)
                    error('NoiseProfile:IncompleteHold', ...
                        'The powered noise hold ended before a stationarity decision; no interval was accepted.');
                end
                result = struct('RawRun', run, 'WindowSampleCount', width, ...
                    'BaselineIndices', (start-width:start-1).', ...
                    'SettledIndices', (start+profile.SettlingSampleCount:ending).');
                acquisition.RunValidator.validate_finite_vector( ...
                    signals.RunData.operational_outputs(run, cfg), 'y', 'adaptive noise hold');
            end
        end
        function result = dynamic(cfg, protocol, dynamics, acquireRun)
        settings = cfg.validation.noiseProfile.dynamic;
        validateattributes(settings.runCount, {'numeric'}, {'scalar', 'integer', '>=', 3});
        validateattributes(settings.minimumCycles, {'numeric'}, {'scalar', 'finite', 'positive'});
        fs = cfg.mcu.sampleRateHz;
        frequencies = signals.TwoToneInput.frequencies(dynamics.BandwidthHz, fs);
        lowFrequency = frequencies(1);
        activeCount = ceil(settings.minimumCycles/lowFrequency*fs);
        time = (0:activeCount-1).'/fs;
        resetCommand = signals.ActuatorInput.lower_limit(cfg.actuators);
        active = signals.TwoToneInput.bounded(cfg, time, dynamics, fs, resetCommand, dynamics.StepCommand);
        resetCount = max(2, ceil(dynamics.SettlingTime*fs));
        reset = repmat(resetCommand, resetCount, 1);
        commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, [reset; active; reset]);
        indices = resetCount+(1:activeCount);
        runs = cell(settings.runCount, 1);
        responses = zeros(activeCount, settings.runCount);
        fprintf('\nDynamic noise profiling: %d independent bounded two-tone trials; %.2f s active, %.2f s reset before/after; %.0f to %.0f us.\n', ...
            settings.runCount, activeCount/fs, resetCount/fs, min(active), max(active));
        for index = 1:settings.runCount
            fprintf('  Dynamic noise trial %d/%d\n', index, settings.runCount);
            runs{index} = acquireRun(cfg, protocol, commands, ...
                sprintf('aeropendulum dynamic noise trial %d/%d', index, settings.runCount));
            acquisition.RunValidator.validate_finite_vector( ...
                signals.RunData.operational_outputs(runs{index}, cfg), 'y', 'dynamic noise trial');
            output = signals.RunData.primary_output(runs{index});
            responses(:, index) = output(indices);
        end
        result = struct('RawRuns', {runs}, 'OutputMatrix', responses, ...
            'ActiveIndices', indices, 'SampleRateHz', fs, 'AppliedInput', commands, ...
            'TimeSeconds', time, 'Metrics', measurement_filtering.OperationalNoiseAnalysis.measure(responses));
        fprintf('Dynamic noise: P95 response variation %.2f%% of span (limit %.2f%%).\n', ...
            100*result.Metrics.NoiseRatio, 100*settings.maximumNoiseToResponseSpanRatio);
        end
    end
end
