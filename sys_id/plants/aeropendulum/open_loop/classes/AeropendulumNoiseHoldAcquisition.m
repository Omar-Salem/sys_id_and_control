classdef AeropendulumNoiseHoldAcquisition
    % One uninterrupted hold, extended only until stationarity or a fixed cap.
    methods (Static)
        function capture = run(cfg, protocol, dynamics, profile, readRun)
        arguments
            cfg struct
            protocol struct
            dynamics struct
            profile struct
            readRun (1, 1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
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
        fprintf('\nAdaptive free-step noise hold: %.0f us; check after 3 windows of %.2f s, maximum %d windows (%.2f s powered plus command lead).\n', ...
            dynamics.StepCommand, width/fs, maximumWindows, ...
            (profile.SettlingSampleCount+maximumWindows*width)/fs);
        raw = readRun(cfg.mcu, protocol, dynamics.BaselineCommand, maximumSamples, ...
            lead, @command, @should_stop, ...
            @(~) repmat(dynamics.BaselineCommand, tailCount, 1), ...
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

            function value = command(run)
                value = dynamics.BaselineCommand;
                if numel(run.t) >= profile.HoldSampleCount
                    value = dynamics.StepCommand;
                end
            end

            function stop = should_stop(run)
                stop = false;
                start = find(double(run.u(:)) == double(dynamics.StepCommand), 1);
                if isempty(start)
                    return
                end
                completed = floor((numel(run.t)-start+1-profile.SettlingSampleCount)/width);
                completed = min(completed, maximumWindows);
                if completed < 3 || completed <= lastWindow
                    return
                end
                lastWindow = completed;
                ending = start+profile.SettlingSampleCount+completed*width-1;
                observed = make_capture(run, ending);
                assessment = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, observed);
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
    end
end
