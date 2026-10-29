classdef AeropendulumNoiseProfileAnalysis
    properties (Constant, Access = private)
        FreeWindowCount = 3
    end

    properties (Access = private)
        Config
        Protocol
        SystemDynamics
    end

    methods
        function obj = AeropendulumNoiseProfileAnalysis(cfg, protocol, systemDynamics)
        arguments
            cfg struct
            protocol struct
            systemDynamics struct
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.SystemDynamics = systemDynamics;
        end

        function capture = prepare_adaptive_free_capture(obj, acquireHold)
        arguments
            obj
            acquireHold (1, 1) function_handle = @AeropendulumNoiseAcquisition.run
        end
        dynamics = obj.SystemDynamics;
        capture = AeropendulumNoiseProfileAnalysis.step_capture(dynamics);
        fs = obj.Config.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        profile = obj.build_profile(bandHz);
        if numel(capture.SettledIndices) >= obj.FreeWindowCount*profile.WindowSampleCount
            existing = AeropendulumNoiseProfileAnalysis.analyze_captures(obj.Config, dynamics, capture);
            if existing.SteadyState.Established
                return
            end
        end
        capture = acquireHold(obj.Config, obj.Protocol, dynamics, profile);
        end

        function result = run(obj, freeCapture)
        arguments
            obj
            freeCapture struct = AeropendulumNoiseProfileAnalysis.step_capture(obj.SystemDynamics)
        end
        cfg = obj.Config;
        dynamics = obj.SystemDynamics;
        fs = cfg.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        validateattributes(bandHz, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(dynamics.SettlingTime, {'numeric'}, {'scalar', 'finite', 'nonnegative'});

        assessment = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, freeCapture);
        off = assessment.Off;
        free = assessment.Free;
        if isempty(free)
            fprintf('Free-step noise unavailable: the existing capture has no usable settled window.\n');
        end

        summary = AeropendulumNoiseProfileAnalysis.summary_row( ...
            "Motor off", dynamics.BaselineCommand, off, fs);
        if ~isempty(free)
            summary = [summary; AeropendulumNoiseProfileAnalysis.summary_row( ...
                "Free step", dynamics.StepCommand, free, fs)];
        end
        result = struct('Off', off, 'Free', free, ...
            'FreeCapture', freeCapture, 'Summary', summary, ...
            'FreeWindowSummary', assessment.FreeWindowSummary, ...
            'SteadyState', assessment.SteadyState, 'SteadyIndices', assessment.SteadyIndices, ...
            'Metrics', assessment.Metrics, 'Checks', assessment.Checks, ...
            'SignalIsClean', assessment.SignalIsClean);
        disp(summary);
        fprintf('Successive settled windows (seconds after the powered step):\n');
        disp(result.FreeWindowSummary);
        fprintf('Steady state established: %s; %s\n', ...
            reporting.StatusText.pass_fail(result.SteadyState.Established), result.SteadyState.Reason);
        if ~result.SteadyState.Established
            disp(result.SteadyState.Diagnostics);
        end
        fprintf('\nFree-step noise-profile checks:\n');
        fprintf('  Finite filtered output  : %s\n', reporting.StatusText.pass_fail(result.Checks.OutputFinite));
        fprintf('  Usable response span    : %s\n', reporting.StatusText.pass_fail(result.Checks.ResponseSpanUsable));
        fprintf('  Resolved spectral band  : %s\n', reporting.StatusText.pass_fail(result.Checks.SpectralBandResolved));
        fprintf('  RMS noise amplitude     : %s\n', reporting.StatusText.pass_fail(result.Checks.NoiseAmplitudeClean));
        fprintf('  In-band noise amplitude : %s\n', reporting.StatusText.pass_fail(result.Checks.InBandNoiseClean));
        fprintf('  Operating-point stability: %s\n', reporting.StatusText.pass_fail(result.SteadyState.Established));
        fprintf('Overall profile accepted  : %s (requires every check above)\n', ...
            reporting.StatusText.pass_fail(result.SignalIsClean));
        if ~result.SteadyState.Established && result.Checks.NoiseAmplitudeClean && result.Checks.InBandNoiseClean
            fprintf('Noise amplitudes meet their limits, but the operating point is not stationary.\n');
            fprintf('Drift, changing window means or changing RMS prevent acceptance; this is separate from excessive noise amplitude.\n');
        end
        fprintf('P95 RMS noise ratio       : %.2f%% of response span (limit %.2f%%)\n', ...
            100 * result.Metrics.RmsNoiseRatio, ...
            100 * result.Metrics.MaximumRmsNoiseToResponseSpanRatio);
        fprintf('In-band RMS noise ratio   : %.2f%% of response span (limit %.2f%%)\n', ...
            100 * result.Metrics.InBandNoiseRatio, ...
            100 * result.Metrics.MaximumInBandNoiseToResponseSpanRatio);
        obj.plot_result(result);
        end
    end

    methods (Static)
        function result = analyze_captures(cfg, dynamics, freeCapture)
        arguments
            cfg struct
            dynamics struct
            freeCapture struct = AeropendulumNoiseProfileAnalysis.step_capture(dynamics)
        end
        % Shared analysis for live acquisition and causal filter replay.
        fs = cfg.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        time = signals.RunData.elapsed_time_seconds(freeCapture.RawRun.t);
        pitch = signals.RunData.primary_output(freeCapture.RawRun);
        baseline = freeCapture.BaselineIndices;
        off = NoiseProfileAnalysis.analyze_window(time(baseline), pitch(baseline), fs, bandHz);
        free = [];
        settled = freeCapture.SettledIndices;
        poweredStart = find(double(freeCapture.RawRun.u(:)) == double(dynamics.StepCommand), 1);
        windowSampleCount = [];
        if ismember('WindowSampleCount', fieldnames(freeCapture))
            windowSampleCount = freeCapture.WindowSampleCount;
        end
        windows = AeropendulumNoiseProfileAnalysis.free_window_summary( ...
            time, pitch, settled, fs, bandHz, time(poweredStart), windowSampleCount);
        settings = cfg.validation.noiseProfile.steadyWindow;
        validateattributes(settings.minimumConsecutiveWindows, {'numeric'}, {'scalar', 'integer', '>=', 2, '<=', 3});
        validateattributes(settings.maximumDriftToResponseSpanRatio, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(settings.maximumRmsVariationFraction, {'numeric'}, {'scalar', 'finite', 'positive'});
        responseSpan = abs(median(pitch(settled))-off.Mean);
        selection = AeropendulumNoiseProfileAnalysis.select_steady_windows(windows, responseSpan, settings);
        steady = zeros(0, 1);
        if selection.Established
            edges = AeropendulumNoiseProfileAnalysis.window_edges(numel(settled), fs, bandHz, windowSampleCount);
            steady = settled(edges(selection.FirstWindow)+1:edges(end));
        end
        % Filter replay uses the interval established by the captured operational
        % output, so candidates cannot discard windows to improve their score.
        if ismember('SteadyIndices', fieldnames(freeCapture))
            steady = freeCapture.SteadyIndices;
            selection.Established = ~isempty(steady);
            selection.FirstWindow = NaN;
            selection.WindowCount = 0;
            if selection.Established
                selection.FirstWindow = find(windows.EndAfterStepSeconds >= time(steady(1))-time(poweredStart), 1);
                selection.WindowCount = height(windows)-selection.FirstWindow+1;
                fixed = AeropendulumNoiseProfileAnalysis.select_steady_windows( ...
                    windows(selection.FirstWindow:end, :), responseSpan, settings);
                selection.Established = fixed.Established && fixed.FirstWindow == 1;
                if ~selection.Established
                    selection.Reason = "The fixed replay interval fails the stationarity criteria; it cannot be shortened per candidate.";
                end
            end
        end
        windows.UsedForSteadyNoise = false(height(windows), 1);
        if selection.Established
            windows.UsedForSteadyNoise(selection.FirstWindow:end) = true;
        end
        analysisIndices = settled;
        if selection.Established
            analysisIndices = steady;
        end
        if numel(analysisIndices) >= 8
            free = NoiseProfileAnalysis.analyze_window(time(analysisIndices), pitch(analysisIndices), fs, bandHz);
        end
        stats = off;
        spectrum = off.Spectrum;
        if ~isempty(free)
            stats = [off; free];
            % Preserve the powered window's native frequency resolution.
            spectrum = free.Spectrum;
        end
        result = NoiseProfileAnalysis.assess_signal(cfg, pitch, stats, spectrum);
        result.Off = off;
        result.Free = free;
        result.FreeWindowSummary = windows;
        result.SteadyIndices = steady;
        result.SteadyState = selection;
        result.Checks.SteadyStateEstablished = selection.Established;
        result.SignalIsClean = result.SignalIsClean && selection.Established;

        end
    end

    methods (Access = private)
        function profile = build_profile(obj, bandHz)
        cfg = obj.Config;
        fs = cfg.mcu.sampleRateHz;
        settlingCount = ceil(obj.SystemDynamics.SettlingTime * fs);
        % Three frequency bins across the fitted plant band, without zero padding.
        windowCount = max(8, ceil(3 * fs / bandHz));
        holdCount = settlingCount + windowCount;
        profile = struct('HoldSampleCount', holdCount, ...
            'SettlingSampleCount', settlingCount, 'WindowSampleCount', windowCount);
        end

        function plot_result(obj, result)
        windows = {result.Off};
        labels = compose("Motor off %.0f us", obj.SystemDynamics.BaselineCommand);
        if ~isempty(result.Free)
            windows{end+1} = result.Free;
            labels(end+1) = compose("Free step %.0f us", obj.SystemDynamics.StepCommand);
        end
        spectra = repmat(result.Off.Spectrum, numel(windows), 1);
        residuals = cell(numel(windows), 1);
        for index = 1:numel(windows)
            spectra(index) = windows{index}.Spectrum;
            residuals{index} = windows{index}.Residual;
        end
        NoiseProfileAnalysis.plot_dynamics_band(spectra, labels, vertcat(residuals{:}), ...
            obj.SystemDynamics, result, config.SignalConfig.primary_output_units(obj.Config));

        end
    end

    methods (Static, Access = private)
        function capture = step_capture(dynamics)
        time = dynamics.TimeSeconds;
        powered = double(dynamics.RawRun.u(:)) == double(dynamics.StepCommand);
        capture = struct('RawRun', dynamics.RawRun, ...
            'BaselineIndices', find(time < dynamics.StepStartTime), ...
            'SettledIndices', find(time >= dynamics.StepStartTime + dynamics.SettlingTime & powered));
        end

        function edges = window_edges(sampleCount, fs, bandHz, windowSampleCount)
        if isempty(windowSampleCount)
            % Preserve the existing partition for saved and fixed-duration captures.
            minimum = max(8, ceil(3*fs/bandHz));
            count = max(1, min(AeropendulumNoiseProfileAnalysis.FreeWindowCount, floor(sampleCount/minimum)));
            edges = floor(linspace(0, sampleCount, count+1));
        else
            % Adaptive windows retain their original boundaries as the hold grows.
            edges = 0:windowSampleCount:sampleCount;
        end
        end

        function summary = free_window_summary(time, pitch, settled, fs, bandHz, stepStart, windowSampleCount)
        summary = table();
        if numel(settled) < 8
            return
        end
        edges = AeropendulumNoiseProfileAnalysis.window_edges(numel(settled), fs, bandHz, windowSampleCount);
        count = numel(edges)-1;
        rows = cell(count, 1);
        for index = 1:count
            indices = settled(edges(index)+1:edges(index+1));
            stats = NoiseProfileAnalysis.analyze_window(time(indices), pitch(indices), fs, bandHz);
            rows{index} = table(index, time(indices(1))-stepStart, ...
                time(indices(end))-stepStart, numel(indices)/fs, stats.Mean, ...
                stats.RmsNoise, stats.Spectrum.SegmentInBandRms, stats.DriftSpan, ...
                stats.Spectrum.FrequencyResolutionHz, stats.Spectrum.SpectralBandResolved, ...
                'VariableNames', {'Window', 'StartAfterStepSeconds', 'EndAfterStepSeconds', ...
                'WindowSeconds', 'MeanPitchRadians', 'RmsNoiseRadians', 'InBandRmsRadians', ...
                'DriftSpanRadians', 'FrequencyResolutionHz', 'SpectralBandResolved'});
        end
        summary = vertcat(rows{:});
        end

        function row = summary_row(condition, command, window, fs)
        row = table(condition, command, window.Mean, window.RmsNoise, ...
            window.Spectrum.SegmentInBandRms, numel(window.Residual)/fs, ...
            window.Spectrum.FrequencyResolutionHz, window.Spectrum.SpectralBandResolved, ...
            'VariableNames', {'Condition', 'CommandUs', 'MeanPitchRadians', ...
            'RmsNoiseRadians', 'InBandRmsRadians', ...
            'WindowSeconds', 'FrequencyResolutionHz', 'SpectralBandResolved'});
        end
    end
    methods (Static)
        function selection = select_steady_windows(windows, responseSpan, settings)
        selection = struct('Established', false, 'FirstWindow', NaN, ...
            'WindowCount', 0, 'Reason', "No consecutive resolved steady windows were established.", ...
            'Diagnostics', table());
        tolerance = settings.maximumDriftToResponseSpanRatio*responseSpan;
        for first = 1:height(windows)-settings.minimumConsecutiveWindows+1
            tail = windows(first:end, :);
            rmsLimit = settings.maximumRmsVariationFraction*max(mean(tail.RmsNoiseRadians), tolerance);
            bandLimit = max(tolerance, settings.maximumRmsVariationFraction*mean(tail.InBandRmsRadians));
            drift = max(tail.DriftSpanRadians);
            meanRange = range(tail.MeanPitchRadians);
            rmsRange = range(tail.RmsNoiseRadians);
            bandRange = range(tail.InBandRmsRadians);
            passed = [all(tail.SpectralBandResolved), drift <= tolerance, meanRange <= tolerance, ...
                rmsRange <= rmsLimit, bandRange <= bandLimit];
            labels = ["unresolved spectrum", "within-window drift", "between-window mean change", ...
                "total RMS variation", "in-band RMS variation"];
            failed = strjoin(labels(~passed), ", ");
            row = table(first, height(tail), tolerance, drift, meanRange, rmsLimit, rmsRange, ...
                bandLimit, bandRange, string(failed), ...
                'VariableNames', {'FirstWindow', 'WindowCount', 'DriftAndMeanLimit', ...
                'MaximumDrift', 'MeanRange', 'RmsVariationLimit', 'RmsRange', ...
                'InBandVariationLimit', 'InBandRange', 'FailedConditions'});
            selection.Diagnostics = [selection.Diagnostics; row];
            if all(passed)
                selection.Established = true;
                selection.FirstWindow = first;
                selection.WindowCount = height(tail);
                selection.Reason = "Consecutive final windows have stable mean, drift and RMS; earlier windows are transient diagnostics.";
                return
            end
            selection.Reason = "Final "+height(tail)+" windows fail: "+failed+".";
        end
        end
    end

end
