classdef AeropendulumNoiseProfileAnalysis
    properties (Constant, Access = private)
        FreeWindowCount = 3
    end

    properties (Access = private)
        Config
        Protocol
        SystemDynamics
        AcquireRun
    end

    methods
        function obj = AeropendulumNoiseProfileAnalysis(cfg, protocol, systemDynamics, acquireRun)
        arguments
            cfg struct
            protocol struct
            systemDynamics struct
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.SystemDynamics = systemDynamics;
        obj.AcquireRun = acquireRun;
        end

        function capture = prepare_free_capture(obj, acquireRun)
        arguments
            obj
            acquireRun (1, 1) function_handle = obj.AcquireRun
        end
        dynamics = obj.SystemDynamics;
        capture = AeropendulumNoiseProfileAnalysis.step_capture(dynamics);
        fs = obj.Config.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        profile = obj.build_profile(bandHz);
        requiredCount = obj.FreeWindowCount * profile.WindowSampleCount;
        if numel(capture.SettledIndices) >= requiredCount
            return
        end

        holdCount = profile.HoldSampleCount;
        windowCount = profile.WindowSampleCount;
        poweredCount = profile.SettlingSampleCount + requiredCount;
        tailCount = max(2, round(SystemDynamicsPlanner.DefaultPreStepDurationSeconds * fs));
        input = [repmat(dynamics.BaselineCommand, holdCount, 1); ...
            repmat(dynamics.StepCommand, poweredCount, 1); ...
            repmat(dynamics.BaselineCommand, tailCount, 1)];
        input = signals.ActuatorInput.cast_actuator_input_values(obj.Config.actuators, input);
        fprintf(['\nFree-step noise capture: %.0f us; %.2f s motor-off reset and baseline, ' ...
            '%.2f s powered hold (%.0f settled windows of %.2f s).\n'], ...
            dynamics.StepCommand, holdCount/fs, poweredCount/fs, obj.FreeWindowCount, windowCount/fs);
        capture.RawRun = acquireRun(obj.Config, obj.Protocol, input, ...
            "aeropendulum free-step noise profile");
        acquisition.RunValidator.validate_finite_vector( ...
            signals.RunData.operational_outputs(capture.RawRun, obj.Config), "y", "free-step noise profile");
        capture.BaselineIndices = (holdCount-windowCount+1:holdCount).';
        capture.SettledIndices = (holdCount+profile.SettlingSampleCount+1:holdCount+poweredCount).';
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

        measureClamped = cfg.validation.noiseProfile.clampedMeasurementEnabled;
        validateattributes(measureClamped, {'logical'}, {'scalar'});
        if measureClamped
            profile = obj.build_profile(bandHz);
            fprintf('\nClamped noise profile: %.0f to %.0f us; %.2f s per hold (%.2f s analysis); %.2f s total.\n', ...
                profile.InputLevels(1), profile.InputLevels(end), ...
                profile.HoldSampleCount/fs, profile.WindowSampleCount/fs, numel(profile.InputVector)/fs);
            rawRun = obj.AcquireRun(cfg, obj.Protocol, profile.InputVector, ...
                "aeropendulum clamped noise profile");
            acquisition.RunValidator.validate_finite_vector( ...
                signals.RunData.operational_outputs(rawRun, cfg), "y", "clamped noise profile");
        else
            fprintf('\nClamped vibration measurement disabled; assessing free-rig captures only.\n');
            profile = struct();
            rawRun = struct('t', [], 'u', [], 'y', zeros(0, numel(cfg.outputs)));
        end
        assessment = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
            cfg, dynamics, rawRun, profile, freeCapture);
        off = assessment.Off;
        free = assessment.Free;
        clamped = assessment.Clamped;
        if isempty(free)
            fprintf('Free-step noise unavailable: the existing capture has no usable settled window.\n');
        end

        summary = AeropendulumNoiseProfileAnalysis.summary_row( ...
            "Motor off", dynamics.BaselineCommand, off, NaN, fs);
        if ~isempty(free)
            summary = [summary; AeropendulumNoiseProfileAnalysis.summary_row( ...
                "Free step", dynamics.StepCommand, free, NaN, fs)];
        end
        for index = 1:numel(clamped)
            summary = [summary; AeropendulumNoiseProfileAnalysis.summary_row( ...
                "Clamped", clamped(index).CommandUs, clamped(index), ...
                clamped(index).MeanPitchShiftRadians, fs)]; %#ok<AGROW>
        end
        result = struct('Off', off, 'Free', free, 'Clamped', clamped, ...
            'ClampedMeasured', ~isempty(clamped), ...
            'Profile', profile, 'RawRun', rawRun, 'FreeCapture', freeCapture, 'Summary', summary, ...
            'FreeWindowSummary', assessment.FreeWindowSummary, ...
            'SteadyState', assessment.SteadyState, 'SteadyIndices', assessment.SteadyIndices, ...
            'Metrics', assessment.Metrics, 'Checks', assessment.Checks, ...
            'SignalIsClean', assessment.SignalIsClean);
        disp(summary);
        fprintf('Successive settled windows (seconds after the powered step):\n');
        disp(result.FreeWindowSummary);
        fprintf('Steady state established: %s; %s\n', ...
            reporting.StatusText.pass_fail(result.SteadyState.Established), result.SteadyState.Reason);
        fprintf('Free-step signal clean    : %s\n', reporting.StatusText.pass_fail(result.SignalIsClean));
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
        function result = analyze_captures(cfg, dynamics, rawRun, profile, freeCapture)
        arguments
            cfg struct
            dynamics struct
            rawRun struct
            profile struct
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
        windows = AeropendulumNoiseProfileAnalysis.free_window_summary( ...
            time, pitch, settled, fs, bandHz, time(poweredStart));
        settings = cfg.validation.noiseProfile.steadyWindow;
        validateattributes(settings.minimumConsecutiveWindows, {'numeric'}, {'scalar', 'integer', '>=', 2, '<=', 3});
        validateattributes(settings.maximumDriftToResponseSpanRatio, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(settings.maximumRmsVariationFraction, {'numeric'}, {'scalar', 'finite', 'positive'});
        responseSpan = abs(median(pitch(settled))-off.Mean);
        selection = AeropendulumSteadyWindowSelection.run(windows, responseSpan, settings);
        steady = zeros(0, 1);
        if selection.Established
            edges = floor(linspace(0, numel(settled), height(windows)+1));
            steady = settled(edges(selection.FirstWindow)+1:end);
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
                fixed = AeropendulumSteadyWindowSelection.run( ...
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
        result.Clamped = struct([]);
        if isempty(rawRun.t)
            return
        end

        clampedTime = signals.RunData.elapsed_time_seconds(rawRun.t);
        clampedPitch = signals.RunData.primary_output(rawRun);
        windows = cell(numel(profile.InputLevels), 1);
        for index = 1:numel(windows)
            last = profile.SegmentEndIndices(index);
            indices = last-profile.WindowSampleCount+1:last;
            window = NoiseProfileAnalysis.analyze_window( ...
                clampedTime(indices), clampedPitch(indices), fs, bandHz);
            if index == 1
                clampedBaseline = window.Mean;
            end
            window.CommandUs = profile.InputLevels(index);
            window.MeanPitchShiftRadians = window.Mean - clampedBaseline;
            windows{index} = window;
        end
        result.Clamped = vertcat(windows{:});
        end
    end

    methods (Access = private)
        function profile = build_profile(obj, bandHz)
        cfg = obj.Config;
        fs = cfg.mcu.sampleRateHz;
        limits = double(signals.ActuatorInput.configured_input_limits(cfg.actuators));
        validateattributes(limits, {'numeric'}, {'size', [1 2]});
        % Match the DC motor levels and include the configured upper endpoint.
        levels = limits(1) + [0; .30; .60; .90; 1] * diff(limits);
        levels = unique(double(signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, levels)), 'stable');
        settlingCount = ceil(obj.SystemDynamics.SettlingTime * fs);
        % Three frequency bins across the fitted plant band, without zero padding.
        windowCount = max(8, ceil(3 * fs / bandHz));
        holdCount = settlingCount + windowCount;
        offTailCount = max(2, round(SystemDynamicsPlanner.DefaultPreStepDurationSeconds * fs));
        input = [repelem(levels, holdCount); repmat(limits(1), offTailCount, 1)];
        profile = struct('InputVector', signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators, input), 'InputLevels', levels, ...
            'HoldSampleCount', holdCount, 'SettlingSampleCount', settlingCount, ...
            'WindowSampleCount', windowCount, ...
            'SegmentStartIndices', (0:numel(levels)-1).' * holdCount + 1, ...
            'SegmentEndIndices', (1:numel(levels)).' * holdCount);
        end

        function plot_result(obj, result)
        clamped = result.Clamped;
        hasClamped = result.ClampedMeasured;
        windows = {result.Off};
        labels = compose("Motor off %.0f us", obj.SystemDynamics.BaselineCommand);
        if hasClamped
            commands = [clamped.CommandUs];
            windows = [windows; num2cell(clamped)];
            labels = [labels; compose("Clamped %.0f us", commands.')];
        end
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
        if ~hasClamped
            return
        end

        figure('Name', 'Aeropendulum Clamped Noise Diagnostics', 'NumberTitle', 'off');
        tiledlayout(2, 1);
        nexttile;
        plot(commands, [clamped.RmsNoise], '-o', 'DisplayName', 'Clamped total RMS');
        hold on;
        plot(commands, arrayfun(@(window) window.Spectrum.SegmentInBandRms, clamped), ...
            '-o', 'DisplayName', 'Clamped in-band RMS');
        yline(result.Off.RmsNoise, ':', 'DisplayName', 'Motor off');
        if ~isempty(result.Free)
            scatter(obj.SystemDynamics.StepCommand, result.Free.RmsNoise, ...
                'filled', 'DisplayName', 'Free step');
        end
        xlabel('Command (us)'); ylabel('RMS (rad)'); grid on; legend('show');
        nexttile;
        plot(commands, [clamped.MeanPitchShiftRadians], '-o');
        xlabel('Command (us)'); ylabel('Mean pitch shift (rad)'); grid on;
        title('Pitch shift relative to the clamped motor-off hold');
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

        function summary = free_window_summary(time, pitch, settled, fs, bandHz, stepStart)
        summary = table();
        if numel(settled) < 8
            return
        end
        minimumWindowCount = max(8, ceil(3 * fs / bandHz));
        count = max(1, min(AeropendulumNoiseProfileAnalysis.FreeWindowCount, ...
            floor(numel(settled) / minimumWindowCount)));
        edges = floor(linspace(0, numel(settled), count+1));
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

        function row = summary_row(condition, command, window, shift, fs)
        row = table(condition, command, window.Mean, shift, window.RmsNoise, ...
            window.Spectrum.SegmentInBandRms, numel(window.Residual)/fs, ...
            window.Spectrum.FrequencyResolutionHz, window.Spectrum.SpectralBandResolved, ...
            'VariableNames', {'Condition', 'CommandUs', 'MeanPitchRadians', ...
            'ClampedPitchShiftRadians', 'RmsNoiseRadians', 'InBandRmsRadians', ...
            'WindowSeconds', 'FrequencyResolutionHz', 'SpectralBandResolved'});
        end
    end
end
