classdef AeropendulumNoiseProfileAnalysis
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

        function result = run(obj)
        cfg = obj.Config;
        dynamics = obj.SystemDynamics;
        fs = cfg.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        validateattributes(bandHz, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(dynamics.SettlingTime, {'numeric'}, {'scalar', 'finite', 'nonnegative'});

        profile = obj.build_profile(bandHz);
        fprintf('\nClamped noise profile: %.0f to %.0f us; %.2f s per hold (%.2f s analysis); %.2f s total.\n', ...
            profile.InputLevels(1), profile.InputLevels(end), ...
            profile.HoldSampleCount/fs, profile.WindowSampleCount/fs, numel(profile.InputVector)/fs);
        rawRun = obj.AcquireRun(cfg, obj.Protocol, profile.InputVector, ...
            "aeropendulum clamped noise profile");
        acquisition.RunValidator.validate_finite_vector(rawRun.y, "y", "clamped noise profile");
        assessment = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, rawRun, profile);
        off = assessment.Off;
        free = assessment.Free;
        clamped = assessment.Clamped;
        if isempty(free)
            fprintf('Free-step noise unavailable: the existing capture has no usable settled window.\n');
        end

        summary = AeropendulumNoiseProfileAnalysis.summary_row( ...
            "Motor off (reused)", dynamics.BaselineCommand, off, NaN, fs);
        if ~isempty(free)
            summary = [summary; AeropendulumNoiseProfileAnalysis.summary_row( ...
                "Free step (reused)", dynamics.StepCommand, free, NaN, fs)];
        end
        for index = 1:numel(clamped)
            summary = [summary; AeropendulumNoiseProfileAnalysis.summary_row( ...
                "Clamped", clamped(index).CommandUs, clamped(index), ...
                clamped(index).MeanPitchShiftRadians, fs)]; %#ok<AGROW>
        end
        result = struct('Off', off, 'Free', free, 'Clamped', clamped, ...
            'Profile', profile, 'RawRun', rawRun, 'Summary', summary, ...
            'Metrics', assessment.Metrics, 'Checks', assessment.Checks, ...
            'SignalIsClean', assessment.SignalIsClean);
        disp(summary);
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
        function result = analyze_captures(cfg, dynamics, rawRun, profile)
        % Shared analysis for live acquisition and causal filter replay.
        fs = cfg.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        time = dynamics.TimeSeconds;
        pitch = signals.RunData.primary_output(dynamics.RawRun);
        baseline = time < dynamics.StepStartTime;
        off = NoiseProfileAnalysis.analyze_window(time(baseline), pitch(baseline), fs, bandHz);
        free = [];
        settled = time >= dynamics.StepStartTime + dynamics.SettlingTime;
        if nnz(settled) >= 8
            free = NoiseProfileAnalysis.analyze_window(time(settled), pitch(settled), fs, bandHz);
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
        commands = [clamped.CommandUs];
        figure('Name', 'Aeropendulum Noise Profile', 'NumberTitle', 'off');
        tiledlayout(3, 1);
        nexttile;
        plot(commands, [clamped.RmsNoise], '-o', 'DisplayName', 'Clamped total RMS');
        hold on;
        plot(commands, arrayfun(@(window) window.Spectrum.SegmentInBandRms, clamped), ...
            '-o', 'DisplayName', 'Clamped in-band RMS');
        yline(result.Off.RmsNoise, ':', 'DisplayName', 'Motor off (reused)');
        if ~isempty(result.Free)
            scatter(obj.SystemDynamics.StepCommand, result.Free.RmsNoise, ...
                'filled', 'DisplayName', 'Free step (reused)');
        end
        xlabel('Command (us)'); ylabel('RMS (rad)'); grid on; legend('show');
        nexttile;
        windows = [{result.Off}; num2cell(clamped)];
        labels = ["Motor off (reused)"; compose("Clamped %.0f us", commands.')];
        if ~isempty(result.Free)
            windows{end+1} = result.Free;
            labels(end+1) = "Free step (reused)";
        end
        for index = 1:numel(windows)
            spectrum = windows{index}.Spectrum;
            semilogy(spectrum.FrequencyHz, spectrum.MeanPowerDensity, 'DisplayName', labels(index));
            hold on;
        end
        xlabel('Frequency (Hz)'); ylabel('PSD (rad^2/Hz)'); grid on; legend('show');
        nexttile;
        plot(commands, [clamped.MeanPitchShiftRadians], '-o');
        xlabel('Command (us)'); ylabel('Mean pitch shift (rad)'); grid on;
        title('Pitch shift relative to the clamped motor-off hold');
        end
    end

    methods (Static, Access = private)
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
