classdef NoiseProfileAnalysis
    properties (Constant, Access=private)
        FreeWindowCount = 3
    end
    properties (Access = private)
        Policy
        Config
        Protocol
        AcquireRun
        SystemDynamics
    end

    methods
        function obj = NoiseProfileAnalysis(policy, cfg, protocol, systemDynamics, acquireRun)
        arguments
            policy
            cfg
            protocol
            systemDynamics
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Policy = policy;
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.AcquireRun = acquireRun;
        obj.SystemDynamics = systemDynamics;
        end

        function profile = plan(obj)
        settings = obj.build_settings();
        inputLevels = obj.validate_input_levels( ...
            obj.Policy.build_input_levels(obj.Config));
        profile = NoiseProfileAnalysis.build_profile( ...
            obj.Config.actuators, inputLevels, settings);
        end

        function result = run(obj)
        settings = obj.build_settings();
        profile = obj.plan();
        inputLevels = profile.BaseInputLevels;
        obj.print_acquisition_summary(inputLevels, settings);

        rawRun = obj.AcquireRun( ...
            obj.Config, obj.Protocol, profile.InputVector, ...
            "noise profile steady holds");
        acquisition.RunValidator.validate_finite_vector( ...
            signals.RunData.operational_outputs(rawRun, obj.Config), "y", "noise profile steady holds");
        timeSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
        measuredOutput = signals.RunData.primary_output(rawRun);
        segmentStats = NoiseProfileAnalysis.analyze_segments( ...
            timeSeconds, measuredOutput, profile, settings);
        spectrum = NoiseProfileAnalysis.analyze_spectrum(segmentStats, settings);
        assessment = NoiseProfileAnalysis.assess_signal( ...
            obj.Config, measuredOutput, segmentStats, spectrum);

        result = struct( ...
            "RawRun", rawRun, ...
            "RepeatCount", settings.RepeatCount, ...
            "TimeSeconds", timeSeconds, ...
            "MeasuredInput", rawRun.u(:), ...
            "MeasuredOutput", measuredOutput, ...
            "Profile", profile, ...
            "SegmentStats", segmentStats, ...
            "Spectrum", spectrum, ...
            "Metrics", assessment.Metrics, ...
            "Checks", assessment.Checks, ...
            "SignalIsClean", assessment.SignalIsClean);
        obj.print_summary(result);
        end
    end

    methods (Static)
        function result = assess_signal(cfg, output, stats, spectrum)
        settings = NoiseProfileAnalysis.build_quality_settings(cfg);
        metrics = NoiseProfileAnalysis.calculate_metrics( ...
            output, stats, spectrum, settings);
        checks = NoiseProfileAnalysis.build_checks(metrics);
        result = struct("Metrics", metrics, "Checks", checks, ...
            "SignalIsClean", checks.OutputFinite && ...
                checks.ResponseSpanUsable && checks.NoiseAmplitudeClean && ...
                checks.SpectralBandResolved && checks.InBandNoiseClean);
        end

        function require_clean_signal(noiseProfile)
        if noiseProfile.SignalIsClean
            return
        end

        failedCriteria = strings(0, 1);
        if ismember('SteadyStateEstablished', fieldnames(noiseProfile.Checks)) && ...
                ~noiseProfile.Checks.SteadyStateEstablished
            failedCriteria(end + 1) = "consecutive windows did not establish steady state";
        end
        if ismember('DynamicNoiseClean', fieldnames(noiseProfile.Checks)) && ...
                ~noiseProfile.Checks.DynamicNoiseClean
            failedCriteria(end + 1) = "dynamic noise trials exceed the response-variation limit";
        end
        if ~noiseProfile.Checks.OutputFinite
            failedCriteria(end + 1) = "output contains non-finite samples";
        end
        if ~noiseProfile.Checks.ResponseSpanUsable
            failedCriteria(end + 1) = "response span is too small relative to noise";
        end
        if ~noiseProfile.Checks.NoiseAmplitudeClean
            failedCriteria(end + 1) = "P95 RMS noise exceeds its response-span limit";
        end
        if ~noiseProfile.Checks.SpectralBandResolved
            failedCriteria(end + 1) = "plant bandwidth is unresolved by the noise-profile spectrum";
        elseif ~noiseProfile.Checks.InBandNoiseClean
            failedCriteria(end + 1) = "in-band RMS noise exceeds its response-span limit";
        end
        error("NoiseProfile:SignalNotClean", ...
            "Noise profile failed: %s. Review the measured signal and filter design before continuing.", ...
            char(strjoin(failedCriteria, ", ")));
        end

        function stats = analyze_window(timeSeconds, output, sampleRateHz, spectralBandUpperHz)
        arguments
            timeSeconds double {mustBeVector, mustBeFinite}
            output double {mustBeVector, mustBeFinite}
            sampleRateHz (1, 1) double {mustBePositive, mustBeFinite}
            spectralBandUpperHz (1, 1) double {mustBePositive, mustBeFinite}
        end
        timeSeconds = timeSeconds(:);
        output = output(:);
        sampleCount = numel(output);
        if numel(timeSeconds) ~= sampleCount
            error("NoiseProfile:WindowLengthMismatch", ...
                "Noise analysis requires matching time and output sample counts.");
        end
        if sampleCount < 8
            error("NoiseProfile:InsufficientSpectrumSamples", ...
                "Steady windows need at least 8 samples for spectral analysis.");
        end
        settings = struct( ...
            "SampleRateHz", sampleRateHz, ...
            "SteadyWindowFraction", 1, ...
            "SpectralBandUpperHz", min(spectralBandUpperHz, sampleRateHz / 2), ...
            "MinimumSpectralBandBinCount", 3, ...
            "MinimumPsdSampleCount", 8);
        profile = struct("InputLevels", 0, "SamplesPerLevel", sampleCount, ...
            "SegmentEndIndices", sampleCount, "RepeatIndices", 1, "LevelIndices", 1);
        stats = NoiseProfileAnalysis.analyze_segments( ...
            timeSeconds, output, profile, settings);
        stats.Mean = mean(output);
        stats.Spectrum = NoiseProfileAnalysis.analyze_spectrum(stats, settings);
        end

        function figureHandle = plot_dynamics_band( ...
                spectra, labels, steadyResiduals, systemDynamics, assessment, outputUnits)
        nyquistHz = spectra(1).SampleRateHz / 2;
        plantBandwidthHz = min(max(double(systemDynamics.BandwidthHz(:))), nyquistHz);
        confidenceBoundaryHz = assessment.Metrics.SpectralBandUpperHz;

        figureHandle = figure("Name", "Dynamics Band vs Measured Output", "NumberTitle", "off");
        layout = tiledlayout(figureHandle, 2, 1, "TileSpacing", "compact");
        amplitudeAxes = nexttile(layout);
        hold(amplitudeAxes, "on");
        amplitudeLines = gobjects(0, 1);
        for index = 1:numel(spectra)
            spectrum = spectra(index);
            % Plot each acquired window at its native frequency resolution.
            amplitudeLines = [amplitudeLines; plot(amplitudeAxes, ...
                spectrum.FrequencyHz, spectrum.LevelAmplitude, "LineWidth", 1.5)]; %#ok<AGROW>
        end
        amplitudeLimits = ylim(amplitudeAxes);
        fittedRegion = patch(amplitudeAxes, ...
            [0, plantBandwidthHz, plantBandwidthHz, 0], ...
            [amplitudeLimits(1), amplitudeLimits(1), amplitudeLimits(2), amplitudeLimits(2)], ...
            [1.00, 1.00, 1.00], "FaceAlpha", 0.20, "EdgeColor", "none");
        confidenceRegion = patch(amplitudeAxes, ...
            [plantBandwidthHz, confidenceBoundaryHz, confidenceBoundaryHz, plantBandwidthHz], ...
            [amplitudeLimits(1), amplitudeLimits(1), amplitudeLimits(2), amplitudeLimits(2)], ...
            [0.75, 0.00, 0.75], "FaceAlpha", 0.24, "EdgeColor", "none");
        uistack([fittedRegion, confidenceRegion], "bottom");
        legend(amplitudeAxes, [amplitudeLines; fittedRegion; confidenceRegion], ...
            [labels(:); "Fitted bandwidth"; "Upper confidence boundary"], ...
            "Location", "northeast");
        xlabel(amplitudeAxes, "Frequency (Hz)");
        ylabel(amplitudeAxes, sprintf("Amplitude (%s)", outputUnits));
        if assessment.Checks.SpectralBandResolved
            spectralGateSummary = sprintf( ...
                "0 to %.2f Hz RMS noise: %.2f%% of span (limit %.2f%%): %s", ...
                confidenceBoundaryHz, 100 * assessment.Metrics.InBandNoiseRatio, ...
                100 * assessment.Metrics.MaximumInBandNoiseToResponseSpanRatio, ...
                reporting.StatusText.pass_fail(assessment.Checks.InBandNoiseClean));
        else
            spectralGateSummary = "In-band spectral check failed: frequency resolution is insufficient";
        end
        title(amplitudeAxes, [ ...
            "Steady-window residual amplitude spectrum"; string(spectralGateSummary)]);
        grid(amplitudeAxes, "on");

        spectrogramAxes = nexttile(layout);
        axes(spectrogramAxes);
        pspectrum(steadyResiduals, spectra(1).SampleRateHz, ...
            "spectrogram", "TimeResolution", 0.1);
        hold(spectrogramAxes, "on");
        fittedBoundary = yline(spectrogramAxes, plantBandwidthHz, "-", ...
            "Color", [0.00, 0.00, 0.00], "LineWidth", 2.0);
        confidenceBoundary = yline(spectrogramAxes, confidenceBoundaryHz, "--", ...
            "Color", [0.75, 0.00, 0.75], "LineWidth", 2.0);
        legend(spectrogramAxes, [fittedBoundary; confidenceBoundary], ...
            ["Fitted bandwidth"; "Upper confidence boundary"], "Location", "northeast");
        title(spectrogramAxes, "Concatenated steady-window residual spectrogram");
        end
    end

    methods (Access = private)
        function settings = build_settings(obj)
        settings = NoiseProfileAnalysis.build_quality_settings(obj.Config);
        fittedBandwidthHz = double(obj.SystemDynamics.BandwidthHz(:));
        upperConfidenceBandwidthHz = double( ...
            obj.SystemDynamics.BandwidthUpperConfidenceHz(:));
        if isempty(fittedBandwidthHz) || isempty(upperConfidenceBandwidthHz) || ...
                any(~isfinite(fittedBandwidthHz)) || ...
                any(~isfinite(upperConfidenceBandwidthHz)) || ...
                any(fittedBandwidthHz <= 0) || any(upperConfidenceBandwidthHz <= 0)
            error("NoiseProfile:InvalidPlantBandwidth", ...
                "System dynamics must provide positive finite fitted and upper-confidence bandwidths.");
        end
        spectralBandUpperHz = min( ...
            max([fittedBandwidthHz; upperConfidenceBandwidthHz]), settings.SampleRateHz / 2);
        settings.HoldDurationSeconds = 2.0;
        settings.RepeatCount = 3;
        settings.SteadyWindowFraction = 0.40;
        settings.SpectralBandUpperHz = spectralBandUpperHz;
        settings.MinimumSpectralBandBinCount = 3;
        settings.MinimumPsdSampleCount = 8;
        end

        function inputLevels = validate_input_levels(obj, inputLevels)
        inputLevels = signals.ActuatorInput.cast_actuator_input_values( ...
            obj.Config.actuators, inputLevels);
        inputLevels = unique(inputLevels(:), "stable");
        if numel(inputLevels) < 2
            error("NoiseProfile:InsufficientInputLevels", ...
                "Noise profile policy must provide at least two command levels.");
        end
        end

        function print_acquisition_summary(obj, inputLevels, settings)
        fprintf("\n===================================================\n");
        fprintf("    OUTPUT NOISE PROFILE                            \n");
        fprintf("===================================================\n");
        fprintf("MCU endpoint              : %s:%d\n", ...
            acquisition.Firmware.describe_mcu_endpoint(obj.Config.mcu), ...
            obj.Config.mcu.port);
        fprintf("Sample rate               : %.2f Hz\n", settings.SampleRateHz);
        fprintf("Command levels            : %s %s\n", ...
            strjoin(compose("%.4g", inputLevels), " -> "), ...
            config.SignalConfig.primary_input_units(obj.Config));
        fprintf("Hold duration             : %.2f s\n", settings.HoldDurationSeconds);
        fprintf("Experiment repeats        : %.0f\n", settings.RepeatCount);
        fprintf("Steady window             : final %.0f%% of each hold\n", ...
            100 * settings.SteadyWindowFraction);
        fprintf("Noise gate band           : 0 to %.3f Hz (plant bandwidth CI)\n", ...
            settings.SpectralBandUpperHz);
        fprintf("===================================================\n\n");
        end

        function print_summary(obj, result)
        metrics = result.Metrics;
        outputUnits = config.SignalConfig.primary_output_units(obj.Config);
        fprintf("\n===================================================\n");
        fprintf("    OUTPUT NOISE PROFILE SUMMARY                    \n");
        fprintf("===================================================\n");
        fprintf("Signal clean              : %s\n", ...
            reporting.StatusText.pass_fail(result.SignalIsClean));
        fprintf("Response span             : %s %s\n", ...
            reporting.NumberText.format_readably(metrics.ResponseSpan), outputUnits);
        fprintf("Worst robust sigma        : %s %s\n", ...
            reporting.NumberText.format_readably(metrics.WorstRobustSigma), outputUnits);
        fprintf("P95 RMS noise ratio       : %.2f%% of response span\n", ...
            100 * metrics.RmsNoiseRatio);
        fprintf("Robust 3-sigma ratio      : %.2f%% of response span\n", ...
            100 * metrics.NoiseBandRatio);
        fprintf("RMS noise limit           : %s %s (%.1f%% of response span)\n", ...
            reporting.NumberText.format_readably(metrics.NoiseRmsLimit), outputUnits, ...
            100 * metrics.MaximumRmsNoiseToResponseSpanRatio);
        fprintf("P95 RMS noise criterion   : %s\n", ...
            reporting.StatusText.pass_fail( ...
            result.Checks.NoiseAmplitudeClean));
        if result.Checks.SpectralBandResolved
            fprintf("P95 in-band RMS noise     : %.2f%% of response span\n", ...
                100 * metrics.InBandNoiseRatio);
        else
            fprintf("P95 in-band RMS noise     : unresolved at this frequency resolution\n");
        end
        fprintf("In-band RMS noise limit   : %.1f%% of response span\n", ...
            100 * metrics.MaximumInBandNoiseToResponseSpanRatio);
        fprintf("In-band spectral resolution: %s\n", ...
            reporting.StatusText.pass_fail(result.Checks.SpectralBandResolved));
        fprintf("In-band spectral criterion: %s\n", ...
            reporting.StatusText.pass_fail(result.Checks.InBandNoiseClean));
        fprintf("Worst steady drift span   : %s %s\n", ...
            reporting.NumberText.format_readably(metrics.WorstDriftSpan), outputUnits);
        fprintf("Worst residual lag-1 corr : %.3f\n", ...
            metrics.WorstLagOneCorrelation);
        fprintf("PSD peak                  : %s %s^2/Hz at %s Hz\n", ...
            reporting.NumberText.format_readably(metrics.PsdPeakPowerDensity), outputUnits, ...
            reporting.NumberText.format_readably(metrics.PsdPeakFrequencyHz));
        fprintf("PSD integrated RMS        : %s %s\n", ...
            reporting.NumberText.format_readably(metrics.PsdIntegratedRms), outputUnits);
        fprintf("Upper-band noise RMS      : %.1f%% from %s Hz\n", ...
            100 * metrics.OutputQualityDiagnostic.HighFrequencyRmsRatio, ...
            reporting.NumberText.format_readably( ...
            metrics.OutputQualityDiagnostic.UpperBandStartHz));
        fprintf("===================================================\n");
        end
    end

    methods (Static, Access = private)
        function settings = build_quality_settings(cfg)
        maximumNoiseRatio = double( ...
            cfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio);
        maximumInBandNoiseRatio = double( ...
            cfg.validation.noiseProfile.maximumInBandNoiseToResponseSpanRatio);
        if ~isscalar(maximumNoiseRatio) || ~isfinite(maximumNoiseRatio) || ...
                maximumNoiseRatio <= 0
            error("NoiseProfile:InvalidNoiseRatioLimit", ...
                "validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio must be a positive finite scalar.");
        end
        if ~isscalar(maximumInBandNoiseRatio) || ...
                ~isfinite(maximumInBandNoiseRatio) || maximumInBandNoiseRatio <= 0
            error("NoiseProfile:InvalidInBandNoiseRatioLimit", ...
                "validation.noiseProfile.maximumInBandNoiseToResponseSpanRatio must be a positive finite scalar.");
        end
        sampleRateHz = double(cfg.mcu.sampleRateHz);
        if ~isscalar(sampleRateHz) || ~isfinite(sampleRateHz) || sampleRateHz <= 0
            error("NoiseProfile:InvalidSampleRate", ...
                "The configured MCU sample rate must be a positive finite scalar.");
        end
        settings = struct( ...
            "SampleRateHz", sampleRateHz, ...
            "NoiseBandSigmaMultiplier", 3.0, ...
            "MaximumRmsNoiseToResponseSpanRatio", maximumNoiseRatio, ...
            "MaximumInBandNoiseToResponseSpanRatio", maximumInBandNoiseRatio, ...
            "MinimumResponseToNoiseRatio", 9.0);
        end

        function profile = build_profile(actuatorCfg, inputLevels, settings)
        samplesPerLevel = max(8, ceil( ...
            settings.HoldDurationSeconds * settings.SampleRateHz));
        levelCount = numel(inputLevels);
        segmentCount = levelCount * settings.RepeatCount;
        inputVector = repmat(repelem(inputLevels, samplesPerLevel), ...
            settings.RepeatCount, 1);
        profile = struct( ...
            "InputVector", signals.ActuatorInput.cast_actuator_input_values( ...
                actuatorCfg, inputVector), ...
            "InputLevels", repmat(inputLevels, settings.RepeatCount, 1), ...
            "BaseInputLevels", inputLevels, ...
            "RepeatCount", settings.RepeatCount, ...
            "SamplesPerLevel", samplesPerLevel, ...
            "SegmentStartIndices", ((0:(segmentCount - 1)) * samplesPerLevel + 1).', ...
            "SegmentEndIndices", ((1:segmentCount) * samplesPerLevel).', ...
            "RepeatIndices", repelem((1:settings.RepeatCount).', levelCount), ...
            "LevelIndices", repmat((1:levelCount).', settings.RepeatCount, 1));
        end

        function stats = analyze_segments(timeSeconds, output, profile, settings)
        template = struct( ...
            "InputLevel", 0, "RepeatIndex", 0, "LevelIndex", 0, ...
            "SteadyStartIndex", 0, "SteadyEndIndex", 0, ...
            "SteadyMedian", 0, "RobustSigma", 0, "RmsNoise", 0, ...
            "DriftSpan", 0, "LagOneCorrelation", 0, ...
            "SteadyOutput", [], "Residual", []);
        stats = repmat(template, numel(profile.InputLevels), 1);
        steadySampleCount = max(3, round( ...
            profile.SamplesPerLevel * settings.SteadyWindowFraction));

        for segmentIndex = 1:numel(stats)
            segmentEnd = profile.SegmentEndIndices(segmentIndex);
            steadyStart = segmentEnd - steadySampleCount + 1;
            indices = steadyStart:segmentEnd;
            steadyTime = timeSeconds(indices);
            steadyOutput = output(indices);
            residual = detrend(steadyOutput, 1);
            robustSigma = 1.4826 * mad(residual, 1);
            driftFit = polyfit(steadyTime - steadyTime(1), steadyOutput, 1);
            lagCorrelation = 0;
            if std(residual) > 0
                correlationMatrix = corrcoef( ...
                    residual(1:end - 1), residual(2:end));
                lagCorrelation = correlationMatrix(1, 2);
            end
            stats(segmentIndex) = struct( ...
                "InputLevel", profile.InputLevels(segmentIndex), ...
                "RepeatIndex", profile.RepeatIndices(segmentIndex), ...
                "LevelIndex", profile.LevelIndices(segmentIndex), ...
                "SteadyStartIndex", steadyStart, ...
                "SteadyEndIndex", segmentEnd, ...
                "SteadyMedian", median(steadyOutput), ...
                "RobustSigma", robustSigma, ...
                "RmsNoise", rms(residual), ...
                "DriftSpan", abs(driftFit(1)) * range(steadyTime), ...
                "LagOneCorrelation", lagCorrelation, ...
                "SteadyOutput", steadyOutput, ...
                "Residual", residual);
        end
        end

        function spectrum = analyze_spectrum(segmentStats, settings)
        residuals = {segmentStats.Residual};
        sampleCount = min(cellfun(@numel, residuals));
        if sampleCount < settings.MinimumPsdSampleCount
            error("NoiseProfile:InsufficientSpectrumSamples", ...
                "Steady windows need at least %.0f samples for spectral analysis.", ...
                settings.MinimumPsdSampleCount);
        end
        segmentPowerDensity = zeros(floor(sampleCount / 2) + 1, numel(residuals));
        segmentAmplitude = zeros(size(segmentPowerDensity));
        for segmentIndex = 1:numel(residuals)
            residual = residuals{segmentIndex}(1:sampleCount);
            [segmentPowerDensity(:, segmentIndex), frequencyHz] = periodogram( ...
                residual, hann(sampleCount, "periodic"), sampleCount, ...
                settings.SampleRateHz, "onesided");
            segmentAmplitude(:, segmentIndex) = ...
                NoiseProfileAnalysis.calculate_single_sided_amplitude(residual);
        end
        meanPowerDensity = mean(segmentPowerDensity, 2);
        levelIndices = [segmentStats.LevelIndex].';
        levelCount = max(levelIndices);
        levelAmplitude = zeros(size(segmentAmplitude, 1), levelCount);
        for levelIndex = 1:levelCount
            levelAmplitude(:, levelIndex) = mean( ...
                segmentAmplitude(:, levelIndices == levelIndex), 2);
        end
        nonDcIndices = find(frequencyHz > 0);
        [peakPowerDensity, peakIndex] = max(meanPowerDensity(nonDcIndices));
        peakFrequencyHz = frequencyHz(nonDcIndices(peakIndex));
        spectralBandResolved = sum( ...
            frequencyHz <= settings.SpectralBandUpperHz) >= ...
            settings.MinimumSpectralBandBinCount;
        segmentInBandRms = nan(numel(residuals), 1);
        if spectralBandResolved
            for segmentIndex = 1:numel(residuals)
                inBandPower = NoiseProfileAnalysis.integrate_band_power( ...
                    frequencyHz, segmentPowerDensity(:, segmentIndex), ...
                    settings.SpectralBandUpperHz);
                segmentInBandRms(segmentIndex) = sqrt(inBandPower);
            end
        end

        spectrum = struct( ...
            "SampleRateHz", settings.SampleRateHz, ...
            "FrequencyHz", frequencyHz, ...
            "MeanPowerDensity", meanPowerDensity, ...
            "LevelAmplitude", levelAmplitude, ...
            "SegmentInBandRms", segmentInBandRms, ...
            "SpectralBandUpperHz", settings.SpectralBandUpperHz, ...
            "SpectralBandResolved", spectralBandResolved, ...
            "InputLevels", unique([segmentStats.InputLevel].', "stable"), ...
            "PeakFrequencyHz", peakFrequencyHz, ...
            "PeakPowerDensity", peakPowerDensity, ...
            "IntegratedRms", sqrt(trapz(frequencyHz, meanPowerDensity)), ...
            "FrequencyResolutionHz", frequencyHz(2) - frequencyHz(1));
        end

        function integratedPower = integrate_band_power( ...
                frequencyHz, powerDensity, upperFrequencyHz)
        insideBand = frequencyHz <= upperFrequencyHz;
        bandFrequencyHz = frequencyHz(insideBand);
        bandPowerDensity = powerDensity(insideBand);
        if bandFrequencyHz(end) < upperFrequencyHz
            bandFrequencyHz(end + 1, 1) = upperFrequencyHz;
            bandPowerDensity(end + 1, 1) = interp1( ...
                frequencyHz, powerDensity, upperFrequencyHz, "linear");
        end
        integratedPower = max(0, trapz(bandFrequencyHz, bandPowerDensity));
        end

        function amplitude = calculate_single_sided_amplitude(signal)
        sampleCount = numel(signal);
        fullAmplitude = abs(fft(signal) / sampleCount);
        amplitude = fullAmplitude(1:(floor(sampleCount / 2) + 1));
        if rem(sampleCount, 2) == 0
            amplitude(2:end - 1) = 2 * amplitude(2:end - 1);
        else
            amplitude(2:end) = 2 * amplitude(2:end);
        end
        end

        function metrics = calculate_metrics(output, stats, spectrum, settings)
        steadyMedians = [stats.SteadyMedian].';
        robustSigmas = [stats.RobustSigma].';
        rmsNoises = [stats.RmsNoise].';
        driftSpans = [stats.DriftSpan].';
        lagCorrelations = abs([stats.LagOneCorrelation].');
        responseSpan = range(steadyMedians);
        worstRobustSigma = max(robustSigmas);
        noiseBand = settings.NoiseBandSigmaMultiplier * worstRobustSigma;
        rmsNoiseP95 = prctile(rmsNoises, 95);
        inBandNoiseRmsP95 = NaN;
        inBandNoiseRatio = NaN;
        if spectrum.SpectralBandResolved
            inBandNoiseRmsP95 = prctile(spectrum.SegmentInBandRms, 95);
            inBandNoiseRatio = signals.RunData.calculate_safe_ratio( ...
                inBandNoiseRmsP95, responseSpan);
        end
        noiseBandRatio = signals.RunData.calculate_safe_ratio(noiseBand, responseSpan);
        rmsNoiseRatio = signals.RunData.calculate_safe_ratio(rmsNoiseP95, responseSpan);
        noiseRmsLimit = settings.MaximumRmsNoiseToResponseSpanRatio * ...
            responseSpan;
        upperBandStartHz = settings.SampleRateHz / 4;
        upperBand = spectrum.FrequencyHz >= upperBandStartHz;
        upperBandPower = trapz( ...
            spectrum.FrequencyHz(upperBand), spectrum.MeanPowerDensity(upperBand));
        totalPower = trapz(spectrum.FrequencyHz, spectrum.MeanPowerDensity);
        highFrequencyRmsRatio = 0;
        if totalPower > 0
            highFrequencyRmsRatio = sqrt(upperBandPower / totalPower);
        end
        metrics = struct( ...
            "OutputSampleCount", numel(output), ...
            "FiniteOutputCount", sum(isfinite(output)), ...
            "ResponseSpan", responseSpan, ...
            "TypicalRobustSigma", median(robustSigmas), ...
            "WorstRobustSigma", worstRobustSigma, ...
            "NoiseBandSigmaMultiplier", settings.NoiseBandSigmaMultiplier, ...
            "NoiseBand", noiseBand, ...
            "NoiseBandRatio", noiseBandRatio, ...
            "RmsNoiseP95", rmsNoiseP95, ...
            "RmsNoiseRatio", rmsNoiseRatio, ...
            "InBandNoiseRmsP95", inBandNoiseRmsP95, ...
            "InBandNoiseRatio", inBandNoiseRatio, ...
            "InBandNoiseLimit", settings.MaximumInBandNoiseToResponseSpanRatio * ...
                responseSpan, ...
            "MaximumInBandNoiseToResponseSpanRatio", ...
                settings.MaximumInBandNoiseToResponseSpanRatio, ...
            "SpectralBandUpperHz", spectrum.SpectralBandUpperHz, ...
            "SpectralBandResolved", spectrum.SpectralBandResolved, ...
            "EffectiveNoiseRatio", max(noiseBandRatio, rmsNoiseRatio), ...
            "WorstDriftSpan", max(driftSpans), ...
            "WorstDriftRatio", signals.RunData.calculate_safe_ratio( ...
                max(driftSpans), responseSpan), ...
            "WorstLagOneCorrelation", max(lagCorrelations), ...
            "PsdPeakFrequencyHz", spectrum.PeakFrequencyHz, ...
            "PsdPeakPowerDensity", spectrum.PeakPowerDensity, ...
            "PsdIntegratedRms", spectrum.IntegratedRms, ...
            "PsdFrequencyResolutionHz", spectrum.FrequencyResolutionHz, ...
            "MinimumUsableResponseSpan", max( ...
                settings.MinimumResponseToNoiseRatio * median(robustSigmas), ...
                sqrt(eps) * max(abs(output))), ...
            "MaximumRmsNoiseToResponseSpanRatio", ...
                settings.MaximumRmsNoiseToResponseSpanRatio, ...
            "NoiseRmsLimit", noiseRmsLimit, ...
            "OutputQualityDiagnostic", struct( ...
                "HighFrequencyRmsRatio", highFrequencyRmsRatio, ...
                "UpperBandStartHz", upperBandStartHz, ...
                "PsdPeakNyquistFraction", ...
                    spectrum.PeakFrequencyHz / (settings.SampleRateHz / 2), ...
                "WorstLagOneCorrelation", max(lagCorrelations)));
        end

        function checks = build_checks(metrics)
        checks = struct( ...
            "OutputFinite", metrics.FiniteOutputCount == metrics.OutputSampleCount, ...
            "ResponseSpanUsable", ...
                metrics.ResponseSpan > metrics.MinimumUsableResponseSpan, ...
            "NoiseAmplitudeClean", ...
                metrics.RmsNoiseP95 <= metrics.NoiseRmsLimit, ...
            "SpectralBandResolved", metrics.SpectralBandResolved, ...
            "InBandNoiseClean", metrics.SpectralBandResolved && ...
                isfinite(metrics.InBandNoiseRmsP95) && ...
                metrics.InBandNoiseRmsP95 <= metrics.InBandNoiseLimit);
        end

    end
    methods (Static)
        function capture = acquire_adaptive(cfg, protocol, dynamics, profile, assess, readRun, options)
        % assess(capture) returns SteadyState.Established, Reason and Diagnostics.
        arguments
            cfg struct
            protocol struct
            dynamics struct
            profile struct
            assess (1,1) function_handle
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
        fprintf('\nAdaptive free-step noise hold: %.0f %s; check after 3 windows of %.2f s, maximum %d windows (%.2f s powered plus command lead).\n', ...
            dynamics.StepCommand, config.SignalConfig.primary_input_units(cfg), width/fs, maximumWindows, ...
            (profile.SettlingSampleCount+maximumWindows*width)/fs);
        raw = readRun(cfg.mcu, protocol, dynamics.BaselineCommand, maximumSamples, ...
            lead, @command, @should_stop, ...
            @motor_off_remainder, ...
            'adaptive free-step noise profile');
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
            finalAssessment = assess(make_capture(raw,decisionEnd));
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
                        assess,1,observed);
                    job = pending;
                    assessmentCleanup = onCleanup(@() cancel(job));
                else
                    % Deterministic hardware-free simulation of window decisions.
                    assessment = assess(observed);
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
        function result = acquire_dynamic(cfg, protocol, dynamics, acquireRun)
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
        fprintf('\nDynamic noise profiling: %d independent bounded two-tone trials; %.2f s active, %.2f s reset before/after; %.0f to %.0f %s.\n', ...
            settings.runCount, activeCount/fs, resetCount/fs, min(active), max(active), ...
            config.SignalConfig.primary_input_units(cfg));
        for index = 1:settings.runCount
            fprintf('  Dynamic noise trial %d/%d\n', index, settings.runCount);
            runs{index} = acquireRun(cfg, protocol, commands, ...
                sprintf('dynamic noise trial %d/%d', index, settings.runCount));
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

    methods
        function capture = prepare_adaptive_free_capture(obj, acquireHold)
        arguments
            obj
            acquireHold (1, 1) function_handle = @NoiseProfileAnalysis.acquire_hold
        end
        dynamics = obj.SystemDynamics;
        capture = NoiseProfileAnalysis.step_capture(dynamics);
        fs = obj.Config.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        profile = obj.Policy.build_free_profile(obj.Config,dynamics);
        if numel(capture.SettledIndices) >= obj.FreeWindowCount*profile.WindowSampleCount
            existing = NoiseProfileAnalysis.analyze_captures(obj.Config, dynamics, capture);
            if existing.SteadyState.Established
                return
            end
        end
        capture = acquireHold(obj.Config, obj.Protocol, dynamics, profile);
        end

        function result = run_free_step(obj, freeCapture)
        arguments
            obj
            freeCapture struct = NoiseProfileAnalysis.step_capture(obj.SystemDynamics)
        end
        cfg = obj.Config;
        dynamics = obj.SystemDynamics;
        fs = cfg.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        validateattributes(bandHz, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(dynamics.SettlingTime, {'numeric'}, {'scalar', 'finite', 'nonnegative'});

        assessment = NoiseProfileAnalysis.analyze_captures(cfg, dynamics, freeCapture);
        off = assessment.Off;
        free = assessment.Free;
        if isempty(free)
            fprintf('Free-step noise unavailable: the existing capture has no usable settled window.\n');
        end

        summary = NoiseProfileAnalysis.summary_row( ...
            "Motor off", dynamics.BaselineCommand, off, fs);
        if ~isempty(free)
            summary = [summary; NoiseProfileAnalysis.summary_row( ...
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
        function capture = acquire_hold(cfg,protocol,dynamics,profile)
        assess=@(capture) NoiseProfileAnalysis.analyze_captures(cfg,dynamics,capture);
        capture=NoiseProfileAnalysis.acquire_adaptive(cfg,protocol,dynamics,profile,assess);
        end

        function result = analyze_captures(cfg, dynamics, freeCapture)
        arguments
            cfg struct
            dynamics struct
            freeCapture struct = NoiseProfileAnalysis.step_capture(dynamics)
        end
        % Shared analysis for live acquisition and causal filter replay.
        fs = cfg.mcu.sampleRateHz;
        bandHz = min(max([dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz]), fs/2);
        time = signals.RunData.elapsed_time_seconds(freeCapture.RawRun.t);
        output = signals.RunData.primary_output(freeCapture.RawRun);
        baseline = freeCapture.BaselineIndices;
        off = NoiseProfileAnalysis.analyze_window(time(baseline), output(baseline), fs, bandHz);
        free = [];
        settled = freeCapture.SettledIndices;
        poweredStart = find(double(freeCapture.RawRun.u(:)) == double(dynamics.StepCommand), 1);
        windowSampleCount = [];
        if ismember('WindowSampleCount', fieldnames(freeCapture))
            windowSampleCount = freeCapture.WindowSampleCount;
        end
        windows = NoiseProfileAnalysis.free_window_summary( ...
            time, output, settled, fs, bandHz, time(poweredStart), windowSampleCount);
        settings = cfg.validation.noiseProfile.steadyWindow;
        validateattributes(settings.minimumConsecutiveWindows, {'numeric'}, {'scalar', 'integer', '>=', 2, '<=', 3});
        validateattributes(settings.maximumDriftToResponseSpanRatio, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(settings.maximumRmsVariationFraction, {'numeric'}, {'scalar', 'finite', 'positive'});
        responseSpan = abs(median(output(settled))-off.Mean);
        selection = NoiseProfileAnalysis.select_steady_windows(windows, responseSpan, settings);
        steady = zeros(0, 1);
        if selection.Established
            edges = NoiseProfileAnalysis.window_edges(numel(settled), fs, bandHz, windowSampleCount);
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
                fixed = NoiseProfileAnalysis.select_steady_windows( ...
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
            free = NoiseProfileAnalysis.analyze_window(time(analysisIndices), output(analysisIndices), fs, bandHz);
        end
        stats = off;
        spectrum = off.Spectrum;
        if ~isempty(free)
            stats = [off; free];
            % Preserve the powered window's native frequency resolution.
            spectrum = free.Spectrum;
        end
        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);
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
        function plot_result(obj, result)
        windows = {result.Off};
        units=config.SignalConfig.primary_input_units(obj.Config);
        labels = compose("Baseline %.0f %s", obj.SystemDynamics.BaselineCommand,units);
        if ~isempty(result.Free)
            windows{end+1} = result.Free;
            labels(end+1) = compose("Free step %.0f %s", obj.SystemDynamics.StepCommand,units);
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
            count = max(1, min(NoiseProfileAnalysis.FreeWindowCount, floor(sampleCount/minimum)));
            edges = floor(linspace(0, sampleCount, count+1));
        else
            % Adaptive windows retain their original boundaries as the hold grows.
            edges = 0:windowSampleCount:sampleCount;
        end
        end

        function summary = free_window_summary(time, output, settled, fs, bandHz, stepStart, windowSampleCount)
        summary = table();
        if numel(settled) < 8
            return
        end
        edges = NoiseProfileAnalysis.window_edges(numel(settled), fs, bandHz, windowSampleCount);
        count = numel(edges)-1;
        rows = cell(count, 1);
        for index = 1:count
            indices = settled(edges(index)+1:edges(index+1));
            stats = NoiseProfileAnalysis.analyze_window(time(indices), output(indices), fs, bandHz);
            rows{index} = table(index, time(indices(1))-stepStart, ...
                time(indices(end))-stepStart, numel(indices)/fs, stats.Mean, ...
                stats.RmsNoise, stats.Spectrum.SegmentInBandRms, stats.DriftSpan, ...
                stats.Spectrum.FrequencyResolutionHz, stats.Spectrum.SpectralBandResolved, ...
                'VariableNames', {'Window', 'StartAfterStepSeconds', 'EndAfterStepSeconds', ...
                'WindowSeconds', 'MeanOutput', 'RmsNoise', 'InBandRms', ...
                'DriftSpan', 'FrequencyResolutionHz', 'SpectralBandResolved'});
        end
        summary = vertcat(rows{:});
        end

        function row = summary_row(condition, command, window, fs)
        row = table(condition, command, window.Mean, window.RmsNoise, ...
            window.Spectrum.SegmentInBandRms, numel(window.Residual)/fs, ...
            window.Spectrum.FrequencyResolutionHz, window.Spectrum.SpectralBandResolved, ...
            'VariableNames', {'Condition', 'Command', 'MeanOutput', ...
            'RmsNoise', 'InBandRms', ...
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
            rmsLimit = settings.maximumRmsVariationFraction*max(mean(tail.RmsNoise), tolerance);
            bandLimit = max(tolerance, settings.maximumRmsVariationFraction*mean(tail.InBandRms));
            drift = max(tail.DriftSpan);
            meanRange = range(tail.MeanOutput);
            rmsRange = range(tail.RmsNoise);
            bandRange = range(tail.InBandRms);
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
