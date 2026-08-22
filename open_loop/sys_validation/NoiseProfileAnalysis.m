classdef NoiseProfileAnalysis
    properties (Access = private)
        Policy
        Config
        Protocol
    end

    methods
        function obj = NoiseProfileAnalysis(policy, cfg, protocol)
        arguments
            policy
            cfg
            protocol
        end

        obj.Policy = policy;
        obj.Config = cfg;
        obj.Protocol = protocol;
        end

        function result = run(obj)
        cfg = obj.Config;
        settings = obj.build_settings();
        inputLevels = obj.validate_input_levels(obj.Policy.build_input_levels(cfg));
        profile = NoiseProfileAnalysis.build_profile( ...
            cfg.actuator, ...
            inputLevels, ...
            settings);

        obj.print_acquisition_summary(inputLevels, settings);
        rawRun = core.RunAcquisition.acquire_raw_run( ...
            cfg, ...
            obj.Protocol, ...
            profile.InputVector, ...
            "noise profile steady holds");
        core.RunValidator.validate_finite_vector( ...
            rawRun.y, ...
            "y", ...
            "noise profile steady holds");

        tSeconds = core.RunData.elapsed_time_seconds(rawRun.t);
        yMeasured = rawRun.y(:);
        segmentStats = NoiseProfileAnalysis.calculate_segment_stats( ...
            tSeconds, ...
            yMeasured, ...
            profile, ...
            settings);
        spectrum = NoiseProfileAnalysis.calculate_noise_spectrum( ...
            tSeconds, ...
            yMeasured, ...
            segmentStats, ...
            settings);
        metrics = NoiseProfileAnalysis.calculate_metrics( ...
            yMeasured, ...
            segmentStats, ...
            settings, ...
            spectrum);
        metrics.DifferentiatedOutputDiagnostic = ...
            NoiseProfileAnalysis.calculate_differentiated_output_diagnostic( ...
            cfg, ...
            segmentStats, ...
            settings, ...
            spectrum);
        checks = NoiseProfileAnalysis.build_checks(metrics);
        passed = NoiseProfileAnalysis.have_all_checks_passed(checks);
        verdict = NoiseProfileAnalysis.classify_verdict( ...
            metrics.NoiseBandRatio, ...
            passed);

        result = struct( ...
            "RawRun", rawRun, ...
            "TimeSeconds", tSeconds, ...
            "MeasuredInput", rawRun.u(:), ...
            "MeasuredOutput", yMeasured, ...
            "Profile", profile, ...
            "SegmentStats", segmentStats, ...
            "Spectrum", spectrum, ...
            "Metrics", metrics, ...
            "Checks", checks, ...
            "Verdict", verdict, ...
            "Passed", passed);

        obj.print_summary(result);
        NoiseProfileAnalysis.plot_noise_profile( ...
            result, ...
            cfg.actuator.units, ...
            cfg.output.units);
        NoiseProfileAnalysis.plot_noise_spectrum( ...
            result, ...
            cfg.output.units);

        if ~passed
            error("NoiseProfile:ChecksFailed", ...
                "Noise profile failed. See summary above.");
        end
        end
    end

    methods (Access = private)
        function settings = build_settings(obj)
        settings = struct( ...
            "SampleRateHz", obj.Config.mcu.sampleRateHz, ...
            "HoldDurationSeconds", 2.0, ...
            "SteadyWindowFraction", 0.40, ...
            "NoiseBandSigmaMultiplier", 3.0, ...
            "MaximumNoiseBandRatio", 0.10, ...
            "MinimumResponseToNoiseRatio", 9.0, ...
            "MinimumPsdSampleCount", 8);
        end

        function inputLevels = validate_input_levels(obj, inputLevels)
        inputLevels = core.ActuatorInput.cast_actuator_input_values( ...
            obj.Config.actuator, ...
            inputLevels);
        inputLevels = unique(inputLevels(:), "stable");

        if numel(inputLevels) >= 2
            return
        end

        error("NoiseProfile:InsufficientInputLevels", ...
            "Noise profile policy must provide at least two command levels.");
        end

        function print_acquisition_summary(obj, inputLevels, settings)
        cfg = obj.Config;
        fprintf("\n===================================================\n");
        fprintf("    SENSOR NOISE PROFILE                            \n");
        fprintf("===================================================\n");
        fprintf("MCU endpoint              : %s:%d\n", ...
            core.Firmware.describe_mcu_endpoint(cfg.mcu), ...
            cfg.mcu.port);
        fprintf("Sample rate               : %.2f Hz\n", settings.SampleRateHz);
        fprintf("Command levels            : %s %s\n", ...
            NoiseProfileAnalysis.format_number_path(inputLevels), ...
            cfg.actuator.units);
        fprintf("Hold duration             : %.2f s\n", ...
            settings.HoldDurationSeconds);
        fprintf("Steady window             : final %.0f%% of each hold\n", ...
            100 * settings.SteadyWindowFraction);
        fprintf("===================================================\n\n");
        end

        function print_summary(obj, result)
        cfg = obj.Config;
        metrics = result.Metrics;
        checks = result.Checks;

        fprintf("\n===================================================\n");
        fprintf("    SENSOR NOISE PROFILE SUMMARY                    \n");
        fprintf("===================================================\n");
        fprintf("Status                    : %s\n", ...
            core.StatusText.format(result.Verdict));
        NoiseProfileAnalysis.print_result( ...
            checks.OutputFinite, ...
            "finite output", ...
            sprintf("%.0f/%.0f samples are finite", ...
                metrics.FiniteOutputCount, ...
                metrics.OutputSampleCount));
        NoiseProfileAnalysis.print_result( ...
            checks.ResponseSpanUsable, ...
            "response span usable", ...
            sprintf("response span %.4g %s; minimum %.4g %s", ...
                metrics.ResponseSpan, ...
                cfg.output.units, ...
                metrics.MinimumUsableResponseSpan, ...
                cfg.output.units));
        NoiseProfileAnalysis.print_result( ...
            checks.NoiseAcceptable, ...
            "steady noise acceptable", ...
            sprintf("worst robust sigma %.4g %s; %.0f-sigma band %.4g %s = %.2f%% of response", ...
                metrics.WorstRobustSigma, ...
                cfg.output.units, ...
                metrics.NoiseBandSigmaMultiplier, ...
                metrics.NoiseBand, ...
                cfg.output.units, ...
                100 * metrics.NoiseBandRatio));
        fprintf("RMS noise p95             : %.4g %s\n", ...
            metrics.RmsNoiseP95, ...
            cfg.output.units);
        fprintf("Worst steady drift span   : %.4g %s (%.2f%% of response)\n", ...
            metrics.WorstDriftSpan, ...
            cfg.output.units, ...
            100 * metrics.WorstDriftRatio);
        fprintf("Worst residual lag-1 corr : %.3f\n", ...
            metrics.WorstLagOneCorrelation);
        if ~isempty(result.Spectrum.FrequencyHz)
            fprintf("PSD peak                  : %.4g %s^2/Hz at %.4g Hz\n", ...
                metrics.PsdPeakPowerDensity, ...
                cfg.output.units, ...
                metrics.PsdPeakFrequencyHz);
            fprintf("PSD integrated RMS        : %.4g %s (%.4g Hz resolution)\n", ...
                metrics.PsdIntegratedRms, ...
                cfg.output.units, ...
                metrics.PsdFrequencyResolutionHz);
        end
        NoiseProfileAnalysis.print_differentiated_output_diagnostic( ...
            metrics.DifferentiatedOutputDiagnostic, ...
            cfg.output.units);
        fprintf("===================================================\n");
        end
    end

    methods (Static, Access = private)
        function profile = build_profile(actuatorCfg, inputLevels, settings)
        samplesPerLevel = max(8, ceil( ...
            settings.HoldDurationSeconds * settings.SampleRateHz));
        inputVector = repelem(inputLevels(:), samplesPerLevel);
        inputVector = core.ActuatorInput.cast_actuator_input_values( ...
            actuatorCfg, ...
            inputVector);
        levelCount = numel(inputLevels);

        profile = struct( ...
            "InputVector", inputVector, ...
            "InputLevels", inputLevels(:), ...
            "SamplesPerLevel", samplesPerLevel, ...
            "SegmentStartIndices", ((0:(levelCount - 1)) * samplesPerLevel + 1).', ...
            "SegmentEndIndices", ((1:levelCount) * samplesPerLevel).');
        end

        function segmentStats = calculate_segment_stats( ...
                tSeconds, yMeasured, profile, settings)
        segmentCount = numel(profile.InputLevels);
        segmentStats = repmat( ...
            NoiseProfileAnalysis.make_empty_segment_stats(), ...
            segmentCount, ...
            1);

        for segmentIndex = 1:segmentCount
            steadyIndices = NoiseProfileAnalysis.select_steady_indices( ...
                profile, ...
                segmentIndex, ...
                settings.SteadyWindowFraction);
            steadyTimeSeconds = tSeconds(steadyIndices);
            steadyOutput = yMeasured(steadyIndices);
            residual = NoiseProfileAnalysis.calculate_detrended_residual( ...
                steadyTimeSeconds, ...
                steadyOutput);

            segmentStats(segmentIndex) = struct( ...
                "InputLevel", profile.InputLevels(segmentIndex), ...
                "SteadyStartIndex", steadyIndices(1), ...
                "SteadyEndIndex", steadyIndices(end), ...
                "SteadyMedian", median(steadyOutput), ...
                "RobustSigma", NoiseProfileAnalysis.calculate_robust_sigma(residual), ...
                "RmsNoise", sqrt(mean(residual .^ 2)), ...
                "P95AbsoluteResidual", ...
                    NoiseProfileAnalysis.calculate_local_percentile(abs(residual), 95), ...
                "DriftSlope", NoiseProfileAnalysis.calculate_drift_slope( ...
                    steadyTimeSeconds, ...
                    steadyOutput), ...
                "DriftSpan", NoiseProfileAnalysis.calculate_drift_span( ...
                    steadyTimeSeconds, ...
                    steadyOutput), ...
                "LagOneCorrelation", ...
                    NoiseProfileAnalysis.calculate_lag_one_correlation(residual));
        end
        end

        function metrics = calculate_metrics( ...
                yMeasured, segmentStats, settings, spectrum)
        steadyMedians = [segmentStats.SteadyMedian].';
        robustSigmas = [segmentStats.RobustSigma].';
        rmsNoises = [segmentStats.RmsNoise].';
        driftSpans = [segmentStats.DriftSpan].';
        lagOneCorrelations = abs([segmentStats.LagOneCorrelation].');
        responseSpan = NoiseProfileAnalysis.calculate_finite_range(steadyMedians);
        typicalRobustSigma = NoiseProfileAnalysis.calculate_finite_median(robustSigmas);
        worstRobustSigma = NoiseProfileAnalysis.calculate_finite_max(robustSigmas);
        noiseBand = settings.NoiseBandSigmaMultiplier * worstRobustSigma;
        minimumUsableResponseSpan = max( ...
            settings.MinimumResponseToNoiseRatio * typicalRobustSigma, ...
            NoiseProfileAnalysis.calculate_numerical_floor(yMeasured));

        metrics = struct( ...
            "OutputSampleCount", numel(yMeasured), ...
            "FiniteOutputCount", sum(isfinite(yMeasured)), ...
            "ResponseSpan", responseSpan, ...
            "TypicalRobustSigma", typicalRobustSigma, ...
            "WorstRobustSigma", worstRobustSigma, ...
            "NoiseBandSigmaMultiplier", settings.NoiseBandSigmaMultiplier, ...
            "NoiseBand", noiseBand, ...
            "NoiseBandRatio", core.RunData.calculate_safe_ratio( ...
                noiseBand, ...
                responseSpan), ...
            "RmsNoiseP95", NoiseProfileAnalysis.calculate_local_percentile( ...
                rmsNoises, ...
                95), ...
            "WorstDriftSpan", NoiseProfileAnalysis.calculate_finite_max(driftSpans), ...
            "WorstDriftRatio", core.RunData.calculate_safe_ratio( ...
                NoiseProfileAnalysis.calculate_finite_max(driftSpans), ...
                responseSpan), ...
            "WorstLagOneCorrelation", ...
                NoiseProfileAnalysis.calculate_finite_max(lagOneCorrelations), ...
            "PsdPeakFrequencyHz", spectrum.PeakFrequencyHz, ...
            "PsdPeakPowerDensity", spectrum.PeakPowerDensity, ...
            "PsdIntegratedRms", spectrum.IntegratedRms, ...
            "PsdFrequencyResolutionHz", spectrum.FrequencyResolutionHz, ...
            "MinimumUsableResponseSpan", minimumUsableResponseSpan, ...
            "MaximumNoiseBandRatio", settings.MaximumNoiseBandRatio);
        end

        function diagnostic = calculate_differentiated_output_diagnostic( ...
                cfg, segmentStats, settings, spectrum)
        diagnostic = NoiseProfileAnalysis.make_empty_differentiated_output_diagnostic();
        signalType = OutputSignalType.from_config_value(cfg.output.signalType);

        if signalType ~= OutputSignalType.Differentiated
            return
        end

        robustSigmas = [segmentStats.RobustSigma].';
        rmsNoises = [segmentStats.RmsNoise].';
        lagOneCorrelations = abs([segmentStats.LagOneCorrelation].');
        countsPerRevolution = ...
            NoiseProfileAnalysis.read_encoder_counts_per_revolution(cfg);
        oneCountVelocityQuantum = ...
            NoiseProfileAnalysis.calculate_one_count_velocity_quantum( ...
            countsPerRevolution, ...
            settings.SampleRateHz);
        worstNoiseBand = settings.NoiseBandSigmaMultiplier * ...
            NoiseProfileAnalysis.calculate_finite_max(robustSigmas);
        rmsNoiseP95 = NoiseProfileAnalysis.calculate_local_percentile( ...
            rmsNoises, ...
            95);
        [highFrequencyRmsRatio, chatterBandStartHz] = ...
            NoiseProfileAnalysis.calculate_high_frequency_rms_ratio( ...
            spectrum, ...
            settings.SampleRateHz);

        diagnostic = struct( ...
            "Enabled", true, ...
            "HasEncoderConfig", isfinite(countsPerRevolution), ...
            "CountsPerRevolution", countsPerRevolution, ...
            "OneCountVelocityQuantum", oneCountVelocityQuantum, ...
            "WorstNoiseBandToCountQuantumRatio", ...
                core.RunData.calculate_safe_ratio( ...
                worstNoiseBand, ...
                oneCountVelocityQuantum), ...
            "RmsNoiseP95ToCountQuantumRatio", ...
                core.RunData.calculate_safe_ratio( ...
                rmsNoiseP95, ...
                oneCountVelocityQuantum), ...
            "HighFrequencyRmsRatio", highFrequencyRmsRatio, ...
            "ChatterBandStartHz", chatterBandStartHz, ...
            "PsdPeakNyquistFraction", ...
                NoiseProfileAnalysis.calculate_psd_peak_nyquist_fraction( ...
                spectrum, ...
                settings.SampleRateHz), ...
            "WorstLagOneCorrelation", ...
                NoiseProfileAnalysis.calculate_finite_max(lagOneCorrelations));
        end

        function print_differentiated_output_diagnostic(diagnostic, outputUnits)
        if ~diagnostic.Enabled
            return
        end

        fprintf("Differentiated output diagnostic:\n");

        if diagnostic.HasEncoderConfig
            fprintf("  one-count velocity quantum : %.4g %s at %.4g counts/rev\n", ...
                diagnostic.OneCountVelocityQuantum, ...
                outputUnits, ...
                diagnostic.CountsPerRevolution);
            fprintf("  quantization visibility    : %s; 3-sigma noise %.3fx quantum, RMS p95 %.3fx quantum\n", ...
                NoiseProfileAnalysis.quantization_visibility_text( ...
                diagnostic.WorstNoiseBandToCountQuantumRatio), ...
                diagnostic.WorstNoiseBandToCountQuantumRatio, ...
                diagnostic.RmsNoiseP95ToCountQuantumRatio);
        else
            fprintf("  quantization visibility    : unavailable; configure encoder.countsPerRevolution\n");
        end

        fprintf("  high-frequency chatter     : %s; upper-band RMS %.1f%% of total from %.4g Hz\n", ...
            NoiseProfileAnalysis.high_frequency_chatter_text( ...
            diagnostic.HighFrequencyRmsRatio), ...
            100 * diagnostic.HighFrequencyRmsRatio, ...
            diagnostic.ChatterBandStartHz);
        fprintf("  PSD peak location          : %.1f%% of Nyquist\n", ...
            100 * diagnostic.PsdPeakNyquistFraction);
        fprintf("  estimator memory           : %s; worst lag-1 corr %.3f\n", ...
            NoiseProfileAnalysis.estimator_memory_text( ...
            diagnostic.WorstLagOneCorrelation), ...
            diagnostic.WorstLagOneCorrelation);
        end

        function spectrum = calculate_noise_spectrum( ...
                tSeconds, yMeasured, segmentStats, settings)
        spectrum = NoiseProfileAnalysis.make_empty_noise_spectrum();
        segmentCount = numel(segmentStats);
        segmentPowerDensity = [];
        segmentInputLevels = [];

        for segmentIndex = 1:segmentCount
            steadyIndices = segmentStats(segmentIndex).SteadyStartIndex: ...
                segmentStats(segmentIndex).SteadyEndIndex;
            steadyTimeSeconds = tSeconds(steadyIndices);
            steadyOutput = yMeasured(steadyIndices);
            residual = NoiseProfileAnalysis.calculate_detrended_residual( ...
                steadyTimeSeconds, ...
                steadyOutput);

            [frequencyHz, powerDensity] = ...
                NoiseProfileAnalysis.calculate_one_sided_psd( ...
                residual, ...
                settings.SampleRateHz, ...
                settings.MinimumPsdSampleCount);

            if isempty(frequencyHz)
                continue
            end

            if isempty(spectrum.FrequencyHz)
                spectrum.FrequencyHz = frequencyHz;
            end

            powerDensity = NoiseProfileAnalysis.align_power_density_to_grid( ...
                frequencyHz, ...
                powerDensity, ...
                spectrum.FrequencyHz);
            segmentPowerDensity = [segmentPowerDensity, powerDensity]; %#ok<AGROW>
            segmentInputLevels = [ ...
                segmentInputLevels; ...
                segmentStats(segmentIndex).InputLevel]; %#ok<AGROW>
        end

        if isempty(segmentPowerDensity)
            return
        end

        meanPowerDensity = ...
            NoiseProfileAnalysis.calculate_row_finite_mean(segmentPowerDensity);
        [peakFrequencyHz, peakPowerDensity] = ...
            NoiseProfileAnalysis.calculate_peak_psd( ...
            spectrum.FrequencyHz, ...
            meanPowerDensity);

        spectrum.MeanPowerDensity = meanPowerDensity;
        spectrum.SegmentPowerDensity = segmentPowerDensity;
        spectrum.SegmentInputLevels = segmentInputLevels;
        spectrum.PeakFrequencyHz = peakFrequencyHz;
        spectrum.PeakPowerDensity = peakPowerDensity;
        spectrum.IntegratedRms = ...
            NoiseProfileAnalysis.calculate_psd_integrated_rms( ...
            spectrum.FrequencyHz, ...
            meanPowerDensity);
        spectrum.FrequencyResolutionHz = ...
            NoiseProfileAnalysis.calculate_frequency_resolution( ...
            spectrum.FrequencyHz);
        end

        function checks = build_checks(metrics)
        checks = struct( ...
            "OutputFinite", metrics.FiniteOutputCount == metrics.OutputSampleCount, ...
            "ResponseSpanUsable", ...
                metrics.ResponseSpan > metrics.MinimumUsableResponseSpan, ...
            "NoiseAcceptable", ...
                metrics.NoiseBandRatio <= metrics.MaximumNoiseBandRatio);
        end

        function passed = have_all_checks_passed(checks)
        passed = checks.OutputFinite && ...
            checks.ResponseSpanUsable && ...
            checks.NoiseAcceptable;
        end

        function verdict = classify_verdict(noiseBandRatio, passed)
        if ~passed
            verdict = "FAIL";
            return
        end

        if noiseBandRatio <= 0.01
            verdict = "EXCELLENT";
        elseif noiseBandRatio <= 0.05
            verdict = "ACCEPTABLE";
        else
            verdict = "MARGINAL";
        end
        end

        function steadyIndices = select_steady_indices( ...
                profile, segmentIndex, steadyWindowFraction)
        segmentStartIndex = profile.SegmentStartIndices(segmentIndex);
        segmentEndIndex = profile.SegmentEndIndices(segmentIndex);
        segmentSampleCount = segmentEndIndex - segmentStartIndex + 1;
        steadySampleCount = max(3, round(segmentSampleCount * steadyWindowFraction));
        steadyStartIndex = segmentEndIndex - steadySampleCount + 1;
        steadyIndices = steadyStartIndex:segmentEndIndex;
        end

        function residual = calculate_detrended_residual(tSeconds, values)
        [~, residual] = NoiseProfileAnalysis.calculate_linear_trend_and_residual( ...
            tSeconds, ...
            values);
        end

        function [trend, residual] = calculate_linear_trend_and_residual( ...
                tSeconds, values)
        values = values(:);
        tSeconds = tSeconds(:) - tSeconds(1);

        if numel(values) < 2 || max(tSeconds) <= 0
            trend = repmat(median(values), size(values));
            residual = values - trend;
            return
        end

        coefficients = polyfit(tSeconds, values, 1);
        trend = polyval(coefficients, tSeconds);
        residual = values - trend;
        end

        function slope = calculate_drift_slope(tSeconds, values)
        values = values(:);
        tSeconds = tSeconds(:) - tSeconds(1);

        if numel(values) < 2 || max(tSeconds) <= 0
            slope = 0;
            return
        end

        coefficients = polyfit(tSeconds, values, 1);
        slope = coefficients(1);
        end

        function driftSpan = calculate_drift_span(tSeconds, values)
        slope = NoiseProfileAnalysis.calculate_drift_slope(tSeconds, values);
        tSeconds = tSeconds(:);
        driftSpan = abs(slope) * (max(tSeconds) - min(tSeconds));
        end

        function correlation = calculate_lag_one_correlation(values)
        values = values(:);
        if numel(values) < 3
            correlation = nan;
            return
        end

        firstValues = values(1:end - 1);
        secondValues = values(2:end);
        validMask = isfinite(firstValues) & isfinite(secondValues);
        firstValues = firstValues(validMask);
        secondValues = secondValues(validMask);

        if numel(firstValues) < 3
            correlation = nan;
            return
        end

        firstValues = firstValues - mean(firstValues);
        secondValues = secondValues - mean(secondValues);
        denominator = norm(firstValues) * norm(secondValues);

        if denominator <= eps
            correlation = nan;
            return
        end

        correlation = (firstValues.' * secondValues) / denominator;
        end

        function [frequencyHz, powerDensity] = calculate_one_sided_psd( ...
                values, sampleRateHz, minimumSampleCount)
        values = NoiseProfileAnalysis.select_finite_values(values);
        sampleCount = numel(values);

        if sampleCount < minimumSampleCount || sampleRateHz <= 0
            frequencyHz = zeros(0, 1);
            powerDensity = zeros(0, 1);
            return
        end

        values = values - mean(values);
        window = NoiseProfileAnalysis.build_hann_window(sampleCount);
        windowPower = sum(window .^ 2);

        if windowPower <= eps
            frequencyHz = zeros(0, 1);
            powerDensity = zeros(0, 1);
            return
        end

        spectrum = fft(values .* window);
        twoSidedPowerDensity = ...
            (abs(spectrum) .^ 2) ./ (sampleRateHz * windowPower);

        if rem(sampleCount, 2) == 0
            lastFrequencyIndex = sampleCount / 2 + 1;
            powerDensity = twoSidedPowerDensity(1:lastFrequencyIndex);
            if numel(powerDensity) > 2
                powerDensity(2:(end - 1)) = 2 * powerDensity(2:(end - 1));
            end
        else
            lastFrequencyIndex = (sampleCount + 1) / 2;
            powerDensity = twoSidedPowerDensity(1:lastFrequencyIndex);
            if numel(powerDensity) > 1
                powerDensity(2:end) = 2 * powerDensity(2:end);
            end
        end

        frequencyHz = ((0:(numel(powerDensity) - 1)).' * sampleRateHz) / ...
            sampleCount;
        powerDensity = powerDensity(:);
        end

        function window = build_hann_window(sampleCount)
        if sampleCount <= 1
            window = ones(sampleCount, 1);
            return
        end

        sampleIndices = (0:(sampleCount - 1)).';
        window = 0.5 - 0.5 * cos( ...
            2 * pi * sampleIndices / (sampleCount - 1));
        end

        function powerDensity = align_power_density_to_grid( ...
                sourceFrequencyHz, sourcePowerDensity, targetFrequencyHz)
        if numel(sourceFrequencyHz) == numel(targetFrequencyHz) && ...
                all(abs(sourceFrequencyHz(:) - targetFrequencyHz(:)) <= ...
                sqrt(eps))
            powerDensity = sourcePowerDensity(:);
            return
        end

        powerDensity = interp1( ...
            sourceFrequencyHz(:), ...
            sourcePowerDensity(:), ...
            targetFrequencyHz(:), ...
            "linear", ...
            nan);
        end

        function meanValues = calculate_row_finite_mean(values)
        meanValues = nan(size(values, 1), 1);

        for rowIndex = 1:size(values, 1)
            finiteValues = NoiseProfileAnalysis.select_finite_values( ...
                values(rowIndex, :).');
            if isempty(finiteValues)
                continue
            end

            meanValues(rowIndex) = mean(finiteValues);
        end
        end

        function [peakFrequencyHz, peakPowerDensity] = calculate_peak_psd( ...
                frequencyHz, powerDensity)
        frequencyHz = frequencyHz(:);
        powerDensity = powerDensity(:);
        positiveFrequencyMask = frequencyHz > 0 & isfinite(powerDensity);

        if ~any(positiveFrequencyMask)
            peakFrequencyHz = nan;
            peakPowerDensity = nan;
            return
        end

        candidateFrequencyHz = frequencyHz(positiveFrequencyMask);
        candidatePowerDensity = powerDensity(positiveFrequencyMask);
        [peakPowerDensity, peakIndex] = max(candidatePowerDensity);
        peakFrequencyHz = candidateFrequencyHz(peakIndex);
        end

        function integratedRms = calculate_psd_integrated_rms( ...
                frequencyHz, powerDensity)
        validMask = isfinite(frequencyHz(:)) & isfinite(powerDensity(:));
        frequencyHz = frequencyHz(validMask);
        powerDensity = powerDensity(validMask);

        if numel(frequencyHz) < 2
            integratedRms = nan;
            return
        end

        integratedPower = trapz(frequencyHz, powerDensity);
        integratedRms = sqrt(max(0, integratedPower));
        end

        function resolutionHz = calculate_frequency_resolution(frequencyHz)
        frequencyHz = NoiseProfileAnalysis.select_finite_values(frequencyHz);

        if numel(frequencyHz) < 2
            resolutionHz = nan;
            return
        end

        resolutionHz = median(diff(frequencyHz));
        end

        function countsPerRevolution = read_encoder_counts_per_revolution(cfg)
        countsPerRevolution = nan;
        encoder = NoiseProfileAnalysis.read_encoder_config(cfg);

        if isempty(encoder)
            return
        end

        if ~NoiseProfileAnalysis.struct_has_member(encoder, ...
                "countsPerRevolution")
            return
        end

        candidateCountsPerRevolution = encoder.countsPerRevolution;
        if isscalar(candidateCountsPerRevolution) && ...
                isfinite(candidateCountsPerRevolution) && ...
                candidateCountsPerRevolution > 0
            countsPerRevolution = candidateCountsPerRevolution;
        end
        end

        function encoder = read_encoder_config(cfg)
        encoder = [];

        if NoiseProfileAnalysis.struct_has_member(cfg, "output")
            output = cfg.output;

            if NoiseProfileAnalysis.struct_has_member(output, "encoder")
                encoder = output.encoder;
                return
            end
        end

        if NoiseProfileAnalysis.struct_has_member(cfg, "encoder")
            encoder = cfg.encoder;
        end
        end

        function oneCountVelocityQuantum = calculate_one_count_velocity_quantum( ...
                countsPerRevolution, sampleRateHz)
        if ~isfinite(countsPerRevolution) || countsPerRevolution <= 0 || ...
                ~isfinite(sampleRateHz) || sampleRateHz <= 0
            oneCountVelocityQuantum = nan;
            return
        end

        oneCountVelocityQuantum = 2 * pi * sampleRateHz / countsPerRevolution;
        end

        function [highFrequencyRmsRatio, chatterBandStartHz] = ...
                calculate_high_frequency_rms_ratio(spectrum, sampleRateHz)
        nyquistFrequencyHz = sampleRateHz / 2;
        chatterBandStartHz = nyquistFrequencyHz / 2;
        frequencyHz = spectrum.FrequencyHz(:);
        powerDensity = spectrum.MeanPowerDensity(:);
        validMask = isfinite(frequencyHz) & isfinite(powerDensity) & ...
            frequencyHz > 0;

        frequencyHz = frequencyHz(validMask);
        powerDensity = powerDensity(validMask);

        if numel(frequencyHz) < 2
            highFrequencyRmsRatio = nan;
            return
        end

        totalPower = trapz(frequencyHz, powerDensity);
        highFrequencyMask = frequencyHz >= chatterBandStartHz;

        if totalPower <= eps || ~any(highFrequencyMask)
            highFrequencyRmsRatio = 0;
            return
        end

        highFrequencyPower = trapz( ...
            frequencyHz(highFrequencyMask), ...
            powerDensity(highFrequencyMask));
        highFrequencyRmsRatio = sqrt(max(0, highFrequencyPower) / totalPower);
        end

        function peakNyquistFraction = calculate_psd_peak_nyquist_fraction( ...
                spectrum, sampleRateHz)
        nyquistFrequencyHz = sampleRateHz / 2;

        if ~isfinite(spectrum.PeakFrequencyHz) || ...
                ~isfinite(nyquistFrequencyHz) || nyquistFrequencyHz <= 0
            peakNyquistFraction = nan;
            return
        end

        peakNyquistFraction = spectrum.PeakFrequencyHz / nyquistFrequencyHz;
        end

        function sigma = calculate_robust_sigma(values)
        values = NoiseProfileAnalysis.select_finite_values(values);

        if isempty(values)
            sigma = nan;
            return
        end

        medianValue = median(values);
        sigma = 1.4826 * median(abs(values - medianValue));

        if sigma <= eps
            sigma = std(values, 0);
        end
        end

        function value = calculate_local_percentile(values, percentile)
        values = sort(NoiseProfileAnalysis.select_finite_values(values), "ascend");

        if isempty(values)
            value = nan;
            return
        end

        if isscalar(values)
            value = values(1);
            return
        end

        position = 1 + (numel(values) - 1) * percentile / 100;
        lowerIndex = floor(position);
        upperIndex = ceil(position);

        if lowerIndex == upperIndex
            value = values(lowerIndex);
            return
        end

        fraction = position - lowerIndex;
        value = values(lowerIndex) + fraction * ...
            (values(upperIndex) - values(lowerIndex));
        end

        function value = calculate_finite_min(values)
        values = NoiseProfileAnalysis.select_finite_values(values);

        if isempty(values)
            value = nan;
            return
        end

        value = min(values);
        end

        function value = calculate_finite_max(values)
        values = NoiseProfileAnalysis.select_finite_values(values);

        if isempty(values)
            value = nan;
            return
        end

        value = max(values);
        end

        function value = calculate_finite_median(values)
        values = NoiseProfileAnalysis.select_finite_values(values);

        if isempty(values)
            value = nan;
            return
        end

        value = median(values);
        end

        function value = calculate_finite_range(values)
        value = NoiseProfileAnalysis.calculate_finite_max(values) - ...
            NoiseProfileAnalysis.calculate_finite_min(values);
        end

        function floorValue = calculate_numerical_floor(values)
        values = NoiseProfileAnalysis.select_finite_values(values);

        if isempty(values)
            floorValue = eps;
            return
        end

        floorValue = max(eps, 1e-9 * max([1; abs(values)]));
        end

        function values = select_finite_values(values)
        values = values(:);
        values = values(isfinite(values));
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end

        function stats = make_empty_segment_stats()
        stats = struct( ...
            "InputLevel", nan, ...
            "SteadyStartIndex", nan, ...
            "SteadyEndIndex", nan, ...
            "SteadyMedian", nan, ...
            "RobustSigma", nan, ...
            "RmsNoise", nan, ...
            "P95AbsoluteResidual", nan, ...
            "DriftSlope", nan, ...
            "DriftSpan", nan, ...
            "LagOneCorrelation", nan);
        end

        function spectrum = make_empty_noise_spectrum()
        spectrum = struct( ...
            "FrequencyHz", zeros(0, 1), ...
            "MeanPowerDensity", zeros(0, 1), ...
            "SegmentPowerDensity", zeros(0, 0), ...
            "SegmentInputLevels", zeros(0, 1), ...
            "PeakFrequencyHz", nan, ...
            "PeakPowerDensity", nan, ...
            "IntegratedRms", nan, ...
            "FrequencyResolutionHz", nan);
        end

        function diagnostic = make_empty_differentiated_output_diagnostic()
        diagnostic = struct( ...
            "Enabled", false, ...
            "HasEncoderConfig", false, ...
            "CountsPerRevolution", nan, ...
            "OneCountVelocityQuantum", nan, ...
            "WorstNoiseBandToCountQuantumRatio", nan, ...
            "RmsNoiseP95ToCountQuantumRatio", nan, ...
            "HighFrequencyRmsRatio", nan, ...
            "ChatterBandStartHz", nan, ...
            "PsdPeakNyquistFraction", nan, ...
            "WorstLagOneCorrelation", nan);
        end

        function text = quantization_visibility_text(noiseBandRatio)
        if isfinite(noiseBandRatio) && noiseBandRatio < 1
            text = "below one encoder-count quantum";
            return
        end

        text = "at or above one encoder-count quantum";
        end

        function text = high_frequency_chatter_text(highFrequencyRmsRatio)
        if ~isfinite(highFrequencyRmsRatio)
            text = "unavailable";
            return
        end

        if highFrequencyRmsRatio < 0.5
            text = "not upper-band dominated";
            return
        end

        text = "upper-band dominated";
        end

        function text = estimator_memory_text(lagOneCorrelation)
        if ~isfinite(lagOneCorrelation)
            text = "unavailable";
            return
        end

        if lagOneCorrelation < 0.5
            text = "low";
            return
        end

        if lagOneCorrelation < 0.8
            text = "moderate";
            return
        end

        text = "strong";
        end

        function print_result(passed, label, detail)
        fprintf("  [%s] %s -- %s\n", ...
            core.StatusText.pass_fail(passed), ...
            label, ...
            detail);
        end

        function text = format_number_path(values)
        values = values(:);
        parts = strings(numel(values), 1);

        for valueIndex = 1:numel(values)
            parts(valueIndex) = sprintf("%.4g", values(valueIndex));
        end

        text = strjoin(parts, " -> ");
        end

        function plot_noise_profile(result, actuatorUnits, outputUnits)
        segmentStats = result.SegmentStats;
        [steadyTimeSegments, steadyOutputSegments, trendSegments, ...
            residualTimeSegments, residualSegments, allResiduals] = ...
            NoiseProfileAnalysis.calculate_plot_segments(result);

        figure("Name", "Sensor Noise Profile", "NumberTitle", "off");

        subplot(4, 1, 1);
        stairs(result.TimeSeconds, result.MeasuredInput, ...
            "Color", [0.45 0.45 0.45], "LineWidth", 1.1);
        ylabel(sprintf("Input (%s)", actuatorUnits));
        title("Noise Profile Command Holds");
        grid on;

        subplot(4, 1, 2);
        plot(result.TimeSeconds, result.MeasuredOutput, "b", "LineWidth", 1.1);
        hold on;
        for segmentIndex = 1:numel(segmentStats)
            plot( ...
                steadyTimeSegments{segmentIndex}, ...
                steadyOutputSegments{segmentIndex}, ...
                "k", ...
                "LineWidth", ...
                1.4);
            plot( ...
                steadyTimeSegments{segmentIndex}, ...
                trendSegments{segmentIndex}, ...
                "r--", ...
                "LineWidth", ...
                1.2);
        end
        ylabel(sprintf("Output (%s)", outputUnits));
        title("Steady Windows With Linear Trend");
        grid on;

        subplot(4, 1, 3);
        hold on;
        for segmentIndex = 1:numel(segmentStats)
            plot( ...
                residualTimeSegments{segmentIndex}, ...
                residualSegments{segmentIndex}, ...
                "LineWidth", ...
                1.0);
        end
        yline(0, "--k");
        ylabel(sprintf("Residual (%s)", outputUnits));
        title("Detrended Steady Residuals");
        grid on;

        subplot(4, 1, 4);
        histogram(allResiduals, 30, "FaceColor", [0.85 0.325 0.098]);
        xlabel(sprintf("Residual (%s)", outputUnits));
        ylabel("Count");
        title(sprintf( ...
            "Pooled Noise Distribution (variance %.4g)", ...
            var(allResiduals)));
        grid on;

        figure("Name", "Sensor Noise Profile Summary", "NumberTitle", "off");
        bar( ...
            [segmentStats.InputLevel].', ...
            [segmentStats.RobustSigma].');
        xlabel(sprintf("Actuator input (%s)", actuatorUnits));
        ylabel(sprintf("Robust sigma (%s)", outputUnits));
        title("Steady Residual Noise by Command");
        grid on;
        end

        function plot_noise_spectrum(result, outputUnits)
        spectrum = result.Spectrum;

        if isempty(spectrum.FrequencyHz)
            return
        end

        plotMask = spectrum.FrequencyHz > 0 & ...
            isfinite(spectrum.MeanPowerDensity);

        if ~any(plotMask)
            return
        end

        figure("Name", "Sensor Noise Power Spectral Density", ...
            "NumberTitle", "off");
        hold on;

        segmentLine = gobjects(0);
        for segmentIndex = 1:size(spectrum.SegmentPowerDensity, 2)
            segmentPowerDensity = spectrum.SegmentPowerDensity(:, segmentIndex);
            segmentMask = spectrum.FrequencyHz > 0 & ...
                isfinite(segmentPowerDensity);

            if ~any(segmentMask)
                continue
            end

            currentLine = semilogy( ...
                spectrum.FrequencyHz(segmentMask), ...
                segmentPowerDensity(segmentMask), ...
                "Color", ...
                [0.75 0.75 0.75], ...
                "LineWidth", ...
                0.8);

            if isempty(segmentLine)
                segmentLine = currentLine;
            end
        end

        meanLine = semilogy( ...
            spectrum.FrequencyHz(plotMask), ...
            spectrum.MeanPowerDensity(plotMask), ...
            "b", ...
            "LineWidth", ...
            1.8);
        xline(spectrum.PeakFrequencyHz, "--r", "LineWidth", 1.0);

        xlabel("Frequency (Hz)");
        ylabel(sprintf("PSD (%s^2/Hz)", outputUnits));
        title(sprintf( ...
            "Detrended Steady Residual PSD (peak %.4g Hz)", ...
            spectrum.PeakFrequencyHz));
        grid on;

        if isempty(segmentLine)
            legend(meanLine, "Mean PSD", "Location", "best");
            return
        end

        legend( ...
            [segmentLine, meanLine], ...
            ["Per-command PSD", "Mean PSD"], ...
            "Location", ...
            "best");
        end

        function [steadyTimeSegments, steadyOutputSegments, trendSegments, ...
                residualTimeSegments, residualSegments, allResiduals] = ...
                calculate_plot_segments(result)
        segmentStats = result.SegmentStats;
        steadyTimeSegments = cell(numel(segmentStats), 1);
        steadyOutputSegments = cell(numel(segmentStats), 1);
        trendSegments = cell(numel(segmentStats), 1);
        residualTimeSegments = cell(numel(segmentStats), 1);
        residualSegments = cell(numel(segmentStats), 1);
        allResiduals = [];

        for segmentIndex = 1:numel(segmentStats)
            steadyIndices = segmentStats(segmentIndex).SteadyStartIndex: ...
                segmentStats(segmentIndex).SteadyEndIndex;
            steadyTimeSeconds = result.TimeSeconds(steadyIndices);
            steadyOutput = result.MeasuredOutput(steadyIndices);
            [trend, residual] = ...
                NoiseProfileAnalysis.calculate_linear_trend_and_residual( ...
                steadyTimeSeconds, ...
                steadyOutput);

            steadyTimeSegments{segmentIndex} = steadyTimeSeconds;
            steadyOutputSegments{segmentIndex} = steadyOutput;
            trendSegments{segmentIndex} = trend;
            residualTimeSegments{segmentIndex} = steadyTimeSeconds;
            residualSegments{segmentIndex} = residual;
            allResiduals = [allResiduals; residual]; %#ok<AGROW>
        end
        end
    end
end
