classdef NoiseProfileAnalysisTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function prepareEnvironment(~)
        setup_sys_id_paths;
        end
    end

    methods (Test)
        function measuresKnownVibrationRmsAndSpectralPeak(testCase)
        sampleRateHz = 200;
        time = (0:1999).' / sampleRateHz;
        stream = RandStream('mt19937ar', 'Seed', 17);
        amplitude = .04;
        noiseSigma = .005;
        output = 1.6 + amplitude * sin(2*pi*20*time) + ...
            noiseSigma * randn(stream, size(time));

        result = NoiseProfileAnalysis.analyze_window(time, output, sampleRateHz, 30);

        expectedRms = sqrt(amplitude^2 / 2 + noiseSigma^2);
        testCase.verifyEqual(result.RmsNoise, expectedRms, 'RelTol', .03);
        testCase.verifyEqual(result.Spectrum.PeakFrequencyHz, 20, 'AbsTol', .1);
        testCase.verifyEqual(result.Spectrum.IntegratedRms, expectedRms, 'RelTol', .05);
        testCase.verifyTrue(result.Spectrum.SpectralBandResolved);
        testCase.verifyEqual(result.Spectrum.SegmentInBandRms, amplitude / sqrt(2), ...
            'RelTol', .05);
        end

        function preservesApparentPitchMeanWhileRemovingDriftFromNoise(testCase)
        sampleRateHz = 100;
        time = (0:999).' / sampleRateHz;
        output = 1.6 + .05*time + .01*cos(2*pi*10*time);

        result = NoiseProfileAnalysis.analyze_window(time, output, sampleRateHz, 20);

        testCase.verifyEqual(result.Mean, mean(output), 'AbsTol', 1e-12);
        testCase.verifyGreaterThan(result.Mean, 1.8);
        testCase.verifyEqual(mean(result.Residual), 0, 'AbsTol', 1e-12);
        testCase.verifyEqual(result.RmsNoise, .01 / sqrt(2), 'RelTol', .001);
        testCase.verifyGreaterThan(result.DriftSpan, .49);
        end

        function independentWindowsKeepTheirOwnFrequencyResolution(testCase)
        sampleRateHz = 200;
        shortTime = (0:399).' / sampleRateHz;
        longTime = (0:1599).' / sampleRateHz;

        shortResult = NoiseProfileAnalysis.analyze_window( ...
            shortTime, sin(2*pi*20*shortTime), sampleRateHz, .5);
        longResult = NoiseProfileAnalysis.analyze_window( ...
            longTime, sin(2*pi*20*longTime), sampleRateHz, .5);

        testCase.verifyEqual(shortResult.Spectrum.FrequencyResolutionHz, .5);
        testCase.verifyEqual(longResult.Spectrum.FrequencyResolutionHz, .125);
        testCase.verifyNumElements(shortResult.Spectrum.FrequencyHz, 201);
        testCase.verifyNumElements(longResult.Spectrum.FrequencyHz, 801);
        testCase.verifyFalse(shortResult.Spectrum.SpectralBandResolved);
        testCase.verifyTrue(isnan(shortResult.Spectrum.SegmentInBandRms));
        testCase.verifyTrue(longResult.Spectrum.SpectralBandResolved);
        testCase.verifyTrue(isfinite(longResult.Spectrum.SegmentInBandRms));
        end

        function rejectsInsufficientSamples(testCase)
        time = (0:6).' / 100;
        testCase.verifyError(@() NoiseProfileAnalysis.analyze_window( ...
            time, ones(size(time)), 100, 10), ...
            'NoiseProfile:InsufficientSpectrumSamples');
        end

        function rejectsMismatchedTimeAndOutput(testCase)
        testCase.verifyError(@() NoiseProfileAnalysis.analyze_window( ...
            (0:9).' / 100, ones(9, 1), 100, 10), ...
            'NoiseProfile:WindowLengthMismatch');
        end

        function sharedAssessmentAcceptsCleanSignal(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.01, 15, 2);

        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);

        testCase.verifyTrue(result.SignalIsClean);
        testCase.verifyEqual(result.Metrics.ResponseSpan, 1, 'AbsTol', 1e-12);
        NoiseProfileAnalysis.require_clean_signal(result);
        end

        function totalNoiseFailureIsIndependentOfInBandNoise(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.1, 15, 2);

        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);

        testCase.verifyFalse(result.SignalIsClean);
        testCase.verifyFalse(result.Checks.NoiseAmplitudeClean);
        testCase.verifyTrue(result.Checks.InBandNoiseClean);
        testCase.verifyTrue(result.Checks.ResponseSpanUsable);
        testCase.verifyError(@() NoiseProfileAnalysis.require_clean_signal(result), ...
            'NoiseProfile:SignalNotClean');
        end

        function inBandNoiseFailureIsIndependentOfTotalNoise(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.04, 1, 2);

        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);

        testCase.verifyFalse(result.SignalIsClean);
        testCase.verifyTrue(result.Checks.NoiseAmplitudeClean);
        testCase.verifyFalse(result.Checks.InBandNoiseClean);
        testCase.verifyError(@() NoiseProfileAnalysis.require_clean_signal(result), ...
            'NoiseProfile:SignalNotClean');
        end

        function unresolvedBandFailsSharedAssessment(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.01, 15, .05);

        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);

        testCase.verifyFalse(result.SignalIsClean);
        testCase.verifyFalse(result.Checks.SpectralBandResolved);
        testCase.verifyFalse(result.Checks.InBandNoiseClean);
        testCase.verifyError(@() NoiseProfileAnalysis.require_clean_signal(result), ...
            'NoiseProfile:SignalNotClean');
        end

        function unusableResponseSpanFailsSharedAssessment(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.01, 15, 2);
        stats(2).SteadyMedian = stats(1).SteadyMedian;

        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);

        testCase.verifyFalse(result.SignalIsClean);
        testCase.verifyFalse(result.Checks.ResponseSpanUsable);
        testCase.verifyError(@() NoiseProfileAnalysis.require_clean_signal(result), ...
            'NoiseProfile:SignalNotClean');
        end

        function sharedAssessmentRejectsNonfiniteOutput(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.01, 15, 2);
        output(end) = NaN;

        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);

        testCase.verifyFalse(result.SignalIsClean);
        testCase.verifyFalse(result.Checks.OutputFinite);
        testCase.verifyError(@() NoiseProfileAnalysis.require_clean_signal(result), ...
            'NoiseProfile:SignalNotClean');
        end

        function sharedAssessmentUsesConfiguredLimits(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.04, 1, 2);
        cfg.validation.noiseProfile.maximumInBandNoiseToResponseSpanRatio = .04;
        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);
        testCase.verifyTrue(result.SignalIsClean);

        cfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio = .01;
        result = NoiseProfileAnalysis.assess_signal(cfg, output, stats, spectrum);
        testCase.verifyFalse(result.Checks.NoiseAmplitudeClean);
        end

        function sharedAssessmentValidatesConfiguredLimits(testCase)
        [cfg, output, stats, spectrum] = ...
            NoiseProfileAnalysisTest.assessment_fixture(.01, 15, 2);
        invalidCfg = cfg;
        invalidCfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio = 0;
        testCase.verifyError(@() NoiseProfileAnalysis.assess_signal( ...
            invalidCfg, output, stats, spectrum), ...
            'NoiseProfile:InvalidNoiseRatioLimit');
        invalidCfg = cfg;
        invalidCfg.validation.noiseProfile.maximumInBandNoiseToResponseSpanRatio = NaN;
        testCase.verifyError(@() NoiseProfileAnalysis.assess_signal( ...
            invalidCfg, output, stats, spectrum), ...
            'NoiseProfile:InvalidInBandNoiseRatioLimit');
        invalidCfg = cfg;
        invalidCfg.mcu.sampleRateHz = -1;
        testCase.verifyError(@() NoiseProfileAnalysis.assess_signal( ...
            invalidCfg, output, stats, spectrum), ...
            'NoiseProfile:InvalidSampleRate');
        end
    end

    methods (Static, Access = private)
        function [cfg, output, stats, spectrum] = assessment_fixture( ...
                amplitude, frequencyHz, spectralBandUpperHz)
        sampleRateHz = 100;
        cfg = struct('mcu', struct('sampleRateHz', sampleRateHz), ...
            'validation', struct('noiseProfile', struct( ...
            'maximumRmsNoiseToResponseSpanRatio', .05, ...
            'maximumInBandNoiseToResponseSpanRatio', .02)));
        time = (0:999).' / sampleRateHz;
        offOutput = 1.6 + .001*sin(2*pi*15*time);
        freeOutput = .6 + amplitude*sin(2*pi*frequencyHz*time);
        off = NoiseProfileAnalysis.analyze_window( ...
            time, offOutput, sampleRateHz, spectralBandUpperHz);
        free = NoiseProfileAnalysis.analyze_window( ...
            time, freeOutput, sampleRateHz, spectralBandUpperHz);
        output = [offOutput; freeOutput];
        stats = [off; free];
        spectrum = free.Spectrum;
        end
    end
end
