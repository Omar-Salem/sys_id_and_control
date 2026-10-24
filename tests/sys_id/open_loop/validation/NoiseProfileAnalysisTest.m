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
    end
end
