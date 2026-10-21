classdef RepeatabilityAnalysisTest < matlab.unittest.TestCase
    methods (Test)
        function preservesInclusivePercentilesAndPeakLocation(testCase)
        time = (0:3).' / 10;
        center = [10; 20; 30; 40];
        scatter = [1; 2; 3; 4];
        output = center + scatter * [-2 -1 0 1 2];
        metrics = RepeatabilityAnalysis.calculate_metrics(time, output);
        testCase.verifyEqual(metrics.EnsembleCenter, center);
        testCase.verifyEqual(metrics.StandardDeviationProfile, 1.4826 * scatter, ...
            'AbsTol', 1e-12);
        testCase.verifyEqual(metrics.TimeLocalStdP95, 1.4826 * 3.85, 'AbsTol', 1e-12);
        testCase.verifyEqual(metrics.TimeLocalStdP99, 1.4826 * 3.97, 'AbsTol', 1e-12);
        testCase.verifyEqual(metrics.TimeLocalStdMaximum, 1.4826 * 4, 'AbsTol', 1e-12);
        testCase.verifyEqual(metrics.ResponseSpan, 30);
        testCase.verifyEqual(metrics.PeakDeviation, 8);
        testCase.verifyEqual(metrics.PeakDeviationIndex, 4);
        testCase.verifyEqual(metrics.PeakDeviationTimeSeconds, 0.3, 'AbsTol', 1e-12);
        testCase.verifyEqual(metrics.RepeatabilityNoisePercent, 100 * 1.4826 * 3.85 / 30, ...
            'AbsTol', 1e-12);
        testCase.verifyEqual(metrics.PeakDeviationPercent, 100 * 8 / 30, 'AbsTol', 1e-12);
        end

        function unusableResponseRetainsNonfiniteRatios(testCase)
        metrics = RepeatabilityAnalysis.calculate_metrics((0:2).', ones(3, 5));
        testCase.verifyEqual(metrics.ResponseSpan, 0);
        testCase.verifyTrue(isnan(metrics.RepeatabilityNoisePercent));
        testCase.verifyTrue(isnan(metrics.PeakDeviationPercent));
        end

        function nonfiniteScatterIsNotSilentlyOmitted(testCase)
        output = (1:4).' + [-2 -1 0 1 2];
        output(end, :) = NaN;
        metrics = RepeatabilityAnalysis.calculate_metrics((0:3).', output);
        testCase.verifyTrue(isnan(metrics.TimeLocalStdP95));
        testCase.verifyTrue(isnan(metrics.TimeLocalStdP99));
        end

        function oneSamplePreservesScalarPercentiles(testCase)
        metrics = RepeatabilityAnalysis.calculate_metrics(0, [-2 -1 0 1 2]);
        testCase.verifyEqual(metrics.TimeLocalStdP95, 1.4826, 'AbsTol', 1e-12);
        testCase.verifyEqual(metrics.TimeLocalStdP99, 1.4826, 'AbsTol', 1e-12);
        end
    end
end
