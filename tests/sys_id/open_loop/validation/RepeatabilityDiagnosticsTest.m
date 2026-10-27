classdef RepeatabilityDiagnosticsTest < matlab.unittest.TestCase
    methods (Test)
        function identifiesDelayGainAndOffsetWithoutChangingGate(testCase)
        result = RepeatabilityDiagnosticsTest.fixture();
        time = result.TimeSeconds;
        result.OutputMatrix(:, 5) = .2+1.25*interp1(time, result.OutputMatrix(:, 1), time-.04, 'linear', 0);
        result.Metrics = RepeatabilityAnalysis.calculate_metrics(time, result.OutputMatrix);
        original = result.Metrics;
        diagnostics = RepeatabilityDiagnostics.run(result);
        row = diagnostics.RunTable(5, :);
        testCase.verifyEqual(row.DiagnosticLagSeconds, .04, 'AbsTol', 1e-12);
        testCase.verifyEqual(row.DiagnosticGain, 1.25, 'AbsTol', 1e-10);
        testCase.verifyEqual(row.DiagnosticOffset, .2, 'AbsTol', 1e-10);
        testCase.verifyLessThan(row.LagGainOffsetResidualRms, 1e-10);
        testCase.verifyGreaterThan(row.GainOffsetResidualRms, .01);
        testCase.verifyEqual(result.Metrics, original);
        testCase.verifyEqual(diagnostics.RunTable.DiagnosticLagSeconds(1:4), zeros(4, 1));
        end

        function exposesCommandMismatchBaselineMotionAndIrregularResidual(testCase)
        result = RepeatabilityDiagnosticsTest.fixture();
        result.RawRuns{3}.u(40) = 0;
        result.RawRuns{3}.y(1:20) = (0:19).'/100;
        result.RawRuns{3}.t(50:end) = result.RawRuns{3}.t(50:end)+1000;
        result.OutputMatrix(:, 3) = result.OutputMatrix(:, 3)+.1*sin(2*pi*17*result.TimeSeconds);
        result.Metrics = RepeatabilityAnalysis.calculate_metrics(result.TimeSeconds, result.OutputMatrix);
        diagnostics = RepeatabilityDiagnostics.run(result);
        row = diagnostics.RunTable(3, :);
        testCase.verifyEqual(row.CommandMismatchSamples, 1);
        testCase.verifyEqual(row.BaselineSlopePerSecond, 1, 'AbsTol', 1e-10);
        testCase.verifyGreaterThan(row.CadenceErrorRmsSeconds, 0);
        testCase.verifyGreaterThan(row.LagGainOffsetResidualRms, .05);
        testCase.verifyEqual(diagnostics.RunTable.CommandMismatchSamples([1 2 4 5]), zeros(4, 1));
        end
    end
    methods (Static, Access = private)
        function result = fixture()
        fs = 100;
        time = (0:999).'/fs;
        output = sin(2*pi*.7*time)+.3*sin(2*pi*1.3*time);
        result = struct('TimeSeconds', time, 'OutputMatrix', repmat(output, 1, 5), ...
            'Settings', struct('SampleRateHz', fs, 'ExcitationBandwidthHz', .7), ...
            'ResetInput', zeros(20, 1), 'AppliedInput', [zeros(20, 1); ones(1000, 1); zeros(20, 1)]);
        raw = struct('t', (0:1039).'*1e6/fs, 'u', result.AppliedInput, ...
            'y', [zeros(20, 1); output; zeros(20, 1)]);
        result.RawRuns = repmat({raw}, 5, 1);
        result.Metrics = RepeatabilityAnalysis.calculate_metrics(time, result.OutputMatrix);
        end
    end
end
