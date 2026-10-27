classdef MeasurementFilterDesignerTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function prepareEnvironment(testCase)
        setup_sys_id_paths;
        testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
            fullfile(fileparts(mfilename('fullpath')), 'fixtures')));
        end
    end
    methods (Test)
        function designsForGenericVoltageEvidence(testCase)
        settings = struct('lowPassButterworthOrders', [2 4], 'lowPassFirOrders', [4 7], ...
            'lowPassMinimumCutoffToUsefulBandRatio', 3, 'cutoffCandidateCount', 12, ...
            'maximumPassbandLossDb', .25, 'maximumPhaseLagDegrees', 15, ...
            'minimumNoiseHeadroomFraction', 0, 'notchMaximumPeakCount', 1, ...
            'notchMinimumPeakToMedianRatio', 10, 'notchBandwidthToCenterRatios', [.02 .05]);
        limits = struct('maximumRmsNoiseToResponseSpanRatio', .05, ...
            'maximumInBandNoiseToResponseSpanRatio', .01);
        fs = 300;
        time = (0:5999).'/fs;
        output = double(time >= 5)+.08*sin(2*pi*50*time).*(time >= 5);
        requirements = struct('SampleRateHz', fs, 'ProtectedBandUpperHz', 6, 'NoiseLimits', limits);
        policy = GenericFilterReplayPolicy(output, fs, limits);
        result = measurement_filtering.MeasurementFilterDesigner(settings, requirements, policy).run();
        testCase.verifyEqual(result.Status, "ReadyForDeployment");
        testCase.verifyTrue(result.Assessment.SignalIsClean);
        testCase.verifyTrue(any(result.Candidates.Family == "Windowed FIR LPF"));
        testCase.verifyTrue(any(result.Candidates.Family == "Butterworth notch"));
        report = evalc('measurement_filtering.MeasurementFilterDesignReport.print(result, settings, limits);');
        testCase.verifyTrue(contains(report, 'Noise limits'));
        end
    end
end
