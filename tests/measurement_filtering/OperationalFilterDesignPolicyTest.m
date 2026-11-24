classdef OperationalFilterDesignPolicyTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function prepareEnvironment(testCase)
        setup_sys_id_paths;
        testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
            fullfile(fileparts(mfilename('fullpath')), 'fixtures')));
        end
    end
    methods (Test)
        function dynamicBurstsTriggerDesignDespiteCleanSteadyHold(testCase)
        [policy, settings, requirements] = fixture(50);
        evidence = policy.prepare();
        testCase.verifyFalse(evidence.Assessment.Checks.DynamicNoiseClean);
        testCase.verifyTrue(evidence.Assessment.Checks.NoiseAmplitudeClean);
        result = measurement_filtering.MeasurementFilterDesigner(settings, requirements, policy).run();
        testCase.verifyEqual(result.Status, "ReadyForDeployment");
        testCase.verifyTrue(result.Assessment.Checks.DynamicNoiseClean);
        testCase.verifyLessThanOrEqual(result.Assessment.DynamicMetrics.NoiseRatio, .05);
        testCase.verifyTrue(any(result.Candidates.OperationalNoiseUtilization > 1));
        end

        function oneBadTrialCannotHideBehindFourMatchingTrials(testCase)
        [~,~,~,repeated]=fixture(.8);
        responses=repmat(sin((0:1499)'/100),1,5);
        responses(:,5)=responses(:,5)+1;
        metrics=measurement_filtering.OperationalNoiseAnalysis.measure(responses);
        testCase.verifyEqual(metrics.ResidualP95,0);
        testCase.verifyGreaterThan(metrics.NoiseRatio,.05);
        for index=1:5
            repeated.RawRuns{index}.y(repeated.ActiveIndices,:)=repmat(responses(:,index),1,2);
        end
        repeated.OutputMatrix=responses;
        limits=struct('maximumRmsNoiseToResponseSpanRatio',.05, ...
            'maximumInBandNoiseToResponseSpanRatio',.01);
        time=(0:5999)'/300;
        steady=GenericFilterReplayPolicy(double(time>=5),300,limits);
        policy=measurement_filtering.OperationalFilterDesignPolicy(steady,repeated,2,.05);
        evidence=policy.prepare();
        testCase.verifyFalse(evidence.Assessment.Checks.DynamicNoiseClean);
        end

        function inBandRunDifferencesCannotBeHiddenByFilter(testCase)
        [policy, settings, requirements] = fixture(.8);
        result = measurement_filtering.MeasurementFilterDesigner(settings, requirements, policy).run();
        testCase.verifyEqual(result.Status, "Rejected");
        testCase.verifyFalse(result.RequiresFirmwareValidation);
        testCase.verifyEmpty(result.SecondOrderSections);
        end

        function replayResetsEachRecordAndNeverUsesFilteredChannelAsRaw(testCase)
        [policy, ~, ~, repeated] = fixture(50);
        evidence = policy.prepare();
        sos = single([.2 0 0 1 -.8 0]);
        actual = policy.replay(sos, evidence.RawOutput);
        last = numel(evidence.RawOutput)-sum(cellfun(@(r) size(r.y,1), repeated.RawRuns));
        for index = 1:numel(repeated.RawRuns)
            raw = repeated.RawRuns{index}.y(:, 2);
            expected = measurement_filtering.MeasurementFilterDesigner.apply_filter(sos, raw);
            testCase.verifyEqual(actual(last+(1:numel(raw))), double(expected));
            last = last+numel(raw);
        end
        end
    end
end

function [policy, settings, requirements, repeated] = fixture(noiseFrequency)
fs = 300;
limits = struct('maximumRmsNoiseToResponseSpanRatio', .05, ...
    'maximumInBandNoiseToResponseSpanRatio', .01);
time = (0:5999).'/fs;
steady = GenericFilterReplayPolicy(double(time >= 5), fs, limits);
settings = struct('lowPassButterworthOrders', [2 4], 'lowPassFirOrders', [4 7], ...
    'lowPassMinimumCutoffToUsefulBandRatio', 3, 'cutoffCandidateCount', 12, ...
    'maximumPassbandLossDb', .25, 'maximumPhaseLagDegrees', 15, ...
    'minimumNoiseHeadroomFraction', 0, 'notchMaximumPeakCount', 1, ...
    'notchMinimumPeakToMedianRatio', 10, 'notchBandwidthToCenterRatios', [.02 .05]);
requirements = struct('SampleRateHz', fs, 'ProtectedBandUpperHz', 6, 'NoiseLimits', limits);
t = (0:1499).'/fs;
reset = zeros(300,1);
responses = zeros(1500,5);
runs = cell(5,1);
for index = 1:5
    signal = 1+sin(2*pi*.4*t);
    disturbance = .35*sin(2*pi*noiseFrequency*t+2*pi*index/5).*(t>2 & t<4);
    responses(:,index) = signal+disturbance;
    output = [reset; responses(:,index); reset];
    runs{index} = struct('y', [output, output]);
end
repeated = struct('RawRuns', {runs}, 'OutputMatrix', responses, ...
    'TimeSeconds', t, 'ActiveIndices', numel(reset)+(1:numel(t)), 'SampleRateHz', fs);
policy = measurement_filtering.OperationalFilterDesignPolicy(steady, repeated, 2, .05);
end
