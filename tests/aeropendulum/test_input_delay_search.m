function tests = test_input_delay_search
tests = functiontests(localfunctions);
end

function testWideIntervalUsesAtMostFiveRepresentativeDelays(testCase)
dynamics = struct('InputDelay',.3,'InputDelayLowerConfidence',.1,'InputDelayUpperConfidence',.6);
samples = model_fitting.InputDelaySearch.from_dynamics(dynamics,.005);
verifyEqual(testCase,samples,[20 59 60 61 120]);
end

function testLocalCandidatesStayWithinNarrowInterval(testCase)
dynamics = struct('InputDelay',.3,'InputDelayLowerConfidence',.3,'InputDelayUpperConfidence',.3);
verifyEqual(testCase,model_fitting.InputDelaySearch.from_dynamics(dynamics,.005),60);
end

function testZeroDelayIsRetainedWithoutNegativeSamples(testCase)
dynamics = struct('InputDelay',0,'InputDelayLowerConfidence',0,'InputDelayUpperConfidence',.1);
verifyEqual(testCase,model_fitting.InputDelaySearch.from_dynamics(dynamics,.005),[0 1 20]);
end

function testRefinementExploresGapsAndNeighboursWithinBounds(testCase)
verifyEqual(testCase, model_fitting.InputDelaySearch.refine([0 1 2 8], [0 1 2 8]), [3 5 7]);
verifyEqual(testCase, model_fitting.InputDelaySearch.refine([0 1 2 3 5 7 8], 3), 4);
end

function testFullyExploredNeighbourhoodStopsRefinement(testCase)
verifyEmpty(testCase, model_fitting.InputDelaySearch.refine(0:2, 1));
verifyEmpty(testCase, model_fitting.InputDelaySearch.refine(5, 5));
end

function testBoundaryReportingWarnsOnlyAtTruncatedPositiveBounds(testCase)
verifyWarning(testCase, @() model_fitting.InputDelaySearch.report_boundary(8, [0 4 8]), ...
    'ModelFit:DelaySearchBoundary');
verifyFalse(testCase, model_fitting.InputDelaySearch.report_boundary(4, [0 4 8]));
verifyWarningFree(testCase, @() model_fitting.InputDelaySearch.report_boundary(0, [0 4 8]));
verifyWarningFree(testCase, @() model_fitting.InputDelaySearch.report_boundary(4, 4));
end

function testTrainingEvidenceCanExtendBeyondTheProbeInterval(testCase)
rng(94);
input = randn(600, 1);
output = filter([zeros(1, 4) 0.2], [1 -0.7], input);
data = iddata(output, input, 0.01);
training = merge(data, data);
dynamics = struct('InputDelay', 0, 'InputDelayLowerConfidence', 0, ...
    'InputDelayUpperConfidence', 0, 'SettlingTime', 0.2);
evidence = model_fitting.InputDelaySearch.plan(dynamics, training, 1);
verifyEqual(testCase, evidence.ProbeSamples, 0);
verifyEqual(testCase, evidence.TrainingDelaySamples, [4; 4]);
verifyTrue(testCase, all(ismember(3:5, evidence.Samples)));
verifyEqual(testCase, evidence.MaximumDelaySamples, ceil(dynamics.SettlingTime / 0.01));
end
