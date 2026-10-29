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

function testDcMotorCandidatePolicyIsUnchanged(testCase)
verifyEqual(testCase,model_fitting.InputDelaySearch.candidates(0,1),1:6);
end
