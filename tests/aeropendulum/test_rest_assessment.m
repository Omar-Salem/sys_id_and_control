function tests = test_rest_assessment
tests = functiontests(localfunctions);
end

function testStationarySensorNoise(testCase)
t = (0:1/300:2).';
pre = 1.6 + deg2rad(.4)*sin(2*pi*60*t);
a = AeropendulumResponseAssessment.rest(pre, pre(end-299:end), 300, .5);
verifyGreaterThan(testCase, rad2deg(range(pre)), .5);
verifyTrue(testCase, a.IsAtRest);
end

function testRecoveryOscillationIsRejected(testCase)
t = (0:1/300:2).';
pre = 1.6 * ones(size(t));
tail = 1.6 + deg2rad(2)*sin(2*pi*t);
a = AeropendulumResponseAssessment.rest(pre, tail, 300, .5);
verifyFalse(testCase, a.RecoveryStable);
verifyFalse(testCase, a.IsAtRest);
end

function testDisplacedRestIsRejected(testCase)
pre = 1.6 * ones(600, 1);
a = AeropendulumResponseAssessment.rest(pre, pre + deg2rad(1), 300, .5);
verifyFalse(testCase, a.ReturnedToBaseline);
end
