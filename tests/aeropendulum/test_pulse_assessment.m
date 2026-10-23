function tests = test_pulse_assessment
tests = functiontests(localfunctions);
end

function testMovementDoesNotImplyQualification(testCase)
[run, settings] = fixture(.6);
a = AeropendulumResponseAssessment.pulse(run, settings, 300);
verifyTrue(testCase, a.MovementDetected);
verifyFalse(testCase, a.ResponseQualified);
end

function testIdentificationSizedResponse(testCase)
[run, settings] = fixture(1.2);
a = AeropendulumResponseAssessment.pulse(run, settings, 300);
verifyTrue(testCase, a.ResponseQualified);
end

function testLateHandlingIsExcluded(testCase)
[run, settings] = fixture(0);
run.y(run.t > 5e6) = 1.6 + deg2rad(3);
a = AeropendulumResponseAssessment.pulse(run, settings, 300);
verifyFalse(testCase, a.MovementDetected);
end

function testIsolatedSpikeIsRejected(testCase)
[run, settings] = fixture(0);
run.y(640) = 1.6 + deg2rad(3);
a = AeropendulumResponseAssessment.pulse(run, settings, 300);
verifyFalse(testCase, a.MovementDetected);
end

function [run, settings] = fixture(responseDegrees)
t = (0:1/300:8).';
y = 1.6 * ones(size(t));
y(t >= 2.05 & t < 2.25) = 1.6 + deg2rad(responseDegrees);
run = struct('t', t*1e6, 'y', y);
settings = struct('prePulseSeconds', 2, 'pulseSeconds', .25, ...
    'responseWindowSeconds', .5, 'minimumMovementDegrees', .5, ...
    'minimumIdentificationResponseDegrees', 1, 'minimumResponseToNoiseRatio', 12);
end
