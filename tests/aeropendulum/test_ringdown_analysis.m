function tests = test_ringdown_analysis
 tests = functiontests(localfunctions);
end

function testKnownPassiveDynamicsWithOffset(testCase)
previousVisibility = get(groot, 'DefaultFigureVisible');
set(groot, 'DefaultFigureVisible', 'off');
cleanup = onCleanup(@() restore_figures(previousVisibility));
sampleRateHz = 300;
t = (0:1/sampleRateHz:20).';
frequency = 8;
dampingRatio = .04;
dampedFrequency = frequency * sqrt(1 - dampingRatio^2);
y = 1.6 + .15 * exp(-dampingRatio * frequency * t) .* cos(dampedFrequency * t);
rawRun = struct('t', t * 1e6, 'u', 1000 * ones(size(t)), 'y', [y y]);
result = AeropendulumRingdownAnalysis.run(rawRun, sampleRateHz);
verifyEqual(testCase, result.gravityGainEstimate, frequency^2, 'RelTol', .03);
verifyEqual(testCase, result.dampingEstimate, 2 * dampingRatio * frequency, 'RelTol', .05);
verifyEqual(testCase, result.equilibriumAngleRadians, 1.6, 'AbsTol', .001);
end

function testNoMotionRejected(testCase)
rawRun = struct('t', (0:5999).' / 300 * 1e6, 'y', 1.6 * ones(6000, 1));
verifyError(testCase, @() AeropendulumRingdownAnalysis.run(rawRun, 300), ...
    'AeropendulumDropTest:InsufficientRingdownPeaks');
end

function testWeakDecayCannotScheduleLongPoweredExperiments(testCase)
fs = 300;
t = (0:1/fs:60).';
y = 1.6+.15*exp(-t/180.7175).*cos(8*t);
rawRun = struct('t', t*1e6, 'y', [y y]);
verifyError(testCase, @() AeropendulumRingdownAnalysis.run(rawRun, fs, Report=false), ...
    'AeropendulumDropTest:UnresolvedDecay');
end

function restore_figures(visibility)
close all;
set(groot, 'DefaultFigureVisible', visibility);
end
