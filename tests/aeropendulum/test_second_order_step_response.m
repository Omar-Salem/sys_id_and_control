function tests = test_second_order_step_response
tests = functiontests(localfunctions);
end

function testUnderdampedNegativeGainWithBaseline(testCase)
previousRng = rng;
cleanup = onCleanup(@() rng(previousRng));
rng(17);
sampleTime = 1/300;
t = (0:sampleTime:8).';
commandDelta = 150;
stepStart = 1;
plant = tf(-.003 * 8^2, [1 2*.18*8 8^2], 'InputDelay', .12);
input = commandDelta * double(t >= stepStart);
y = 1.6 + lsim(plant, input, t, 'zoh') + .001 * randn(size(t));
rawRun = struct('t', t * 1e6, 'y', y);
fitter = SopdtStepResponseFitter();
result = fitter.run(rawRun, commandDelta, stepStart, 7, sampleTime);
verifyEqual(testCase, result.ModelName, 'SOPDT');
verifyEqual(testCase, result.Gain, -.003, 'RelTol', .02);
verifyEqual(testCase, result.InputDelay, .12, 'AbsTol', .01);
verifyEqual(testCase, result.NaturalFrequencyRadPerSecond, 8, 'RelTol', .03);
verifyEqual(testCase, result.DampingRatio, .18, 'RelTol', .05);
verifyEqual(testCase, result.Tau, 1/(.18*8), 'RelTol', .05);
verifyGreaterThan(testCase, result.FitQuality.RSquared, .99);
verifyGreaterThan(testCase, result.TauUpperConfidence, result.TauLowerConfidence);
verifyGreaterThan(testCase, result.BandwidthLowerConfidenceHz, 0);
firstOrder = FopdtStepResponseFitter();
firstOrderFit = firstOrder.run(rawRun, commandDelta, stepStart, 7, sampleTime);
verifyLessThan(testCase, norm(result.Residual), .1 * norm(firstOrderFit.Residual));
end

function testZeroInputDelay(testCase)
t = (0:1/300:8).';
input = 150 * double(t >= 1);
plant = tf(-.003 * 8^2, [1 2*.18*8 8^2]);
y = 1.6 + lsim(plant, input, t, 'zoh') + .0005*cos(2*pi*17*t);
fitter = SopdtStepResponseFitter();
result = fitter.run(struct('t', t*1e6, 'y', y), 150, 1, 7, 1/300);
verifyLessThan(testCase, result.InputDelay, .01);
verifyGreaterThan(testCase, result.FitQuality.RSquared, .99);
verifyGreaterThan(testCase, result.BandwidthLowerConfidenceHz, 0);
end

function testStationaryBaselineRejected(testCase)
t = (0:1/300:8).';
rawRun = struct('t', t*1e6, 'y', 1.6 + .001*cos(2*pi*17*t));
fitter = SopdtStepResponseFitter();
verifyError(testCase, @() fitter.run(rawRun, 150, 1, 7, 1/300), ...
    'SystemDynamics:StepResponseTooSmall');
end
