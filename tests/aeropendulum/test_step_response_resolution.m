function tests = test_step_response_resolution
% Noise must be rejected before FOPDT crossing-time initialization.
tests = functiontests(localfunctions);
end

function testStationaryOffsetWithNoise(testCase)
t = (0:1/300:8).';
y = 1.6 + .001 * cos(2*pi*17*t);
y(t >= 2) = y(t >= 2) + .00001;
verifyError(testCase, @() fit_capture(t, y), 'SystemDynamics:StepResponseTooSmall');
end

function testConstantOffset(testCase)
t = (0:1/300:8).';
verifyError(testCase, @() fit_capture(t, 1.6 * ones(size(t))), ...
    'SystemDynamics:StepResponseTooSmall');
end

function testResolvedAmplitudeStillChecksTiming(testCase)
t = (0:1/300:8).';
y = 1.6 + .2 * (t >= 2);
verifyError(testCase, @() fit_capture(t, y), 'SystemDynamics:TauUnderSampled');
end

function fit_capture(t, y)
rawRun = struct('t', t*1e6, 'y', y);
fitter = FopdtStepResponseFitter();
fitter.run(rawRun, 100, 2, 6, 1/300);
end
