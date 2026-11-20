function tests = test_step_response_resolution
% Reject unresolved captures before native process-model estimation.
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

function testNativeFopdtRecoversBothGainSignsAndCovariance(testCase)
fitter=FopdtStepResponseFitter();
for gain=[.004,-.004]
    [raw,sampleTime,start,duration]=resolved_capture(gain,.12,.3);
    result=fitter.run(raw,100,start,duration,sampleTime);
    verifyClass(testCase,result.Model,'idproc');
    verifyEqual(testCase,result.Gain,gain,'RelTol',.02);
    verifyEqual(testCase,result.InputDelay,.12,'AbsTol',.01);
    verifyEqual(testCase,result.Tau,.3,'RelTol',.03);
    verifyEqual(testCase,result.SettlingTime,.12-log(.02)*.3,'AbsTol',.02);
    verifyGreaterThan(testCase,result.FitQuality.RSquared,.99);
    [parameters,errors]=getpvec(result.Model);
    multiplier=norminv((1+result.ConfidenceLevel)/2);
    verifyEqual(testCase,result.GainUpperConfidence,parameters(1)+multiplier*errors(1),'RelTol',1e-12);
    verifyEqual(testCase,result.TauLowerConfidence,parameters(2)-multiplier*errors(2),'RelTol',1e-12);
    verifyGreaterThan(testCase,result.TauUpperConfidence,result.TauLowerConfidence);
    verifyGreaterThan(testCase,result.BandwidthLowerConfidenceHz,0);
end
end

function testNativeFopdtIsIndependentOfMeasurementAndCommandUnits(testCase)
fitter=FopdtStepResponseFitter();
[raw,sampleTime,start,duration]=resolved_capture(-.004,.12,.3);
reference=fitter.run(raw,100,start,duration,sampleTime);
raw.y=1000*raw.y;
scaled=fitter.run(raw,1e6,start,duration,sampleTime);
verifyEqual(testCase,scaled.Gain,.1*reference.Gain,'RelTol',.005);
verifyEqual(testCase,[scaled.Tau,scaled.InputDelay],[reference.Tau,reference.InputDelay],'RelTol',.005);
verifyEqual(testCase,scaled.GainUpperConfidence-scaled.GainLowerConfidence, ...
    .1*(reference.GainUpperConfidence-reference.GainLowerConfidence),'RelTol',.02);
verifyEqual(testCase,scaled.TauUpperConfidence-scaled.TauLowerConfidence, ...
    reference.TauUpperConfidence-reference.TauLowerConfidence,'RelTol',.02);
end

function testNativeFopdtHandlesZeroDelay(testCase)
[raw,sampleTime,start,duration]=resolved_capture(.004,0,.3);
fitter=FopdtStepResponseFitter();
result=fitter.run(raw,100,start,duration,sampleTime);
verifyLessThan(testCase,result.InputDelay,sampleTime);
verifyEqual(testCase,result.Tau,.3,'RelTol',.03);
verifyGreaterThan(testCase,result.TauLowerConfidence,0);
verifySubstring(testCase,result.ConfidenceInterpretation,'Local asymptotic');
end

function testNativeFopdtRejectsInsufficientObservationWindow(testCase)
[raw,sampleTime,start,duration]=resolved_capture(.004,.12,3);
fitter=FopdtStepResponseFitter();
verifyError(testCase,@() fitter.run(raw,100,start,duration,sampleTime),'SystemDynamics:TauWindowTooShort');
end

function [raw,sampleTime,start,duration]=resolved_capture(gain,delay,tau)
sampleTime=.01;start=1;duration=5;
t=(0:sampleTime:start+duration)';
y=1.6+100*gain*(1-exp(-max(t-start-delay,0)/tau))+.0002*cos(2*pi*17*t);
% The second output is diagnostic and must not influence estimation.
raw=struct('t',t*1e6,'y',[y,100*sin(t)]);
end

function fit_capture(t, y)
rawRun = struct('t', t*1e6, 'y', y);
fitter = FopdtStepResponseFitter();
fitter.run(rawRun, 100, 2, 6, 1/300);
end
