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
fitter = SopdtStepResponseFitter(fit_settings());
result = fitter.run(rawRun, commandDelta, stepStart, 7, sampleTime);
verifyEqual(testCase, result.ModelName, 'SOPDT');
expectedResponse = stepinfo(plant);
verifyEqual(testCase, result.SettlingTime, expectedResponse.SettlingTime, 'RelTol', .03);
verifyGreaterThan(testCase, abs(result.SettlingTime-(result.InputDelay+4*result.Tau)), .02);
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
fitter = SopdtStepResponseFitter(fit_settings());
result = fitter.run(struct('t', t*1e6, 'y', y), 150, 1, 7, 1/300);
verifyLessThan(testCase, result.InputDelay, .01);
verifyGreaterThan(testCase, result.FitQuality.RSquared, .99);
verifyGreaterThan(testCase, result.BandwidthLowerConfidenceHz, 0);
end

function testStationaryBaselineRejected(testCase)
t = (0:1/300:8).';
rawRun = struct('t', t*1e6, 'y', 1.6 + .001*cos(2*pi*17*t));
fitter = SopdtStepResponseFitter(fit_settings());
verifyError(testCase, @() fitter.run(rawRun, 150, 1, 7, 1/300), ...
    'SystemDynamics:StepResponseTooSmall');
end

function testNoisyFiveSecondFitIsIndependentOfCommandAndAngleUnits(testCase)
[rawRun, sampleTime, stepStart, duration] = noisy_step_capture(5.6,.001);
commandDeltas = [133, 1e6, 133, 133];
angleScales = [1, 1, .001, 1000];
results = cell(size(commandDeltas));
fitter = SopdtStepResponseFitter(fit_settings());
for index = 1:numel(commandDeltas)
    scaledRun = rawRun;
    scaledRun.y = angleScales(index) * rawRun.y;
    result = fitter.run(scaledRun, commandDeltas(index), stepStart, duration, sampleTime);
    results{index} = result;
    expectedGain = -.0049 * angleScales(index) * 133 / commandDeltas(index);

    verifyEqual(testCase, result.Gain, expectedGain, 'RelTol', .04);
    verifyEqual(testCase, dcgain(tf(result.Model)), result.Gain, 'RelTol', 1e-10);
    verifyEqual(testCase, result.NaturalFrequencyRadPerSecond, 5.6, 'RelTol', .04);
    verifyEqual(testCase, result.DampingRatio, .35, 'RelTol', .10);
    verifyEqual(testCase, result.InputDelay, .21, 'AbsTol', .03);
    verifyGreaterThan(testCase, result.FitQuality.RSquared, fit_settings().minimumRSquared);
    verifyLessThan(testCase, result.FitQuality.NormalizedRmse, fit_settings().maximumNormalizedRmse);
    lower = [result.GainLowerConfidence, result.InputDelayLowerConfidence, ...
        result.TauLowerConfidence, result.BandwidthLowerConfidenceHz];
    upper = [result.GainUpperConfidence, result.InputDelayUpperConfidence, ...
        result.TauUpperConfidence, result.BandwidthUpperConfidenceHz];
    verifyTrue(testCase, all(isfinite([lower upper])));
    verifyGreaterThan(testCase, upper, lower);
    verifyGreaterThan(testCase, result.BandwidthLowerConfidenceHz, 0);
end

reference = results{1};
for index = 2:numel(results)
    result = results{index};
    gainScale = angleScales(index) * commandDeltas(1) / commandDeltas(index);
    verifyEqual(testCase, result.Gain, gainScale * reference.Gain, 'RelTol', .005);
    verifyEqual(testCase, ...
        [result.Tau, result.InputDelay, result.BandwidthHz, result.DampingRatio], ...
        [reference.Tau, reference.InputDelay, reference.BandwidthHz, reference.DampingRatio], ...
        'RelTol', .005);
    verifyEqual(testCase, result.FitQuality.RSquared, reference.FitQuality.RSquared, ...
        'AbsTol', 1e-4);
    verifyEqual(testCase, result.GainUpperConfidence - result.GainLowerConfidence, ...
        gainScale * (reference.GainUpperConfidence - reference.GainLowerConfidence), ...
        'RelTol', .02);
    verifyEqual(testCase, result.FittedOutput / angleScales(index), ...
        reference.FittedOutput, 'AbsTol', .001);
end
end

function testPreviouslyAcceptedNoisyResponseFailsStricterLimits(testCase)
[rawRun,sampleTime,stepStart,duration]=noisy_step_capture(5.6,.06);
fitter=SopdtStepResponseFitter(fit_settings());
verifyError(testCase,@() fitter.run(rawRun,133,stepStart,duration,sampleTime), ...
    'SystemDynamics:PoorSopdtFit');
end

function testUnresolvedSlowOscillationRejectedBeforeUncertaintyEvaluation(testCase)
[rawRun, sampleTime, stepStart, duration] = noisy_step_capture(.8,.06);
fitter = SopdtStepResponseFitter(fit_settings());
failureIdentifier = "";

verifyWarningFree(testCase, @fit_short_capture);
verifyEqual(testCase, failureIdentifier, "SystemDynamics:SopdtWindowTooShort");

    function fit_short_capture()
        try
            fitter.run(rawRun, 133, stepStart, duration, sampleTime);
        catch fitError
            failureIdentifier = string(fitError.identifier);
        end
    end
end

function [rawRun, sampleTime, stepStart, duration] = noisy_step_capture(naturalFrequency,vibrationAmplitude)
sampleTime = 1/300;
stepStart = 1;
duration = 5;
time = (0:sampleTime:stepStart+duration).';
active = double(time >= stepStart);
plant = tf(-.0049 * naturalFrequency^2, ...
    [1, 2*.35*naturalFrequency, naturalFrequency^2], 'InputDelay', .21);
vibration = .001*cos(2*pi*17*time) + ...
    vibrationAmplitude * active .* (sin(2*pi*43*time) + (5/12)*cos(2*pi*71*time));
pitch = 1.6 + lsim(plant, 133*active, time, 'zoh') + vibration;
rawRun = struct('t', time*1e6, 'y', pitch);
end

function testMultipleOscillationModesRejectSingleSopdt(testCase)
sampleTime=1/200;
time=(0:sampleTime:6)';
plant=tf(-.001*3^2,[1 2*.2*3 3^2])+tf(-.001*8^2,[1 2*.12*8 8^2]);
output=1.6+lsim(plant,100*double(time>=1),time,'zoh');
fitter=SopdtStepResponseFitter(fit_settings());
verifyError(testCase,@() fitter.run(struct('t',time*1e6,'y',output),100,1,5,sampleTime), ...
    'SystemDynamics:PoorSopdtFit');
end

function testShapeDiagnosticsResolveMatchingOscillations(testCase)
[t,y]=shape_capture();
shape=SopdtStepResponseFitter.shape_diagnostics(t,y,y,1,1.6,1.2,5);
verifyTrue(testCase,shape.MeasuredResolved);
verifyTrue(testCase,shape.FittedResolved);
verifyEqual(testCase,shape.Comparison.Difference,zeros(8,1));
verifyEqual(testCase,shape.Comparison.Measured(4),2*pi/(8*sqrt(1-.18^2)),'AbsTol',.01);
verifyLessThan(testCase,shape.Comparison.Measured(5),1);
end

function testShapeDiagnosticsExposeMissingRebound(testCase)
[t,y]=shape_capture();
monotonic=1.6-.4*(1-exp(-max(t-1,0)/.3));
shape=SopdtStepResponseFitter.shape_diagnostics(t,y,monotonic,1,1.6,1.2,5);
verifyTrue(testCase,shape.MeasuredResolved);
verifyFalse(testCase,shape.FittedResolved);
verifyTrue(testCase,isnan(shape.Comparison.Fitted(2)));
end

function testShapeDiagnosticsAreIndependentOfOutputDirectionAndUnits(testCase)
[t,y]=shape_capture();
reference=SopdtStepResponseFitter.shape_diagnostics(t,y,y,1,1.6,1.2,5);
scaled=SopdtStepResponseFitter.shape_diagnostics(t,-1000*y,-1000*y,1,-1600,-1200,5);
verifyEqual(testCase,scaled.Comparison.Measured,reference.Comparison.Measured,'AbsTol',1e-10);
end

function testShapeGateAcceptsMatchedFeatures(testCase)
[t,y]=shape_capture();
shape=SopdtStepResponseFitter.shape_diagnostics(t,y,y,1,1.6,1.2,5);
shape=SopdtStepResponseFitter.validate_shape(shape,fit_settings(),1/200);
verifyTrue(testCase,all(shape.Comparison.Passed));
end

function testShapeGateRejectsMissingRebound(testCase)
[t,y]=shape_capture();
monotonic=1.6-.4*(1-exp(-max(t-1,0)/.3));
shape=SopdtStepResponseFitter.shape_diagnostics(t,y,monotonic,1,1.6,1.2,5);
verifyError(testCase,@() SopdtStepResponseFitter.validate_shape(shape,fit_settings(),1/200), ...
    'SystemDynamics:StepShapeMismatch');
end

function testShapeGateRejectsUnresolvedMeasurement(testCase)
[t,~]=shape_capture();
y=1.6-.4*(1-exp(-max(t-1,0)/.3));
shape=SopdtStepResponseFitter.shape_diagnostics(t,y,y,1,1.6,1.2,5);
verifyError(testCase,@() SopdtStepResponseFitter.validate_shape(shape,fit_settings(),1/200), ...
    'SystemDynamics:UnresolvedStepShape');
end

function testShapeGateRejectsEachFeatureOutsideTolerance(testCase)
[t,y]=shape_capture();
shape=SopdtStepResponseFitter.shape_diagnostics(t,y,y,1,1.6,1.2,5);
for index=1:8
    mismatched=shape;
    mismatched.Comparison.Difference(index)=1;
    verifyError(testCase,@() SopdtStepResponseFitter.validate_shape(mismatched,fit_settings(),1/200), ...
        'SystemDynamics:StepShapeMismatch');
end
end

function testNoisyUnresolvedFeaturesFailDespiteAggregateFit(testCase)
[raw,dt,start,duration]=noisy_step_capture(5.6,.02);
fitter=SopdtStepResponseFitter(fit_settings());
verifyError(testCase,@() fitter.run(raw,133,start,duration,dt), ...
    'SystemDynamics:UnresolvedStepShape');
end

function [time,output]=shape_capture()
time=(0:1/200:8)';
plant=tf(-.4*8^2,[1 2*.18*8 8^2],'InputDelay',.12);
output=1.6+lsim(plant,double(time>=1),time,'zoh');
end

function settings=fit_settings()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
settings=cfg.validation.stepResponse;
end
