function tests = test_nonlinear_model_uncertainty
 tests = functiontests(localfunctions);
end

function testKnownFamilySpread(testCase)
[fit, data, settings] = fixture();
original = fit;
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
result = estimator.run(fit, data, settings, Simulate=@simulate_gain);
values = result.CandidateRelativeErrors(:, :, 2);
verifyEqual(testCase, values(isfinite(values)), .2 * ones(nnz(isfinite(values)), 1), 'AbsTol', 1e-10);
verifyEqual(testCase, result.WorstCaseRelativeError, .2, 'AbsTol', 1e-10);
verifyLessThan(testCase, max(result.ValidationRelativeErrors, [], 'all', 'omitnan'), 1e-10);
verifyEqual(testCase, fit, original);
verifyEqual(testCase, result.SupportedExperimentCount, sum(result.SupportedBinsByExperiment, 2));
end

function testIdenticalModelsHaveZeroSpread(testCase)
[fit, data, settings] = fixture();
fit.FamilyFinalists(2).Model = fit.BestModel;
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
result = estimator.run(fit, data, settings, Simulate=@simulate_gain);
verifyEqual(testCase, result.WorstCaseRelativeError, 0, 'AbsTol', 1e-12);
end

function testMeasuredErrorIsReportedSeparately(testCase)
[fit, data, settings] = fixture();
fit.FamilyFinalists(2).Model = fit.BestModel;
first = getexp(data.Validation, 1);
data.Validation = iddata(2.5 * first.InputData, first.InputData, first.Ts);
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
result = estimator.run(fit, data, settings, Simulate=@simulate_gain);
verifyEqual(testCase, result.WorstCaseRelativeError, .25, 'AbsTol', 1e-10);
verifyEqual(testCase, max(result.FamilyRelativeErrorEnvelope, [], 'omitnan'), 0, 'AbsTol', 1e-12);
end

function testDefaultSimulationSupportsNonlinearGreyBox(testCase)
normalization = struct('MotorOffCommandUs', 0, 'CommandSpanUs', 200,'FrictionSpeedScale',.02,'NormalizedDeadband',.1,'Direction',1);
model = idnlgrey('aeropendulum_equilibrium_eom', [1 1 3], ...
    [20; 1; 0; .1; .15; .2;0;0], zeros(3, 2), 0);
model.FileArgument = {normalization};
t = (0:.02:4).';
u = 80 + 40 * sin(2*t);
[~, x] = ode45(@(time, state) aeropendulum_equilibrium_eom( ...
    time, state, interp1(t, u, time, 'previous', 'extrap'), ...
    20, 1, 0, .1, .15, .2, 0, 0, {normalization}), t, zeros(3, 1));
data = iddata(x(:, 1), u, .02);
candidates = struct('Name', {"A", "B"}, 'Family', {"A", "B"}, 'Model', {model, model});
fit = struct('Candidates', candidates, 'FamilyFinalists', candidates, 'BestModel', model);
identification = struct('Training', merge(data, data), 'Validation', merge(data, data));
[~, ~, settings] = fixture();
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
result = estimator.run(fit, identification, settings);
verifyEqual(testCase, max(result.FamilyRelativeErrorEnvelope, [], 'omitnan'), 0, 'AbsTol', 1e-10);
verifyTrue(testCase, isfinite(result.WorstCaseRelativeError));
end

function testAlgorithmDefaultsSupportNormalCall(testCase)
[fit, data, ~] = fixture();
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
result = estimator.run(fit, data, Simulate=@simulate_gain);
verifyEqual(testCase, result.WorstCaseRelativeError, .2, 'AbsTol', 1e-10);
end

function testNarrowExcitationSurvivesGridLimit(testCase)
[fit, data, settings] = fixture();
t = (0:255).' * .02;
u = sin(2 * pi * (32 / (256 * .02)) * t);
experiment = iddata(2 * u, u, .02);
data.Training = experiment;
data.Validation = experiment;
settings.maximumFrequencyPoints = 2;
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
result = estimator.run(fit, data, settings, Simulate=@simulate_gain);
verifyEqual(testCase, numel(result.FrequencyRadPerSecond), 2);
verifyEqual(testCase, result.WorstCaseRelativeError, .2, 'AbsTol', 1e-10);
end

function testMissingFamiliesRejected(testCase)
[fit, data, settings] = fixture();
fit.FamilyFinalists = fit.FamilyFinalists(1);
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
verifyError(testCase, @() estimator.run(fit, data, settings, Simulate=@simulate_gain), ...
    'ModelUncertainty:InsufficientModelFamilies');
end

function testNoInputExcitationRejected(testCase)
[fit, data, settings] = fixture();
data.Training = iddata(zeros(256, 1), zeros(256, 1), .02);
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
verifyError(testCase, @() estimator.run(fit, data, settings, Simulate=@simulate_gain), ...
    'ModelUncertainty:InsufficientFrequencyRange');
end

function testZeroNominalResponseRejected(testCase)
[fit, data, settings] = fixture();
fit.BestModel = 0;
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
verifyError(testCase, @() estimator.run(fit, data, settings, Simulate=@simulate_gain), ...
    'ModelUncertainty:InsufficientFrequencySupport');
end

function testSampleTimeMismatchRejected(testCase)
[fit, data, settings] = fixture();
first = getexp(data.Validation, 1);
data.Validation = iddata(first.OutputData, first.InputData, .01);
estimator = model_fitting.NonlinearModelUncertaintyEstimator();
verifyError(testCase, @() estimator.run(fit, data, settings, Simulate=@simulate_gain), ...
    'ModelUncertainty:InvalidExperiment');
end

function output = simulate_gain(data, gain)
output = gain * data.InputData;
end

function [fit, identification, settings] = fixture()
state = rng;
cleanup = onCleanup(@() rng(state));
rng(4);
u = [zeros(16, 1); 10 * (rand(240, 1) > .5)];
data = iddata(2 * u, u, .02);
second = iddata(4 * u, 2 * u, .02);
identification = struct('Training', merge(data, second), 'Validation', merge(data, second));
candidates = struct('Name', {"Nominal", "Alternative"}, ...
    'Family', {"Physics", "Network"}, 'Model', {2, 2.4});
fit = struct('Candidates', candidates, 'FamilyFinalists', candidates, 'BestModel', 2);
settings = struct('minimumInputPowerFraction', .001, ...
    'minimumNominalOutputPowerFraction', .001, 'maximumFrequencyPoints', 128);
end
