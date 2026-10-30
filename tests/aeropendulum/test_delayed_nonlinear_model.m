function tests = test_delayed_nonlinear_model
tests = functiontests(localfunctions);
end

function testInputHistoryIsZeroPaddedSeparatelyForEachExperiment(testCase)
a = iddata((1:8).',(11:18).',.02);
b = iddata((21:28).',(31:38).',.02);
data = merge(a,b);
model = model_fitting.DelayedNonlinearModel(idtf(1,1,.02),3,.02);
shifted = model.delayed_input(data);
verifyEqual(testCase,shifted.InputData{1},[0;0;0;(11:15).']);
verifyEqual(testCase,shifted.InputData{2},[0;0;0;(31:35).']);
verifyEqual(testCase,shifted.OutputData,data.OutputData);
verifyEqual(testCase,model.InputDelay,.06);
verifyEqual(testCase,model.DelaySamples,3);
verifyError(testCase,@() model.delayed_input(iddata(zeros(8,1),zeros(8,1),.01)), ...
    'DelayedModel:SampleTimeMismatch');
end

function testContinuousEomComparisonAndResidualsIncludeStoredDelay(testCase)
[plant, data] = fixture();
model = model_fitting.DelayedNonlinearModel(plant,10,.02);
simulation = sim(model,data,simOptions('InitialCondition','z'));
verifyEqual(testCase,simulation.OutputData(1:11),zeros(11,1),'AbsTol',1e-10);
measured = data;
measured.OutputData = simulation.OutputData;
options = compareOptions('InitialCondition','z');
delayed = model_fitting.ModelFitMetrics.evaluate_dataset(measured,model,options);
undelayed = model_fitting.ModelFitMetrics.evaluate_dataset(measured,plant,options);
verifyGreaterThan(testCase,delayed.MinimumFitPercent,99.99);
verifyGreaterThan(testCase,delayed.MinimumFitPercent-undelayed.MinimumFitPercent,5);
residual = resid(measured,model,residOptions('InitialCondition','z'));
verifyEqual(testCase,residual.InputData,data.InputData);
verifyLessThan(testCase,max(abs(residual.OutputData)),1e-8);
verifyEqual(testCase,nparams(model,'free'),nparams(plant,'free'));
path = [tempname '.mat'];
cleanup = onCleanup(@() delete(path)); %#ok<NASGU>
save(path,'model');
loaded = load(path,'model');
verifyEqual(testCase,loaded.model.InputDelay,.2);
verifyEqual(testCase,sim(loaded.model,data,simOptions('InitialCondition','z')).OutputData,simulation.OutputData);
end

function testGreyEstimationFitsTheDelayedInputWithoutShiftingOutputs(testCase)
[plant,data] = fixture();
truth = model_fitting.DelayedNonlinearModel(plant,6,.02);
data.OutputData = sim(truth,data,simOptions('InitialCondition','z')).OutputData;
initial = plant;
for index = 1:numel(initial.Parameters)
    initial.Parameters(index).Fixed = true;
end
initial.Parameters(4).Fixed = false;
initial.Parameters(4).Value = .075;
options = nlgreyestOptions('Display','off');
options.SearchOptions.MaxIterations = 5;
fitted = model_fitting.DelayedNonlinearModel.fit(data,initial,6,options);
verifyEqual(testCase,fitted.DelaySamples,6);
verifyEqual(testCase,fitted.Plant.Parameters(4).Value,.1,'AbsTol',.0025);
metrics = model_fitting.ModelFitMetrics.evaluate_dataset(data,fitted,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
end

function [plant,data] = fixture()
plant = idnlgrey('aeropendulum_equilibrium_eom',[1 1 3], ...
    [20;1;0;.1;.15;.2;0;0],zeros(3,1),0);
plant.FileArgument = {struct('MotorOffCommandUs',0,'CommandSpanUs',200,'FrictionSpeedScale',.02,'NormalizedDeadband',.1,'Direction',1)};
t = (0:.02:4).';
u = 80+40*sin(2*t);
data = iddata(zeros(size(t)),u,.02);
end
