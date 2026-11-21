function tests = test_nonlinear_model_comparison
% Verify simulation ranking, failure retention, and untouched test selection.
tests = functiontests(localfunctions);
end

function testSelectionUsesValidationOnly(testCase)
[good, other, validation, test] = fixture();
training = validation;
specifications = [struct('Name', "correct", 'Family', "transfer-function", ...
    'Fit', @(data) good), struct('Name', "other", 'Family', "transfer-function", ...
    'Fit', @(data) other), struct('Name', "broken", 'Family', "test", ...
    'Fit', @(data) fail_fit(data))];
initialRandomState = rng;
fitter = model_fitting.non_linear.NonlinearModelComparison();
result = fitter.run(specifications, training, validation, test);
verifyEqual(testCase, result.BestCandidateName, "correct");
verifyEqual(testCase, numel(result.Candidates)+numel(result.RejectedCandidates), 2);
verifyEqual(testCase, result.BestCandidate.Model, result.BestModel);
verifyEqual(testCase, result.Failures(1).Name, "broken");
verifyTrue(testCase, result.TestMetrics.Available);
verifyEqual(testCase, rng, initialRandomState);
end

function testAllFailuresAreExplicit(testCase)
[~, ~, data, ~] = fixture();
specification = struct('Name', "broken", 'Family', "test", ...
    'Fit', @(data) fail_fit(data));
fitter = model_fitting.non_linear.NonlinearModelComparison();
verifyError(testCase, @() fitter.run(specification, data, data, data), ...
    'NonlinearComparison:NoCandidates');
end

function testModelSearchUsesDiscoveredCandidateOrders(testCase)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
specifications = AeropendulumModelCandidates.candidates([1 3], cfg.identification.modelSelection, 1, struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[0 0],'CommandSpanUs',200,'ThrustMapNewton',pchip([0 200],[0 1])));
verifyEqual(testCase, unique([specifications.InputDelaySamples]), 1);
verifyEqual(testCase, string({specifications.Name}), ...
    ["Physics-informed NLARX order 2 delay 1 deadzone 0 us above motor-off", "Physics-informed NLARX na 2 nb 4 delay 1 deadzone 0 us above motor-off", ...
    "Physics-informed NLARX na 3 nb 4 delay 1 deadzone 0 us above motor-off", ...
    "Physics-informed NLARX command memory na 2 nb 4 delay 1 deadzone 0 us above motor-off", ...
    "Physics-informed NLARX command memory na 3 nb 4 delay 1 deadzone 0 us above motor-off", ...
    "Physics-informed NLARX order 3 delay 1 deadzone 0 us above motor-off", "Physics-informed NLARX na 3 nb 6 delay 1 deadzone 0 us above motor-off", "Physics-informed NLARX na 4 nb 6 delay 1 deadzone 0 us above motor-off", ...
    "Physics-informed NLARX command memory na 3 nb 6 delay 1 deadzone 0 us above motor-off", ...
    "Physics-informed NLARX command memory na 4 nb 6 delay 1 deadzone 0 us above motor-off"]);
end

function testFinalistsRetainBothDeadzoneScenarios(testCase)
[good,~,data,~]=fixture();
specifications=AeropendulumModelCandidates.candidates(2,struct('maximumFitIterations',1),1, ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[40 45],'CommandSpanUs',200,'ThrustMapNewton',pchip([0 200],[0 1])));
for index=1:numel(specifications)
    specifications(index).Fit=@(~) good;
end
result=model_fitting.non_linear.NonlinearModelComparison().run(specifications,data,data,data, ...
    struct('MinimumValidationFitPercent',0,'ResidualMaximumLagSamples',10),UseParallel=false);
families=string({result.FamilyFinalists.Family});
verifyEqual(testCase,numel(families),6);
verifyEqual(testCase,nnz(endsWith(families,"deadzone 40 us above motor-off")),3);
verifyEqual(testCase,nnz(endsWith(families,"deadzone 45 us above motor-off")),3);
end

function testAllBelowBaselineCandidatesAreRejected(testCase)
[~, bad, data, ~] = fixture();
bad = idtf(1000, [1 -.8], .02);
spec = struct('Name', "bad", 'Family', "transfer-function", 'Fit', @(~) bad);
fitter = model_fitting.non_linear.NonlinearModelComparison();
verifyError(testCase, @() fitter.run(spec, data, data, data), ...
    'NonlinearComparison:NoCandidatesPassedScreening');
end

function testPairedEquivalenceMustHoldForEveryRun(testCase)
losses = {[.1; .2], [.11; .21], [.09; .25]};
actual = model_fitting.ModelFitMetrics.practical_equivalence(losses, .02);
verifyEqual(testCase, actual, [true; true; false]);
end

function testEquivalentModelsPreferSimplicityWithoutUsingTestData(testCase)
simple = idtf(1, 1, .02);
complex = idtf([.99 .001], [1 -.009], .02);
t = (0:.02:8).';
u = sin(2*t)+.3*sin(7*t);
y = lsim(tf(complex), u, t);
data = iddata(y, u, .02);
specs = [struct('Name', "simple", 'Family', "static", 'Fit', @(~) simple), ...
    struct('Name', "complex", 'Family', "dynamic", 'Fit', @(~) complex)];
settings = struct('MinimumValidationFitPercent', 0, 'ResidualMaximumLagSamples', 10, ...
    'ValidationPracticalEquivalenceNrmse', 0);
fitter = model_fitting.non_linear.NonlinearModelComparison();
exact = fitter.run(specs, data, data, data, settings);
verifyEqual(testCase, exact.BestCandidateName, "complex");
settings.ValidationPracticalEquivalenceNrmse = .05;
equivalent = fitter.run(specs, data, data, data, settings);
verifyEqual(testCase, equivalent.BestCandidateName, "simple");
verifyEqual(testCase, numel(equivalent.FamilyFinalists), 2);
verifyLessThan(testCase, equivalent.BestCandidate.FreeParameterCount, exact.BestCandidate.FreeParameterCount);
end

function testDelaySearchUsesStepConfidenceIntervalForEveryFamily(testCase)
dynamics = struct('InputDelay',.3,'InputDelayLowerConfidence',.295,'InputDelayUpperConfidence',.305);
delays = model_fitting.InputDelaySearch.from_dynamics(dynamics,1/300);
verifyEqual(testCase, delays, 88:92);
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
specs = AeropendulumModelCandidates.candidates(1, cfg.identification.modelSelection, delays, struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[0 0],'CommandSpanUs',200,'ThrustMapNewton',pchip([0 200],[0 1])));
verifyEqual(testCase, numel(specs), 5*numel(delays));
verifyTrue(testCase, all(startsWith(string({specs.Family}),"physics-nlarx")));
verifyFalse(testCase, any(endsWith(string({specs.Name}), 'delay 1')));
zero = struct('InputDelay',0,'InputDelayLowerConfidence',0,'InputDelayUpperConfidence',0);
verifyEqual(testCase,model_fitting.InputDelaySearch.from_dynamics(zero,.01),0);
end

function testCandidateSeedsAreRepeatableAndDoNotAlterCallerRandomState(testCase)
[~,~,data,~] = fixture();
specs = [struct('Name',"random A",'Family',"test",'Fit',@random_fit), ...
    struct('Name',"random B",'Family',"test",'Fit',@random_fit)];
settings = struct('MinimumValidationFitPercent',-1e10,'ResidualMaximumLagSamples',10);
fitter = model_fitting.non_linear.NonlinearModelComparison();
state = rng;
first = fitter.run(specs,data,data,data,settings,UseParallel=false);
verifyEqual(testCase,rng,state);
second = fitter.run(specs,data,data,data,settings);
verifyEqual(testCase,rng,state);
verifyEqual(testCase,first.Ranking,second.Ranking);
verifyEqual(testCase,first.CandidateRandomSeeds,[0 1]);
verifyEqual(testCase,first.ExecutionMode,"Serial");
end

function testParallelCandidatesMatchSerialSelection(testCase)
assumeTrue(testCase,~isempty(ver('parallel')) && license('test','Distrib_Computing_Toolbox'));
[~,~,data,~] = fixture();
specs = [struct('Name',"random A",'Family',"test",'Fit',@random_fit), ...
    struct('Name',"random B",'Family',"test",'Fit',@random_fit), ...
    struct('Name',"failure",'Family',"test",'Fit',@fail_fit)];
settings = struct('MinimumValidationFitPercent',-1e10,'ResidualMaximumLagSamples',10);
fitter = model_fitting.non_linear.NonlinearModelComparison();
serial = fitter.run(specs,data,data,data,settings,UseParallel=false);
parallel = fitter.run(specs,data,data,data,settings,UseParallel=true);
verifyEqual(testCase,parallel.ExecutionMode,"Parallel");
verifyEqual(testCase,parallel.Ranking,serial.Ranking,'AbsTol',1e-10);
verifyEqual(testCase,parallel.Failures,serial.Failures);
verifyEqual(testCase,parallel.BestCandidateName,serial.BestCandidateName);
verifyEqual(testCase,parallel.TestMetrics,serial.TestMetrics,'AbsTol',1e-10);
end

function model = random_fit(~)
model = idtf(.001+rand*.001,[1 .3],0);
end

function testResumedCandidatePreservesSeedAndCanDeferTest(testCase)
[~,~,data,~] = fixture();
spec = struct('Name',"resumed",'Family',"test",'Fit',@random_fit);
settings = struct('MinimumValidationFitPercent',-1e10,'ResidualMaximumLagSamples',10);
path = [tempname,'.mat'];
cleanup = onCleanup(@() delete(path)); %#ok<NASGU>
observer = @(index,outcome) save_observed(path,index,outcome);
[outcomes,mode] = model_fitting.non_linear.NonlinearCandidateExecutor.run( ...
    spec,data,data,settings,false,Completed=observer,RandomSeeds=17);
saved = load(path);
verifyEqual(testCase,saved.index,1);
verifyEqual(testCase,saved.outcome.RandomSeed,17);
verifyEqual(testCase,saved.outcome.Row.Validation,outcomes{1}.Row.Validation);
selection = model_fitting.non_linear.NonlinearModelComparison().select( ...
    outcomes,data,[],settings,mode,EvaluateTest=false);
verifyEqual(testCase,selection.CandidateRandomSeeds,17);
verifyEqual(testCase,selection.BestCandidateName,"resumed");
end

function save_observed(path,index,outcome)
save(path,'index','outcome');
end

function model = fail_fit(~)
error('Test:FitFailed', 'Deliberate estimation failure.');
model = []; %#ok<UNRCH>
end

function [good, other, validation, test] = fixture()
good = idtf(.1, [1 -.8], .02);
other = idtf(.2, [1 -.8], .02);
t = (0:.02:4).';
u = 80 + 40 * sin(2*t);
validation = iddata(lsim(tf(good),u,t),u,.02);
% Test favors the other model; selection must still use validation.
test = iddata(lsim(tf(other),u,t),u,.02);
end

function testDelayRefinementUsesEligibleFinalistsAndHoldsOutTest(testCase)
rng(73);
input = randn(400, 1);
truth = idtf([0.2 0], [1 -0.7], 0.02, 'InputDelay', 4);
time = (0:numel(input)-1).' * 0.02;
validation = iddata(lsim(tf(truth), input, time), input, 0.02);
heldOut = iddata(-validation.OutputData, input, 0.02);
settings = struct('MinimumValidationFitPercent', 0, 'ResidualMaximumLagSamples', 12);
roundNames = strings(0, 1);
fitter = model_fitting.non_linear.NonlinearModelComparison();
result = fitter.search_delays(@delay_specifications, [0 1 2 8], @execute_round, ...
    validation, heldOut, settings);
verifyEqual(testCase, result.DelaySearch.SelectedSamples, 4);
verifyTrue(testCase, ismember(4, result.DelaySearch.Samples));
verifyFalse(testCase, result.DelaySearch.AtBoundary);
verifyTrue(testCase, result.TestMetrics.Available);
verifyEqual(testCase, numel(unique(roundNames)), numel(roundNames));
verifyFalse(testCase, any(string({result.FamilyFinalists.Family}) == "rejected"));
verifyLessThan(testCase, result.TestMetrics.MeanFitPercent, 0);

    function [outcomes, mode] = execute_round(specifications, ~)
        roundNames = [roundNames; string({specifications.Name}).'];
        [outcomes, mode] = model_fitting.non_linear.NonlinearCandidateExecutor.run( ...
            specifications, validation, validation, settings, false);
    end
end

function specifications = delay_specifications(delays)
specifications = struct('Name', {}, 'Family', {}, 'InputDelaySamples', {}, 'Fit', {});
for delay = delays
    model = idtf([0.2 0], [1 -0.7], 0.02, 'InputDelay', delay);
    specifications(end+1) = struct('Name', "delay " + delay, 'Family', "delayed", ...
        'InputDelaySamples', delay, 'Fit', @(data) model); %#ok<AGROW>
end
model = idtf([1e6 0], [1 -0.7], 0.02);
specifications(end+1) = struct('Name', "rejected at " + delays(1), 'Family', "rejected", ...
    'InputDelaySamples', delays(1), 'Fit', @(data) model);
end
