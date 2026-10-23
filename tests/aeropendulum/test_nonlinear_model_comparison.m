function tests = test_nonlinear_model_comparison
% Verify simulation ranking, failure retention, and untouched test selection.
tests = functiontests(localfunctions);
end

function testSelectionUsesValidationOnly(testCase)
[good, other, validation, test] = fixture();
training = validation;
specifications = [struct('Name', "correct", 'Family', "idnlgrey", ...
    'Fit', @(data) good), struct('Name', "other", 'Family', "idnlgrey", ...
    'Fit', @(data) other), struct('Name', "broken", 'Family', "test", ...
    'Fit', @(data) fail_fit(data))];
initialRandomState = rng;
fitter = model_fitting.NonlinearModelComparison();
result = fitter.run(specifications, training, validation, test);
verifyEqual(testCase, result.BestCandidateName, "correct");
verifyEqual(testCase, numel(result.Candidates), 2);
verifyEqual(testCase, result.Failures(1).Name, "broken");
verifyTrue(testCase, result.TestMetrics.Available);
verifyEqual(testCase, rng, initialRandomState);
end

function testAllFailuresAreExplicit(testCase)
[~, ~, data, ~] = fixture();
specification = struct('Name', "broken", 'Family', "test", ...
    'Fit', @(data) fail_fit(data));
fitter = model_fitting.NonlinearModelComparison();
verifyError(testCase, @() fitter.run(specification, data, data, data), ...
    'NonlinearComparison:NoCandidates');
end

function testModelSearchUsesDiscoveredCandidateOrders(testCase)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
specifications = AeropendulumModelInitializer.candidates([], [1 3], cfg.identification.modelSelection);
verifyEqual(testCase, string({specifications.Name}), ...
    ["Nonlinear EOM", "Sigmoid NLARX order 1", "Hammerstein-Wiener order 1", ...
    "Sigmoid NLARX order 3", "Hammerstein-Wiener order 3"]);
end

function model = fail_fit(~)
error('Test:FitFailed', 'Deliberate estimation failure.');
model = []; %#ok<UNRCH>
end

function [good, other, validation, test] = fixture()
normalization = struct('MotorOffCommandUs', 0, 'CommandSpanUs', 200);
good = idnlgrey('aeropendulum_nonlinear_eom', [1 1 3], ...
    [20; 1; 2; 3; .2; .1], zeros(3, 1), 0);
good.FileArgument = {normalization};
other = good;
other.Parameters(3).Value = 10;
t = (0:.02:4).';
u = 80 + 40 * sin(2*t);
[~, x] = ode45(@(time, state) aeropendulum_nonlinear_eom( ...
    time, state, interp1(t, u, time, 'previous', 'extrap'), ...
    20, 1, 2, 3, .2, .1, {normalization}), t, zeros(3, 1));
validation = iddata(x(:, 1), u, .02);
% Test favors the other model; this must never change the validation winner.
[~, x] = ode45(@(time, state) aeropendulum_nonlinear_eom( ...
    time, state, interp1(t, u, time, 'previous', 'extrap'), ...
    20, 1, 10, 3, .2, .1, {normalization}), t, zeros(3, 1));
test = iddata(x(:, 1), u, .02);
end
