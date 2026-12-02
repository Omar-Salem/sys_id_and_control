function results = run_repository_tests()
% Required gate: both DC motor plants must pass using real recorded fixtures.
root = fileparts(fileparts(mfilename('fullpath')));
previous = pwd; cleanup = onCleanup(@() cd(previous)); cd(root);
setup_sys_id_paths();
addpath(fullfile(root,'tests'),fullfile(root,'tests','helpers'));
[status,output] = system('python3 tests/check_repository_rules.py');
fprintf('%s',output);
assert(status==0,'Tests:RepositoryRules','Repository rule checks failed.');
discovered = testsuite(fullfile(root,'tests'),'IncludeSubfolders',true);
suite = discovered.selectIf(matlab.unittest.selectors.HasTag('DCMotor'));
excluded = discovered.selectIf(~matlab.unittest.selectors.HasTag('DCMotor'));
fprintf('DC motor gate: %d tests; %d tests outside the active plant scope.\n',numel(suite),numel(excluded));
disp(string({excluded.Name}).');
assert(~isempty(suite),'Tests:NoTests','No regression tests were discovered.');
runner = matlab.unittest.TestRunner.withTextOutput();
pool = parpool('Processes',2);
poolCleanup = onCleanup(@() delete(pool));
fprintf('Running %d recorded-hardware tests on %d process workers.\n',numel(suite),pool.NumWorkers);
results = runner.runInParallel(suite);
assert(numel(results)==numel(suite),'Tests:IncompleteParallelRun', ...
    'The parallel run must return a result for every test in the DC motor gate.');
disp(table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
    [results.Incomplete].',[results.Duration].', ...
    'VariableNames',{'Test','Passed','Failed','Incomplete','Seconds'}));
assert(all([results.Passed]) && ~any([results.Incomplete]), ...
    'Tests:RegressionGateFailed', ...
    'Regression gate failed: %d failed and %d incomplete out of %d tests. Missing captures are failures; do not report the change ready.', ...
    sum([results.Failed]),sum([results.Incomplete]),numel(results));
end
