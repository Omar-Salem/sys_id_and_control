function tests = test_horizon_protection
tests = functiontests(localfunctions);
end

function testGuardLatchesAndFailsClosed(testCase)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
sourceRoot = fullfile(root, 'firmware', 'plants', 'aeropendulum', ...
    'aeropendulum_open_loop', 'src');
actuatorRoot = fullfile(root, 'firmware', 'actuators', 'esc', 'src');
testSource = fullfile(root, 'tests', 'aeropendulum', 'test_horizon_protection.cpp');
executable = tempname;
[status, output] = system(sprintf( ...
    'clang++ -std=c++11 -Wall -Wextra -Werror -I"%s" -I"%s" "%s" "%s" -o "%s"', ...
    sourceRoot, actuatorRoot, fullfile(sourceRoot, 'HorizonProtectedActuator.cpp'), ...
    testSource, executable));
assertEqual(testCase, status, 0, output);
cleanup = onCleanup(@() delete(executable));
[status, output] = system(sprintf('"%s"', executable));
verifyEqual(testCase, status, 0, output);
end
