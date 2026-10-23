function tests = test_data_richness
 tests = functiontests(localfunctions);
end

function testRichDataPasses(testCase)
[data, dynamics, settings] = fixture();
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics, settings);
verifyTrue(testCase, result.Passed);
end

function testConstantTrainingBlocked(testCase)
[data, dynamics, settings] = fixture();
for index = 1:3
    data.Training.InputData{index}(:) = 0;
end
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics, settings);
verifyFalse(testCase, result.Passed);
verifyFalse(testCase, result.CheckTable.MatrixPassed(1));
end

function testMissingFrequencyExcitationBlocked(testCase)
[data, dynamics, settings] = fixture();
dynamics.naturalFrequencyRadPerSecond = 1000;
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics, settings);
verifyFalse(testCase, result.Passed);
verifyFalse(testCase, any(result.CheckTable.FrequencyPassed));
end

function testNoResponseBlocked(testCase)
[data, dynamics, settings] = fixture();
for index = 1:3
    data.Validation.OutputData{index}(:) = 0;
end
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics, settings);
verifyFalse(testCase, result.Passed);
verifyFalse(testCase, result.CheckTable.ResponsePassed(2));
end

function [identification, dynamics, settings] = fixture()
state = rng;
cleanup = onCleanup(@() rng(state));
rng(17);
inputs = cell(3, 1);
outputs = cell(3, 1);
for index = 1:3
    inputs{index} = [zeros(100, 1); index * (rand(1900, 1) > .5)];
    outputs{index} = .1 * inputs{index};
end
data = struct('InputData', {inputs}, 'OutputData', {outputs}, 'Ts', .01);
identification = struct('Training', data, 'Validation', data, 'Test', data);
dynamics = struct('naturalFrequencyRadPerSecond', 8);
settings = struct('modelOrders', [2 3 4], 'richness', ...
    struct('maximumConditionNumber', 1e7, 'minimumHighFrequencyPowerPercent', 5, ...
    'minimumResponseToNoiseRatio', 9, 'minimumCommandLevels', 3));
end
