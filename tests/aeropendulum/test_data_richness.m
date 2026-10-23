function tests = test_data_richness
 tests = functiontests(localfunctions);
end

function testRichDataPasses(testCase)
[data, dynamics] = fixture();
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyTrue(testCase, result.Passed);
verifyEqual(testCase, result.EstimatedOrder, 1);
verifyTrue(testCase, all(result.CandidateOrders >= 1));
verifyClass(testCase, result.OrderDiscoveryModel, 'idss');
verifyEqual(testCase, result.HankelRows, 2 * result.EstimatedOrder);
end

function testConstantTrainingBlocked(testCase)
[data, dynamics] = fixture();
for index = 1:3
    data.Training.InputData{index}(:) = 0;
end
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyFalse(testCase, result.Passed);
verifyFalse(testCase, result.CheckTable.MatrixPassed(1));
end

function testMissingFrequencyExcitationBlocked(testCase)
[data, dynamics] = fixture();
dynamics.naturalFrequencyRadPerSecond = 1000;
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyFalse(testCase, result.Passed);
verifyFalse(testCase, any(result.CheckTable.FrequencyPassed));
end

function testNoResponseBlocked(testCase)
[data, dynamics] = fixture();
for index = 1:3
    data.Validation.OutputData{index}(:) = 0;
end
analysis = AeropendulumDataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyFalse(testCase, result.Passed);
verifyFalse(testCase, result.CheckTable.ResponsePassed(2));
end

function [identification, dynamics] = fixture()
state = rng;
cleanup = onCleanup(@() rng(state));
rng(17);
experiments = cell(3, 1);
for index = 1:3
    input = [zeros(100, 1); index * (rand(1900, 1) > .5)];
    output = filter([0 .03], [1 -.7], input);
    experiments{index} = iddata(output, input, .01);
end
data = merge(experiments{:});
identification = struct('Training', data, 'Validation', data, 'Test', data);
dynamics = struct('naturalFrequencyRadPerSecond', 8, 'dampingRatio', .5);
end
