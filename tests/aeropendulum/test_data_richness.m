function tests = test_data_richness
tests = functiontests(localfunctions);
end

function setup(testCase)
visibility = get(groot, 'DefaultFigureVisible');
set(groot, 'DefaultFigureVisible', 'off');
testCase.addTeardown(@() set(groot, 'DefaultFigureVisible', visibility));
testCase.addTeardown(@() close('all'));
end

function testContinuousChirpsAndImmediateTestChangesNeedNoPulseBaseline(testCase)
[data, dynamics] = fixture();
analysis = DataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyFalse(testCase, any(result.CheckTable.OverallCheck == "FAIL"));
verifyEqual(testCase, result.EstimatedOrder, 1);
verifyTrue(testCase, all(result.CandidateOrders >= 1));
verifyClass(testCase, result.OrderDiscoveryModel, 'idss');
verifyEqual(testCase, result.HankelRows, 2*max(result.CandidateOrders));
verifyEqual(testCase, numel(unique(cellfun(@range, data.Validation.InputData))), 1);
verifyNotEqual(testCase, data.Extrapolation.InputData{1}(1), data.Extrapolation.InputData{1}(2));
end

function testRichnessCoversOrdersAboveTheDominantOrder(testCase)
[data, dynamics] = fixture();
for name = ["Training", "Validation", "Extrapolation"]
    dataset = data.(name);
    inputs = dataset.InputData;
    outputs = dataset.OutputData;
    for experiment = 1:numel(inputs)
        outputs{experiment} = filter([0 1], [1 -0.95], inputs{experiment}) + ...
            filter([0 0.4], [1 0.7], inputs{experiment});
    end
    dataset.OutputData = outputs;
    data.(name) = dataset;
end
analysis = DataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyGreaterThan(testCase, max(result.CandidateOrders), result.EstimatedOrder);
verifyEqual(testCase, result.HankelRows, 2 * max(result.CandidateOrders));
verifyEqual(testCase, result.CheckTable.HankelRows, repmat(result.HankelRows, 3, 1));
end

function testConstantValidationStillFails(testCase)
[data, dynamics] = fixture();
for index = 1:3
    data.Validation.InputData{index}(:) = 0;
end
analysis = DataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyEqual(testCase, result.CheckTable.OverallCheck(2), "FAIL");
verifyEqual(testCase, result.CheckTable.MatrixCheck(2), "FAIL");
verifyError(testCase, @() DataRichnessAnalysis.require_usable(result), 'SYSID:InsufficientRichness');
end

function testMissingFrequencyExcitationStillFails(testCase)
[data, dynamics] = fixture();
dynamics.BandwidthHz = 1000/(2*pi);
analysis = DataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyTrue(testCase, all(result.CheckTable.FrequencyCheck == "FAIL"));
end

function [identification, dynamics] = fixture()
state = rng;
cleanup = onCleanup(@() rng(state));
rng(17);
t = (0:1999)'*.01;
training = cell(3, 1);
validation = cell(3, 1);
extrapolation = cell(3, 1);
for index = 1:3
    u = double(rand(2000, 1) > .5);
    training{index} = iddata(filter([0 .03], [1 -.7], u), u, .01);
    u = chirp(t, .1, 20, 6);
    validation{index} = iddata(filter([0 .03], [1 -.7], u), u, .01);
    u = rand(2000, 1);
    extrapolation{index} = iddata(filter([0 .03], [1 -.7], u), u, .01);
end
identification = struct('Training', merge(training{:}), ...
    'Validation', merge(validation{:}), 'Extrapolation', merge(extrapolation{:}));
dynamics = struct('BandwidthHz', 8/(2*pi));
end
