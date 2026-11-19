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
profileFigure = figure('Name', 'Identification Profile Canvas', 'NumberTitle', 'off');
layout = tiledlayout(profileFigure, 3, 1);
names = ["Training", "Validation", "Extrapolation"];
profileLines = gobjects(3, 1);
profileAxes = gobjects(3, 1);
for index = 1:numel(names)
    dataset = data.(names(index));
    profileAxes(index) = nexttile(layout, index);
    yyaxis left;
    plot(dataset.InputData{1});
    yyaxis right;
    profileLines(index) = plot(dataset.OutputData{1});
    title(names(index));
end
analysis = DataRichnessAnalysis();
result = analysis.run(data, dynamics);
% The extrapolation tile was current when the reduction plot was requested.
assertTrue(testCase, all(isgraphics(profileAxes)));
assertTrue(testCase, all(isgraphics(profileLines)));
verifyNumElements(testCase, findall(profileFigure, 'Type', 'axes'), 3);
for index = 1:numel(names)
    dataset = data.(names(index));
    verifyEqual(testCase, profileLines(index).YData(:), dataset.OutputData{1});
    verifyEqual(testCase, profileAxes(index).Title.String, char(names(index)));
end
reductionFigure = findall(groot, 'Type', 'figure', 'Name', 'Model Order Reduction');
assertNumElements(testCase, reductionFigure, 1);
verifyNotEqual(testCase, reductionFigure, profileFigure);
verifyNotEmpty(testCase, reductionFigure.Children);
verifyFalse(testCase, any(result.CheckTable.OverallCheck == "FAIL"));
verifyEqual(testCase, result.EstimatedOrder, 1);
verifyTrue(testCase, all(result.CandidateOrders >= 1));
verifyClass(testCase, result.OrderDiscoveryModel, 'idss');
verifyEqual(testCase, result.RequiredExcitationOrder, 2*max(result.CandidateOrders));
verifyEqual(testCase, numel(unique(cellfun(@range, data.Validation.InputData))), 1);
verifyNotEqual(testCase, data.Extrapolation.InputData{1}(1), data.Extrapolation.InputData{1}(2));
end

function testRichnessRetainsFullN4sidCandidateRange(testCase)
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
verifyEqual(testCase, result.CandidateOrders, (1:result.OriginalOrder)');
verifyLessThanOrEqual(testCase, result.EstimatedOrder, result.OriginalOrder);
verifyEqual(testCase, result.RequiredExcitationOrder, 2 * max(result.CandidateOrders));
verifyEqual(testCase, result.CheckTable.RequiredExcitationOrder, repmat(result.RequiredExcitationOrder, 3, 1));
end

function testConstantValidationStillFails(testCase)
[data, dynamics] = fixture();
for index = 1:3
    data.Validation.InputData{index}(:) = 0;
end
analysis = DataRichnessAnalysis();
result = analysis.run(data, dynamics);
verifyEqual(testCase, result.CheckTable.OverallCheck(2), "FAIL");
verifyEqual(testCase, result.CheckTable.ExcitationCheck(2), "FAIL");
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
