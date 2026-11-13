classdef DcMotorReplayTest < matlab.unittest.TestCase
    properties (Access = private)
        Replay
    end

    methods (TestClassSetup)
        function loadSavedAcquisition(testCase)
        repositoryRoot = fileparts(fileparts(fileparts(fileparts(fileparts(mfilename('fullpath'))))));
        fixturePath = fullfile(repositoryRoot, 'sys_id', 'open_loop', 'resources', ...
            'dc_motor', 'dc_motor_replay.mat');
        testCase.assumeTrue(isfile(fixturePath), ...
            'Save the acquired DC motor workspace fixture to run this optional replay.');
        testCase.Replay = load(fixturePath, 'cfg', 'identification', 'modelFit', 'systemDynamics', 'richness');
        end
    end

    methods (Test)
        function selectionMatchesSavedDecision(testCase)
        replay = testCase.Replay;
        selector = model_fitting.linear.LinearModelSelector();
        selected = selector.select(replay.modelFit.Candidates, ...
            replay.modelFit.SelectionSettings, ...
            replay.cfg.controller.robustnessRequirements.directFeedthroughTolerance);
        testCase.verifyEqual(selected.BestCandidate.name, replay.modelFit.BestCandidate.name);
        testCase.verifyEqual([selected.FamilyFinalists.name], [replay.modelFit.FamilyFinalists.name]);
        end

        function measuredDelaySearchPreservesSavedValidationFit(testCase)
        replay = testCase.Replay;
        previousVisibility = get(groot, 'DefaultFigureVisible');
        restoreVisibility = onCleanup(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        existingFigures = findall(groot, 'Type', 'figure');
        cleanupFigures = onCleanup(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        fitter = model_fitting.linear.LinearModelFitter();
        captured = evalc(['result = fitter.run(replay.identification, replay.richness, replay.systemDynamics, ' ...
            'replay.modelFit.SelectionSettings, replay.cfg.controller.robustnessRequirements.directFeedthroughTolerance);']);
        baseline = replay.modelFit.BestCandidate.ValidationFitPercentByExperiment;
        tolerance = sqrt(eps) * max(1, max(abs(baseline)));
        testCase.verifyGreaterThanOrEqual(result.BestCandidate.ValidationFitPercentByExperiment, baseline - tolerance);
        testCase.verifyTrue(ismember(replay.modelFit.BestCandidate.effectiveInputDelaySamples, result.InputDelayCandidates));
        testCase.verifySubstring(captured, 'Selected model');
        end

        function simulationMatchesSavedValidationScores(testCase)
        replay = testCase.Replay;
        actual = model_fitting.ModelFitMetrics.evaluate_dataset( ...
            replay.identification.Validation, replay.modelFit.BestModel, ...
            compareOptions('InitialCondition', 'z'));
        testCase.verifyTrue(actual.Available);
        testCase.verifyEqual(actual.MeanFitPercent, ...
            replay.modelFit.BestCandidate.ValidationMeanFitPercent, 'AbsTol', 1e-8);
        end
    end
end
