classdef DcMotorReplayTest < matlab.unittest.TestCase
    properties (Access = private)
        Replay
    end

    methods (TestClassSetup)
        function loadSavedAcquisition(testCase)
        repositoryRoot = fileparts(fileparts(fileparts(fileparts(fileparts(mfilename('fullpath'))))));
        evidencePath = fullfile(repositoryRoot, 'sys_id', 'plants', 'dc_motor', 'data', 'dc_motor_open_loop.mat');
        testCase.assertTrue(isfile(evidencePath), ...
            'Recorded DC motor open-loop evidence is required.');
        testCase.Replay = load(evidencePath, 'cfg', 'identification', 'modelFit', 'systemDynamics', 'richness');
        end
    end

    methods (Test)
        function recordedClosedLoopRunUsesOneFigureForControlsAndMetrics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_closed_loop.mat'), ...
            'cfg','closedLoopRun');
        run=evidence.closedLoopRun;
        requirements=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor','config.json'));
        evidence.cfg.controller.performance=requirements.controller.performance;
        dynamics=testCase.Replay.systemDynamics;
        actuatorLimits=signals.ActuatorInput.configured_input_limits(evidence.cfg.actuators);
        referenceLimits=sort(dynamics.YInitial+dynamics.Gain*(actuatorLimits-dynamics.BaselineCommand));
        performance=DcMotorControllerPerformance.analyze(evidence.cfg,run, ...
            dynamics.SettlingTime,referenceLimits);
        figures=findall(groot,'Type','figure');
        visibility=get(groot,'DefaultFigureVisible');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        limits=referenceLimits;
        ui=DcMotorReferenceUi.make_live_telemetry_ui(limits,run.ReferenceRadPerSec(1));
        testCase.verifyNumElements(setdiff(findall(groot,'Type','figure'),figures),1);
        testCase.verifyEqual(ui.slider.Parent,ui.figure);
        ui.slider.Value=min(run.ReferenceRadPerSec);
        ui.slider.Callback(ui.slider,[]);
        testCase.verifyEqual(getappdata(ui.figure,'referenceVelocityRadPerSec'),min(run.ReferenceRadPerSec));
        testCase.verifyNumElements(findobj(ui.figure,'Style','pushbutton','String','Stop'),1);
        DcMotorReferenceUi.show_performance(ui,performance);
        testCase.verifySubstring(join(string(ui.summary.String),newline),"TRAJECTORY TRACKING");
        testCase.verifySubstring(join(string(ui.summary.String),newline),"Normalized RMS error");
        testCase.verifySubstring(join(string(ui.summary.String),newline), ...
            sprintf('for %.1f%% of the run',performance.InTolerancePercent));
        testCase.verifyEmpty(findobj(ui.figure,'Style','popupmenu'));
        testCase.verifySubstring(join(string(ui.summary.String),newline), ...
            sprintf('IAE   %.3g rad',performance.IAE));
        testCase.verifyGreaterThanOrEqual(performance.InTolerancePercent,0);
        testCase.verifyLessThanOrEqual(performance.InTolerancePercent,100);
        testCase.verifyGreaterThanOrEqual(performance.TrackingLagSeconds,0);
        testCase.verifyLessThanOrEqual(performance.TrackingLagSeconds,performance.LagSearchMaximumSeconds);
        testCase.verifyEqual(performance.SampleCount,numel(run.FilteredVelocityRadPerSec));
        testCase.verifyEqual(performance.AverageAbsoluteErrorRadPerSec, ...
            performance.IAE/performance.DurationSeconds);
        testCase.verifyEqual(performance.TrackingBandFraction,requirements.controller.performance.trackingBandFraction);
        end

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
