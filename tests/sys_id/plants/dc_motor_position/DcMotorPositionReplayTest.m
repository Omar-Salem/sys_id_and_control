classdef (TestTags = {'DCMotor'}) DcMotorPositionReplayTest < matlab.unittest.TestCase
    properties (Access = private)
        Evidence
    end

    methods (TestClassSetup)
        function loadHardwareEvidence(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_open_loop.mat'));
        testCase.assertTrue(isfile(path), ...
            'Recorded DC motor position pulse, identification and validation experiments are required. Run the position hardware workflow; speed recordings cannot substitute.');
        testCase.Evidence = load(path);
        current = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_position','config.json'));
        testCase.assertEqual(testCase.Evidence.cfg,current, ...
            'The latest position hardware capture must match the active configuration.');
        testCase.assertTrue(testCase.Evidence.Passed && testCase.Evidence.IdentificationPassed && ...
            testCase.Evidence.ControllerIsDeploymentReady, ...
            'The latest real position open-loop run must pass identification and controller verification.');
        testCase.assertEqual(signals.ActuatorInput.upper_limit(testCase.Evidence.cfg.actuators),0, ...
            'Reacquire reverse-only position open-loop data for the active plant configuration.');
        end
    end

    methods (Test)
        function recordedSingleDirectionRunReplaysAcquisitionRichnessAndModelSelection(testCase)
        evidence = testCase.Evidence;
        policy = DcMotorPositionPolicy(evidence.systemDynamics);
        testCase.verifyInstanceOf(policy,'IdentificationPolicy');
        testCase.verifyFalse(isa(policy,'DcMotorVelocityIdentificationPolicy'), ...
            'Position must own its plant policy without inheriting velocity acceptance criteria.');
        workflow = LinearIdentificationWorkflow(DcMotorPositionPolicy.validation_policy(), ...
            @DcMotorPositionPolicy,"motorValidation");
        visibility = get(groot,'DefaultFigureVisible'); figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        calls = 0;
        io = struct('Acquire',@replay,'Save',@(~) []);
        acquired = workflow.acquire(evidence,io);
        testCase.verifyEqual(calls,numel(evidence.RawRuns.Identification));
        for index = 1:numel(acquired.identification.DataSets)
            actual = acquired.identification.DataSets(index);
            recorded = evidence.identification.DataSets(index);
            testCase.verifyEqual(actual.InputSamples,recorded.InputSamples);
            testCase.verifyEqual(actual.OutputSamples,recorded.OutputSamples);
            testCase.verifyEqual(actual.TimeSeconds,recorded.TimeSeconds);
            testCase.verifyEqual(actual.IdData.InputData,recorded.IdData.InputData);
            testCase.verifyEqual(actual.IdData.OutputData,recorded.IdData.OutputData);
            testCase.verifyEqual(actual.IdData.OutputName,{'filteredAngleRadians'});
        end
        state = evidence;
        state.identification = acquired.identification;
        richness = workflow.richness(state,io);
        testCase.verifyEqual(richness.richness.CandidateOrders,evidence.richness.CandidateOrders);
        state.richness = richness.richness;
        fitted = workflow.fit(state,io);
        result = fitted.modelFit;
        testCase.verifyEqual(result.BestCandidate.name,evidence.modelFit.BestCandidate.name);
        baseline = evidence.modelFit.BestCandidate.ValidationFitPercentByExperiment;
        tolerance = sqrt(eps)*max(1,max(abs(baseline)));
        testCase.verifyGreaterThanOrEqual(result.BestCandidate.ValidationFitPercentByExperiment,baseline-tolerance);
        minimumFit = evidence.cfg.identification.modelSelection.minimumValidationFitPercent;
        testCase.verifyGreaterThanOrEqual(result.BestCandidate.ValidationMinimumFitPercent,minimumFit);
        testCase.verifyTrue(result.ResponseAssessment.Passed);
        testCase.verifyGreaterThanOrEqual(result.ResponseAssessment.MotionIncrementFitPercentByExperiment,minimumFit);
            function raw = replay(~,~,commands,~)
                calls = calls+1;
                raw = evidence.RawRuns.Identification{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                direction = DcMotorPositionPolicy.command_direction(evidence.cfg);
                testCase.assertGreaterThanOrEqual(direction*double(commands),0);
            end
        end

        function recordedAngleFitsConstrainedArxWithoutEconometricsToolbox(testCase)
        evidence = testCase.Evidence;
        testCase.assertTrue(ismember('identification',fieldnames(evidence)), ...
            'Completed real position identification captures are required; the current evidence has not reached acquisition.');
        policy = DcMotorPositionPolicy(evidence.systemDynamics);
        model = policy.estimate_arx(evidence.identification.Training,[2 2 1]);
        assessment = policy.assess_model(model);
        testCase.verifyTrue(assessment.Passed,assessment.Message);
        testCase.verifyTrue(isfinite(policy.training_bic(model)));
        metrics = model_fitting.ModelFitMetrics.evaluate_dataset( ...
            evidence.identification.Validation,model,compareOptions('InitialCondition','z'));
        testCase.verifyTrue(metrics.Available);
        testCase.verifyEqual(numel(metrics.FitPercentByExperiment), ...
            numel(evidence.identification.Validation.OutputData));
        end

        function everyFinalistRetainsOnePositionIntegrator(testCase)
        evidence = testCase.Evidence;
        testCase.assertTrue(ismember('FamilyFinalists',fieldnames(evidence.modelFit)), ...
            'A real position capture with accepted fitted finalists is required; the snapshot retains a rejected identification run.');
        policy = DcMotorPositionPolicy(evidence.systemDynamics);
        for candidate = evidence.modelFit.FamilyFinalists(:).'
            assessment = policy.assess_model(candidate.model);
            testCase.verifyTrue(assessment.Passed,assessment.Message);
        end
        end

        function filteredAngleIsTheOnlyIdentificationOutput(testCase)
        evidence = testCase.Evidence;
        testCase.verifyEqual(evidence.identification.Training.OutputName,{'filteredAngleRadians'});
        testCase.verifyEqual(evidence.cfg.outputs(2).signalRole,config.OutputSignalRole.Diagnostic);
        testCase.verifyFalse(ismember('SettlingTime',fieldnames(evidence.systemDynamics)));
        end

        function recordedValidationReproducesTheSelectedScore(testCase)
        evidence = testCase.Evidence;
        testCase.assertTrue(ismember('BestModel',fieldnames(evidence.modelFit)) && ...
            ismember('deploymentReadiness',fieldnames(evidence)), ...
            'A real successful position identification/controller capture is required; do not manufacture a selected model for this fixture.');
        metrics = model_fitting.ModelFitMetrics.evaluate_dataset(evidence.identification.Validation, ...
            evidence.modelFit.BestModel,compareOptions('InitialCondition','z'));
        testCase.verifyEqual(metrics.FitPercentByExperiment, ...
            evidence.modelFit.BestCandidate.ValidationFitPercentByExperiment,'AbsTol',1e-8);
        testCase.verifyTrue(evidence.deploymentReadiness.ControllerIsDeploymentReady);
        end
    end
end
