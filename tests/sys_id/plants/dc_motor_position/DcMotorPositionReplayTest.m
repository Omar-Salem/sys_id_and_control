classdef DcMotorPositionReplayTest < matlab.unittest.TestCase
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
        testCase.assertEqual(signals.ActuatorInput.lower_limit(testCase.Evidence.cfg.actuators),0, ...
            'Reacquire forward-only position open-loop data; reversing captures cannot qualify the active plant.');
        end
    end

    methods (Test)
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
