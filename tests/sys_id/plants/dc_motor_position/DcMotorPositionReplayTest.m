classdef DcMotorPositionReplayTest < matlab.unittest.TestCase
    properties (Access = private)
        Evidence
    end

    methods (TestClassSetup)
        function loadHardwareEvidence(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_open_loop.mat');
        testCase.assertTrue(isfile(path), ...
            'Recorded DC motor position pulse, identification and validation experiments are required. Run the position hardware workflow; speed recordings cannot substitute.');
        testCase.Evidence = load(path,'cfg','systemDynamics','identification','modelFit','deploymentReadiness');
        end
    end

    methods (Test)
        function everyFinalistRetainsOnePositionIntegrator(testCase)
        evidence = testCase.Evidence;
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
        metrics = model_fitting.ModelFitMetrics.evaluate_dataset(evidence.identification.Validation, ...
            evidence.modelFit.BestModel,compareOptions('InitialCondition','z'));
        testCase.verifyEqual(metrics.FitPercentByExperiment, ...
            evidence.modelFit.BestCandidate.ValidationFitPercentByExperiment,'AbsTol',1e-8);
        testCase.verifyTrue(evidence.deploymentReadiness.ControllerIsDeploymentReady);
        end
    end
end
