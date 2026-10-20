classdef ControllerDeploymentReadinessCheckerTest < matlab.unittest.TestCase
    methods (Test)
        function delayedPlantFeedbackIsWarningFree(testCase)
        [cfg, implementation] = testCase.inputs();
        plant = tf([0.03 0], [1 -0.9], 0.01, 'InputDelay', 2);
        checker = controller_design.ControllerDeploymentReadinessChecker();
        testCase.verifyWarningFree(@() checker.run(cfg, struct('Plant', plant), ...
            struct('ControllerIsRobust', true), implementation));
        end

        function unstableImplementedLoopStillFailsReadiness(testCase)
        [cfg, implementation] = testCase.inputs();
        plant = tf(1, [1 -1.2], 0.01);
        checker = controller_design.ControllerDeploymentReadinessChecker();
        result = checker.run(cfg, struct('Plant', plant), ...
            struct('ControllerIsRobust', true), implementation);
        stability = result.Checks([result.Checks.Name] == "implemented discrete closed-loop stability");
        testCase.verifyFalse(stability.Passed);
        testCase.verifyFalse(result.ControllerIsDeploymentReady);
        end
    end

    methods (Access = private)
        function [cfg, implementation] = inputs(testCase)
        project = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
        file = fopen(fullfile(project.Folder, 'platformio.ini'), 'w');
        fclose(file);
        cfg = struct('mcu', struct('sampleRateHz', 100), ...
            'actuators', struct('lowerLimit', -230, 'upperLimit', 230), ...
            'closedLoopMCUProject', struct('path', project.Folder));
        implementation = struct('sampleTimeSeconds', single(0.01), ...
            'proportionalGain', single(0.1), 'integralGain', single(0), ...
            'derivativeGain', single(0), 'filterCoefficient', single(0), ...
            'antiWindupMode', "clamping", 'discreteController', tf(0.1, 1, 0.01));
        end
    end
end
