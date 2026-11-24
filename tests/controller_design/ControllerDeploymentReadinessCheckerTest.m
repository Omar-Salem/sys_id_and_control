classdef ControllerDeploymentReadinessCheckerTest < matlab.unittest.TestCase
    methods (Test)
        function controllerFromRecordedMotorRunPassesReadiness(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_open_loop.mat'), ...
            'cfg','controller','controllerRobustness','deploymentReadiness');
        generator=controller_design.codegen.PidControllerCodeGenerator();
        implementation=generator.prepare_controller_data(evidence.cfg,evidence.controller);
        checker=controller_design.ControllerDeploymentReadinessChecker();
        result=checker.run(evidence.cfg,evidence.controller,evidence.controllerRobustness,implementation);
        testCase.verifyTrue(result.ControllerIsDeploymentReady);
        testCase.verifyEqual(result.ControllerImplementation,evidence.deploymentReadiness.ControllerImplementation);
        end
    end
end
