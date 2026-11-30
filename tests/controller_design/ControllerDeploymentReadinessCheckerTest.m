classdef ControllerDeploymentReadinessCheckerTest < matlab.unittest.TestCase
    methods (Test)
        function controllerFromRecordedMotorRunPassesReadiness(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_open_loop.mat'), ...
            'cfg','controller','controllerRobustness','deploymentReadiness');
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        evidence.cfg.closedLoopMCUProject=current.closedLoopMCUProject;
        generator=controller_design.codegen.PidControllerCodeGenerator();
        implementation=generator.prepare_controller_data(evidence.cfg,evidence.controller);
        checker=controller_design.ControllerDeploymentReadinessChecker();
        result=checker.run(evidence.cfg,evidence.controller,evidence.controllerRobustness,implementation);
        testCase.verifyTrue(result.ControllerIsDeploymentReady);
        testCase.verifyEqual(result.ControllerImplementation,evidence.deploymentReadiness.ControllerImplementation);
        end
    end
end
