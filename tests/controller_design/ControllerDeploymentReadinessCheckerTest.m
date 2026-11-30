classdef ControllerDeploymentReadinessCheckerTest < matlab.unittest.TestCase
    methods (Test)
        function recordedMotorControllerVerifiesCompositionBeforePublication(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_open_loop.mat')));
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        policy=DcMotorVelocityDeadzonePolicy();
        plan=DeadzonePlanner(policy,cfg,saved.systemDynamics).run();
        deadzone=saved.deadzone;
        deadzone.Timing=plan.Timing;
        verifier=policy.controller_verifier(cfg,deadzone,saved.identification);
        folder=tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        visible=get(groot,'DefaultFigureVisible'); figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visible));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        copyfile(fullfile(cfg.closedLoopMCUProject.path,'platformio.ini'),fullfile(folder,'platformio.ini'));
        cfg.closedLoopMCUProject.path=folder;
        generator=controller_design.codegen.PidControllerCodeGenerator();
        data=generator.prepare_controller_data(cfg,saved.controller);
        result=generator.run(cfg,data,@(d,p,l,s) verifier.run(d,p,l,s,@(~) []));
        testCase.verifyTrue(result.Verification.Passed);
        testCase.verifyTrue(all(structfun(@(value)value,result.Verification.Composed.Checks)));
        testCase.verifyTrue(all(structfun(@(value)value,result.Verification.Composed.Coverage)));
        testCase.verifyTrue(result.Verification.Composed.Coverage.StopBeforeApply);
        testCase.verifyTrue(result.Verification.Composed.Coverage.CompensationExercised);
        testCase.verifyTrue(result.Verification.Composed.Coverage.ZeroVelocityDisables);
        for index=1:numel(result.Verification.Trials)
            trial=result.Verification.Trials(index);
            recorded=saved.identification.DataSets(2).OutputSamples{index};
            testCase.verifyEqual(trial.Inputs(:,2),single(recorded(1:size(trial.Inputs,1),1)));
        end
        published=fullfile(result.Path,'controller_generated_api.c');
        before=fileread(published);
        filesBefore=dir(result.Path);
        state=saved;
        state.cfg=cfg;
        state.deadzone=deadzone;
        state.frictionVerification=policy.verify_implementation(cfg,deadzone);
        % Require more real samples than the capture contains; do not pad it.
        state.cfg.controller.generatedCodeVerification.phaseDurationSeconds = ...
            size(saved.identification.DataSets(2).OutputSamples{1},1)/cfg.mcu.sampleRateHz;
        workflow=LinearIdentificationWorkflow(DcMotorVelocityIdentificationPolicy.validation_policy(), ...
            @(~) DcMotorVelocityIdentificationPolicy(),"motorValidation");
        retained=struct();
        io=struct('Save',@retain);
        testCase.verifyError(@() workflow.control(state,io), ...
            'ControllerVerification:RecordedDurationRequired');
        testCase.verifyFalse(retained.deploymentReadiness.ControllerIsDeploymentReady);
        testCase.verifyFalse(retained.deploymentReadiness.Checks(end).Passed);
        testCase.verifyEqual(fileread(published),before, ...
            'A failed composed verification must leave the previously verified firmware sources intact.');
        filesAfter=dir(result.Path);
        testCase.verifyEqual({filesAfter.name},{filesBefore.name});
        testCase.verifyEqual([filesAfter.bytes],[filesBefore.bytes]);
        testCase.verifyEqual([filesAfter.datenum],[filesBefore.datenum]);
            function retain(fields)
                names=fieldnames(fields);
                for member=1:numel(names)
                    retained.(names{member})=fields.(names{member});
                end
            end
        end

        function controllerFromRecordedMotorRunPassesReadiness(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_open_loop.mat')), ...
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
