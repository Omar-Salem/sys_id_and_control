classdef MotorValidationWorkflowTest < matlab.unittest.TestCase
    methods (Test)
        function selectedAuxiliaryResponseKeepsItsRoleAndRejectsRawDiagnostics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_validation.mat'),'motorValidation');
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor','config.json'));
        raw=saved.motorValidation.RawRuns.OutputSanity{1};
        cfg.outputs(1).signalRole=config.OutputSignalRole.Auxiliary;
        acquisition.RunValidator.validate_output_sanity(raw,'recorded auxiliary response',cfg,1);
        testCase.verifyEqual(cfg.outputs(1).signalRole,config.OutputSignalRole.Auxiliary);
        testCase.verifyError(@() acquisition.RunValidator.validate_output_sanity( ...
            raw,'recorded raw diagnostic',cfg,2),'SYSID:DiagnosticResponse');
        end

        function recordedHardwareRunPassesEveryValidationStage(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_validation.mat'), ...
            'cfg','motorValidation');
        recorded=evidence.motorValidation;
        stages={'OutputSanity','SystemDynamics','NoiseProfile','Repeatability','OutputRange'};
        runs=cell(0,1);
        for stage=1:numel(stages)
            runs=[runs;recorded.RawRuns.(stages{stage})(:)]; %#ok<AGROW>
        end
        visibility=get(groot,'DefaultFigureVisible');
        figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        calls=0;
        cfg=evidence.cfg;
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor','config.json'));
        testCase.assertEqual(string({cfg.outputs.name}),string({current.outputs.name}));
        for index=1:numel(current.outputs)
            cfg.outputs(index).signalType=current.outputs(index).signalType;
            cfg.outputs(index).signalRole=current.outputs(index).signalRole;
        end
        policies=struct('OutputSanityDelta',@OutputSanityAnalysis.assess_deltas, ...
    'SystemDynamicsInput',DcMotorSystemDynamicsInputPolicy(), ...
            'Fitter',FopdtStepResponseFitter(),'NoiseProfile',NoiseProfilePolicy(), ...
            'RepeatabilityRequired',@(~) true, ...
            'PoweredRepeatability',@(~,~) [], ...
            'Repeatability',TwoToneRepeatabilityPolicy([],0,[]),'OutputRange',OutputRangePolicy(), ...
            'ValidateCapture',@(~,~,~) []);
        options=struct('ActuatorIndices',recorded.ActuatorIndices,'Label',"",'ThrowOnFailure',true);
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,policies,@replay,options);
        testCase.verifyTrue(result.Passed);
        testCase.verifyTrue(result.Repeatability.QualificationRequired);
        testCase.verifyEqual(calls,numel(runs));
        testCase.verifyEqual(result.OutputSanity.Checks,recorded.OutputSanity.Checks);
        testCase.verifyEqual(result.Repeatability.Metrics,recorded.Repeatability.Metrics, ...
            'AbsTol',eps(max(recorded.Repeatability.TimeSeconds)));
        testCase.verifyEqual(result.OutputRange.DiscoveredOutputs,recorded.OutputRange.DiscoveredOutputs);
            function raw=replay(cfg,protocol,commands,name)
                calls=calls+1;
                testCase.assertLessThanOrEqual(calls,numel(runs));
                raw=runs{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol,cfg.mcu.sampleRateHz,name);
            end
        end
    end
end
