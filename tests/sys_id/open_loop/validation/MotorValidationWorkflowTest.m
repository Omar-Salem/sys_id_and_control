classdef MotorValidationWorkflowTest < matlab.unittest.TestCase
    methods (Test)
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
        result=run_motor_validation(cfg,recorded.ValidatedOutputIndices,@replay, ...
            ActuatorIndices=recorded.ActuatorIndices);
        testCase.verifyTrue(result.Passed);
        testCase.verifyEqual(calls,numel(runs));
        testCase.verifyEqual(result.OutputSanity.Checks,recorded.OutputSanity.Checks);
        testCase.verifyEqual(result.Repeatability.Metrics,recorded.Repeatability.Metrics);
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
