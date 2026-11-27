classdef RepeatabilityAnalysisTest < matlab.unittest.TestCase
    methods (Test)
        function recordedMotorMeasurementsPreserveP95AndPeakEvidence(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_validation.mat'), ...
            'motorValidation');
        recorded=evidence.motorValidation.Repeatability;
        count=numel(recorded.RawRuns);
        outputs=zeros(size(recorded.OutputMatrix));
        active=numel(recorded.ResetInput)+(1:numel(recorded.ActiveInput));
        for run=1:count
            measured=signals.RunData.primary_output(recorded.RawRuns{run});
            outputs(:,run)=measured(active);
        end
        testCase.verifyEqual(outputs,recorded.OutputMatrix);
        metrics=RepeatabilityAnalysis.calculate_metrics(recorded.TimeSeconds,outputs);
        testCase.verifyEqual(metrics,recorded.Metrics);
        testCase.verifyLessThanOrEqual(metrics.RepeatabilityNoisePercent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent);
        testCase.verifyLessThanOrEqual(metrics.WorstRunDeviationP95Percent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent);
        testCase.verifyGreaterThan(metrics.PeakDeviationPercent, ...
            RepeatabilityAnalysis.MaximumDeviationPercent);
        end

        function recordedMotorRunsPassAcceptanceDespiteBriefPeaks(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(fullfile(root,'sys_id','plants','dc_motor','data','dc_motor_validation.mat'), ...
            'cfg','motorValidation');
        validation=evidence.motorValidation;
        recorded=validation.Repeatability;
        cfg=evidence.cfg;
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor','config.json'));
        testCase.assertEqual(string({cfg.outputs.name}),string({current.outputs.name}));
        for index=1:numel(current.outputs)
            cfg.outputs(index).signalType=current.outputs(index).signalType;
            cfg.outputs(index).signalRole=current.outputs(index).signalRole;
        end
        cfg.actuators=cfg.actuators(validation.ActuatorIndices);
        cfg.outputs=cfg.outputs(validation.ValidatedOutputIndices);
        protocol=validation.Protocol;
        dynamics=struct('BandwidthHz',max([validation.SystemDynamics.BandwidthHz]), ...
            'SettlingTime',max([validation.SystemDynamics.SettlingTime]));
        previousVisibility=get(groot,'DefaultFigureVisible');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',previousVisibility));
        previousFigures=findall(groot,'Type','figure');
        testCase.addTeardown(@() delete(setdiff(findall(groot,'Type','figure'),previousFigures)));
        calls=0;
        analysis=RepeatabilityAnalysis(TwoToneRepeatabilityPolicy(),cfg,protocol,dynamics,@replay);
        result=analysis.run();
        testCase.verifyEqual(calls,numel(recorded.RawRuns));
        testCase.verifyEqual(result.Metrics,recorded.Metrics);
            function raw=replay(~,~,commands,~)
                calls=calls+1;
                raw=recorded.RawRuns{calls};
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol, ...
                    cfg.mcu.sampleRateHz,'recorded motor hardware capture');
            end
        end

    end
end
