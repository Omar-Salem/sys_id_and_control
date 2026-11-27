classdef ElectricalIdentificationReplayTest < matlab.unittest.TestCase
    methods (Test)
        function activeDatasetPreservesRecordedElectricalChannels(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat');
        testCase.assertTrue(isfile(path),'Recorded aeropendulum electrical acquisition is required.');
        saved=load(path,'cfg','identification');
        data=saved.identification;
        raw=data.RawRuns{1};
        types=lower(string({saved.cfg.outputs.signalType}));
        testCase.assertEqual(nnz(types=="disturbance"),1);
        testCase.assertEqual(nnz(types=="auxiliary"),1);
        first=getexp(data.Training,1);
        testCase.assertEqual(size(first.InputData,2),2,'A current two-input acquisition is required.');
        testCase.assertEqual(size(first.OutputData,2),2,'A current angle/current acquisition is required.');
        testCase.verifyEqual(first.InputData(:,1),double(raw.u)-saved.cfg.actuators(1).lowerLimit);
        testCase.verifyEqual(first.InputData(:,2),double(raw.y(:,types=="disturbance")));
        testCase.verifyEqual(first.OutputData(:,2),double(raw.y(:,types=="auxiliary")));
        testCase.verifyEqual(first.OutputData(:,1),unwrap(double(raw.y(:,1)))- ...
            data.EquilibriumMap.BaselinePitchRadians);
        testCase.verifyEqual(signals.RunData.model_inputs(raw,saved.cfg), ...
            [double(raw.u),double(raw.y(:,types=="disturbance"))]);
        testCase.verifyEqual(signals.RunData.model_outputs(raw,saved.cfg), ...
            double(raw.y(:,[1,find(types=="auxiliary")])));
        testCase.verifyEqual(config.SignalConfig.operational_output_indices(saved.cfg),1);
        end

        function nativeNonlinearModelUsesMeasuredPathDelays(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','aeropendulum','data','aeropendulum_open_loop.mat');
        testCase.assertTrue(isfile(path),'Recorded nonlinear identification evidence is required.');
        saved=load(path,'best_model','modelFit');
        model=saved.best_model;fit=saved.modelFit;
        testCase.verifyClass(model,'idnlarx');
        testCase.verifyEqual(size(model),[2 2]);
        testCase.verifyEqual(model.InputName,{'escPulseWidthAboveMotorOff';'busVoltageVolts'});
        testCase.verifyEqual(model.OutputName,{'angleFromHanging';'currentMilliamps'});
        expected=model_fitting.InputDelaySearch.channel_candidates(fit.DelaySearch.Evidence);
        testCase.verifyEqual(fit.DelaySearch.Matrices,expected);
        testCase.verifyEqual(fit.DelaySearch.SelectedInputOutputSamples,model.UserData.InputOutputDelaySamples);
        testCase.verifyFalse(any(model.OutputFcn(1).LinearFcn.Free(1:3)));
        testCase.verifyTrue(fit.TestMetrics.Available);
        testCase.verifyGreaterThanOrEqual(fit.TestMetrics.MinimumFitPercent,fit.Settings.MinimumValidationFitPercent);
        end

        function staticReadingUsesOnlyItsRecordedSettledInterval(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        path=fullfile(root,'sys_id','plants','thrust_stand','static_thrust_map_acquisition.mat');
        testCase.assertTrue(isfile(path),'Recorded thrust and electrical calibration is required.');
        saved=load(path,'acquisitionRecord');record=saved.acquisitionRecord;
        for index=1:numel(record.Attempts)
            attempt=record.Attempts{index};
            if ~attempt.Accepted, continue; end
            summary=ThrustStandCalibrationAcquisition.settled_electrical_summary( ...
                record.ElectricalTelemetry,attempt.CommandUs,attempt.SettledAtSeconds, ...
                attempt.ReadingTimesSeconds,record.Config.mcu.sampleRateHz);
            samples=record.ElectricalTelemetry(summary.FirstSampleIndex:summary.LastSampleIndex,:);
            testCase.verifyEqual(summary,attempt.Electrical);
            testCase.verifyEqual(attempt.BusVoltageVolts,mean(samples.BusVoltageVolts));
            testCase.verifyEqual(attempt.CurrentMilliamps,mean(samples.CurrentMilliamps));
            testCase.verifyGreaterThanOrEqual(samples.ReceivedAtSeconds,attempt.SettledAtSeconds);
            testCase.verifyLessThanOrEqual(samples.ReceivedAtSeconds,attempt.ReadingTimesSeconds);
            testCase.verifyEqual(samples.EscPulseWidthUs,repmat(attempt.CommandUs,height(samples),1));
        end
        testCase.verifyNotEmpty(record.PairedReadings);
        end
    end
end
