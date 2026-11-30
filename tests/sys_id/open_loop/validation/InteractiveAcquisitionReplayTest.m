classdef InteractiveAcquisitionReplayTest < matlab.unittest.TestCase
    properties (Access=private)
        Capture
    end
    methods (TestClassSetup)
        function requireRecordedHardwareWireTrace(testCase)
        testCase.Capture = load(hardware_fixture('interactive/dc_motor_position_output_range.mat'));
        end
    end
    methods (Test)
        function recordedNormalCompletionConsumesAllSamples(testCase)
        capture = load(hardware_fixture('interactive/dc_motor_position_zero_complete.mat'));
        [connection,path] = testCase.replay_connection(capture);
        raw = acquisition.Firmware.read_interactive_session(connection,path,capture.raw.Transport.ExpectedFirmware, ...
            capture.cfg.mcu,capture.protocol,0,capture.raw.expectedSampleCount, ...
            capture.protocol.preResponseCommandSampleCount,@(~) 0,@(~) false,@(~) 0, ...
            'recorded normal completion',@(~,~) [],false);
        testCase.verifyFalse(raw.isPartial || raw.stoppedByCondition || raw.recoveryStarted);
        testCase.verifyEqual(raw.t,capture.raw.t);
        testCase.verifyEqual(raw.u,capture.raw.u);
        testCase.verifyEqual(raw.y,capture.raw.y);
        testCase.verifyTrue(connection.Closed);
        connection.assert_consumed();
        end

        function recordedRecoveryCommandsFinishBeforeClosing(testCase)
        capture = load(hardware_fixture('interactive/dc_motor_position_recovery_complete.mat'));
        [connection,path] = testCase.replay_connection(capture);
        raw = acquisition.Firmware.read_interactive_session(connection,path,capture.raw.Transport.ExpectedFirmware, ...
            capture.cfg.mcu,capture.protocol,0,capture.raw.expectedSampleCount, ...
            capture.protocol.preResponseCommandSampleCount,@(~) 0, ...
            @(run) numel(run.t)>=capture.protocol.initialCommandPrimeCount,@(~) capture.recovery, ...
            'recorded recovery completion',@(~,~) [],false);
        testCase.verifyTrue(raw.recoveryStarted && raw.isPartial);
        testCase.verifyFalse(raw.stoppedByCondition);
        testCase.verifyEqual(raw.recoveryStartSampleIndex,capture.raw.recoveryStartSampleIndex);
        testCase.verifyEqual(raw.t,capture.raw.t);
        testCase.verifyEqual(raw.u,capture.raw.u);
        testCase.verifyEqual(raw.y,capture.raw.y);
        testCase.verifyEqual(raw.requestedInput,capture.raw.requestedInput);
        testCase.verifyTrue(connection.Closed);
        connection.assert_consumed();
        end

        function partialCallbacksReceiveIdentityBeforeReturn(testCase)
        capture = testCase.Capture;
        [connection,path] = testCase.replay_connection(capture);
        observed = false;
        raw = acquisition.Firmware.read_interactive_session(connection,path,capture.raw.Transport.ExpectedFirmware, ...
            capture.cfg.mcu,capture.recorded.Protocol,0,capture.raw.expectedSampleCount, ...
            capture.recorded.Protocol.preResponseCommandSampleCount,@(~) 0,@stop,@(~) 0, ...
            'recorded early close',@(~,~) [],true);
        testCase.verifyTrue(observed);
        testCase.verifyTrue(connection.Closed);
        testCase.verifyTrue(raw.stoppedByCondition && raw.isPartial);
        testCase.verifyEqual(raw.y,capture.recorded.RawRuns.OutputRange{1}.y(1:numel(raw.t),:));
            function done=stop(run)
                done = false;
                if isempty(run.t), return; end
                observed = true;
                testCase.verifyEqual(run.FirmwareIdentity,capture.raw.FirmwareIdentity);
                done = true;
            end
        end

        function wrongSamplingContractFailsBeforeCommands(testCase)
        capture = load(hardware_fixture('interactive/dc_motor_position_contract_rejection.mat'));
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        connection = RecordedFirmwareConnection(capture.trace,capture.mcu.timeoutSeconds);
        testCase.verifyError(@() acquisition.Firmware.read_interactive_session( ...
            connection,string(fullfile(folder,'recorded_firmware.log')),capture.trace.ExpectedFirmware, ...
            capture.mcu,capture.protocol,0,capture.protocol.preResponseCommandSampleCount, ...
            capture.protocol.preResponseCommandSampleCount,@(~) 0,@(~) false,@(~) 0, ...
            'recorded contract rejection',@(~,~) [],true),char(capture.identifier));
        testCase.verifyEqual(connection.WrittenByteCount,0);
        testCase.verifyTrue(connection.Closed);
        connection.assert_consumed();
        end

        function transferChunkCannotReplaceRecordedCommandReserve(testCase)
        capture = testCase.Capture;
        [connection,path] = testCase.replay_connection(capture);
        testCase.verifyError(@() acquisition.Firmware.read_interactive_session( ...
            connection,path,capture.raw.Transport.ExpectedFirmware,capture.cfg.mcu,capture.recorded.Protocol, ...
            0,capture.raw.expectedSampleCount,capture.recorded.Protocol.commandChunkSampleCount, ...
            @(~) 0,@(~) false,@(~) 0,'recorded reserve regression',@(~,~) [],true), ...
            'SYSID:TcpInteractiveTimeout');
        testCase.verifyTrue(connection.Closed);
        end

        function observerFailurePropagatesFromTheProductionLoop(testCase)
        capture = testCase.Capture;
        [connection,path] = testCase.replay_connection(capture);
        testCase.verifyError(@() acquisition.Firmware.read_interactive_session( ...
            connection,path,capture.raw.Transport.ExpectedFirmware,capture.cfg.mcu,capture.recorded.Protocol, ...
            0,capture.raw.expectedSampleCount,capture.recorded.Protocol.preResponseCommandSampleCount, ...
            @(~) 0,@fail_observer,@(~) 0,'recorded observer failure',@(~,~) [],true), ...
            'Tests:ObserverFailure');
        testCase.verifyGreaterThan(connection.WrittenByteCount,0);
        testCase.verifyTrue(connection.Closed);
            function stop=fail_observer(run)
                stop = false;
                if isempty(run.t), return; end
                testCase.verifyEqual(run.FirmwareIdentity,capture.raw.FirmwareIdentity);
                error('Tests:ObserverFailure','Explicit observer failure during replay of actual hardware bytes.');
            end
        end

        function completeValidationRejectsRecordedDriftBeforeInteractiveCoverage(testCase)
        capture = load(hardware_fixture('interactive/dc_motor_position_repeatability_rejection.mat'));
        visibility = get(groot,'DefaultFigureVisible'); figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        runs = cell(0,1); acquired = 0;
        for name = {'OutputSanity','SystemDynamics','NoiseProfile','Repeatability'}
            runs = [runs;capture.recorded.RawRuns.(name{1})(:)]; %#ok<AGROW>
        end
        options = struct('ActuatorIndices',1,'Label',"DC motor position",'ThrowOnFailure',false);
        workflow = ChannelValidationWorkflow(DcMotorPositionPolicy.validation_policy());
        result = run_plant_validation(capture.cfg,capture.recorded.ValidatedOutputIndices,workflow, ...
            @read_recorded_run,@deny_interactive,options);
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Stage,"Repeatability");
        testCase.verifyEqual(result.Failure.Identifier,"SYSID:RepeatabilityCriticalFailure");
        testCase.verifyEqual(result.Repeatability.OutputMatrix,capture.recorded.Repeatability.OutputMatrix);
        testCase.verifyEqual(result.Repeatability.Qualification.FitPercentByExperiment, ...
            capture.recorded.Repeatability.Qualification.FitPercentByExperiment);
        testCase.verifyEqual(result.Repeatability.Qualification.RequiredFitPercent, ...
            capture.recorded.Repeatability.Qualification.RequiredFitPercent);
        testCase.verifyFalse(result.Repeatability.Qualification.Passed);
        testCase.verifyEmpty(result.RawRuns.OutputRange);
        testCase.verifyEqual(acquired,numel(runs));
            function raw = read_recorded_run(~,~,commands,~)
                acquired = acquired+1;
                testCase.assertLessThanOrEqual(acquired,numel(runs));
                raw = runs{acquired};
                testCase.assertEqual(double(commands),double(raw.u));
            end
            function raw = deny_interactive(~,~,~,~,~,~,~,~,~,~,~,~) %#ok<STOUT>
                error('Tests:UnexpectedCoverage','Failed repeatability must stop before interactive coverage.');
            end
        end

        function recordedWireExchangeRunsCompleteAdaptiveCoverage(testCase)
        capture = testCase.Capture;
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        visibility = get(groot,'DefaultFigureVisible'); figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        streams = 0;
        connection = [];
        retained = [];
        workflow = ChannelValidationWorkflow(DcMotorPositionPolicy.validation_policy());
        io = struct('Config',capture.cfg,'OutputIndices',capture.recorded.ValidatedOutputIndices, ...
            'Options',capture.options,'Stage',@(~) [],'ReadInteractive',@read_recorded_stream, ...
            'ReplaceCapture',@retain);
        result = workflow.coverage(capture.state,io);
        testCase.verifyEqual(streams,1);
        testCase.verifyEqual(result.OutputRange.Characterization,capture.fields.OutputRange.Characterization);
        testCase.verifyEqual(result.OutputRange.RawRun.t,capture.raw.t);
        testCase.verifyEqual(result.OutputRange.RawRun.y,capture.raw.y);
        testCase.verifyEqual(result.OutputRange.RawRun.u,capture.raw.u);
        testCase.verifyEqual(result.OutputRange.RawRun.FirmwareIdentity,capture.raw.FirmwareIdentity);
        testCase.verifyTrue(result.OutputRange.RawRun.stoppedByCondition);
        testCase.verifyEqual(result.OutputRange.RawRun.sentCommandCount,capture.raw.sentCommandCount);
        testCase.verifyEqual(retained.FirmwareIdentity,capture.raw.FirmwareIdentity);
        testCase.verifyTrue(connection.Closed);
        connection.assert_consumed();
            function retain(raw)
                retained = raw;
            end
            function raw = read_recorded_stream(mcu,protocol,initial,maximum,lead,provide,stop,recover,name,progress,optionName,closeOnStop)
                streams = streams+1;
                connection = RecordedFirmwareConnection(capture.raw.Transport,capture.cfg.mcu.timeoutSeconds);
                testCase.assertEqual(string(optionName),"CloseOnStop");
                testCase.assertEqual(protocol,capture.recorded.Protocol);
                raw = acquisition.Firmware.read_interactive_session(connection, ...
                    string(fullfile(folder,'recorded_firmware.log')),capture.raw.Transport.ExpectedFirmware, ...
                    mcu,protocol,initial,maximum,lead,provide,stop,recover,name,progress,closeOnStop);
            end
        end
    end
    methods (Access=private)
        function [connection,path] = replay_connection(testCase,capture)
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        connection = RecordedFirmwareConnection(capture.raw.Transport,capture.cfg.mcu.timeoutSeconds);
        path = string(fullfile(folder,'recorded_firmware.log'));
        end
    end
end
