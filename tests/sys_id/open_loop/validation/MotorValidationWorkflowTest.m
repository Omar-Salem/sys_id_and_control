classdef MotorValidationWorkflowTest < matlab.unittest.TestCase
    properties (TestParameter)
        Plant = {'dc_motor_velocity','dc_motor_position'}
        EvidenceStage = {'validation','open_loop'}
    end

    methods (Test, TestTags = {'DCMotor'})
        function recordedFixedAcquisitionsReplayProductionTransport(testCase,Plant,EvidenceStage)
        path = hardware_fixture(fullfile('sys_id','plants',Plant,'data', ...
            string(Plant)+"_"+string(EvidenceStage)+".mat"));
        saved = load(path);
        cfg = saved.cfg;
        if string(EvidenceStage)=="validation"
            evidence = saved.motorValidation;
            protocol = evidence.Protocol;
            stages = setdiff(string(fieldnames(evidence.RawRuns)),"OutputRange",'stable');
        else
            evidence = saved;
            protocol = evidence.protocol;
            stages = ["Characterization";"Identification"];
        end
        testCase.verifyTrue(evidence.Passed,'The latest real hardware run must have passed.');
        identities = acquisition.FirmwareProtocol.expected_firmware(cfg.mcu);
        hostFingerprint = acquisition.FirmwareConnection.source_fingerprint();
        replayed = 0;
        for stage = stages.'
            runs = evidence.RawRuns.(stage);
            for index = 1:numel(runs)
                recorded = runs{index};
                assert(all(ismember({'Transport','requestedInput'},fieldnames(recorded))), ...
                    'Tests:MissingHardwareCapture', ...
                    '%s %s %s run %d requires a fresh fixed-length hardware TCP capture.', ...
                    Plant,EvidenceStage,stage,index);
                assert(ismember('HostFingerprint',fieldnames(recorded.Transport)), ...
                    'Tests:MissingHardwareCapture', ...
                    '%s %s requires a hardware TCP capture with host transport provenance.',Plant,EvidenceStage);
                testCase.assertEqual(recorded.Transport.HostFingerprint,hostFingerprint, ...
                    'Host transport changed: rerun the real hardware experiment before accepting this gate.');
                testCase.assertTrue(any(string(recorded.FirmwareIdentity.Fingerprint)== ...
                    string({identities.Fingerprint})), ...
                    'Firmware changed: rerun the real hardware experiment before accepting this gate.');
                connection = RecordedFirmwareConnection(recorded.Transport,cfg.mcu.timeoutSeconds);
                actual = acquisition.Firmware.read_fixed_session(connection, ...
                    recorded.Transport.ExpectedFirmware,cfg.mcu,protocol,recorded.requestedInput, ...
                    string(stage)+" recorded run "+index,@(~,~) []);
                testCase.verifyEqual(actual.t,recorded.t);
                testCase.verifyEqual(actual.u,recorded.u);
                testCase.verifyEqual(actual.y,recorded.y);
                testCase.verifyEqual(actual.requestedInput,recorded.requestedInput);
                testCase.verifyEqual(actual.FirmwareIdentity,recorded.FirmwareIdentity);
                testCase.verifyTrue(connection.Closed);
                connection.assert_consumed();
                acquisition.RunValidator.validate_acquisition(actual,recorded.requestedInput, ...
                    protocol,cfg.mcu.sampleRateHz,string(stage));
                replayed = replayed+1;
            end
        end
        testCase.verifyGreaterThan(replayed,0,'At least one real fixed-length wire capture is required.');
        end

        function currentFirmwareIdentityMatchesCompiledAcquisitionImages(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        for plant = ["dc_motor_position","dc_motor_velocity"]
            cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants',plant,'config.json'));
            identities = acquisition.FirmwareProtocol.expected_firmware(cfg.mcu);
            for index = 1:numel(identities)
                identity = identities(index);
                build = fullfile(identity.Project,'.pio','build',identity.Environment);
                manifest = jsondecode(fileread(fullfile(build,'firmware_identity.json')));
                motor = string(fullfile(root,'firmware','plants','dc_motor_velocity','dc_motor_velocity_common','src','Motor.cpp'));
                testCase.verifyTrue(any(startsWith(motor,string(manifest.Roots)+filesep)), ...
                    'Shared motor-driver changes must invalidate both position and velocity fingerprints.');
                binary = fullfile(build,'firmware.bin');
                testCase.assertTrue(isfile(binary),'Build the actual acquisition firmware before checking its embedded identity.');
                file = fopen(binary,'rb'); cleanup = onCleanup(@() fclose(file));
                bytes = fread(file,Inf,'*uint8'); clear cleanup
                testCase.verifyNotEmpty(strfind(char(bytes.'),identity.Fingerprint));
            end
        end
        end

        function recordedProbeIsRetainedWhenDiscoveryEvidenceIsMissing(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        source = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat'));
        testCase.assertTrue(isfile(source),'A real position validation capture is required.');
        saved = load(source,'cfg','motorValidation');
        testCase.assertTrue(saved.motorValidation.Passed,'Recorded passed position validation is required.');
        testCase.assertTrue(ismember('FirmwareIdentity',fieldnames(saved.motorValidation)), ...
            'Fresh hardware validation with a verified firmware identity is required for acquisition replay.');
        raw = saved.motorValidation.RawRuns.SystemDynamics{1};
        cfg = saved.cfg;
        protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        copyfile(source,fullfile(folder,string(cfg.mcu.plantIdentity)+"_validation.mat"));
        path = fullfile(folder,'identification.mat');
        workflow = LinearIdentificationWorkflow(DcMotorPositionPolicy.validation_policy(), ...
            @DcMotorPositionPolicy,"motorValidation");
        visibility = get(groot,'DefaultFigureVisible'); figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        calls = 0;
        testCase.verifyError(@() run_identification(cfg,protocol,workflow,path,@replay,@deny_interactive), ...
            'SYSID:RecordedDiscoveryRequired');
        retained = load(path);
        testCase.verifyEqual(calls,2);
        testCase.verifyEqual(retained.Failure.Stage,"Characterization");
        testCase.verifyEqual(retained.Status,"Failed");
        testCase.verifyFalse(retained.Passed);
        testCase.verifyFalse(retained.IdentificationPassed);
        testCase.verifyEqual(retained.Stages.Status,"Failed");
        testCase.verifyEqual(retained.RawRuns.Characterization{1},raw);
        testCase.verifyEqual(retained.probeDataset.RawRun,raw);
        testCase.verifyTrue(isfinite(retained.systemDynamics.Tau));
        testCase.verifyTrue(isdatetime(retained.validationSavedAt));
            function recorded = replay(~,~,commands,~)
                calls = calls+1;
                if calls>1
                    error('SYSID:RecordedDiscoveryRequired', ...
                        'A recorded position deadzone acquisition is required; no hardware or substitute data is permitted.');
                end
                testCase.assertEqual(double(commands),double(raw.u));
                recorded = raw;
            end
            function recorded = deny_interactive(~,~,~,~,~,~,~,~,~,~,~,~) %#ok<STOUT> Replay must never operate hardware.
                error('SYSID:UnexpectedHardware','This replay must not start interactive acquisition.');
            end
        end

        function recordedPassedValidationMatchesItsExactConfiguration(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        plants = ["dc_motor_velocity","dc_motor_position"];
        factories = {@(~,~) DcMotorVelocityIdentificationPolicy(), ...
            @(~,result) DcMotorPositionPolicy(result.SystemDynamics)};
        for index = 1:numel(plants)
            plant = plants(index);
            path = hardware_fixture(fullfile(root,'sys_id','plants',plant,'data',plant+"_validation.mat"));
            testCase.assertTrue(isfile(path),'Real motor validation evidence is required.');
            saved = load(path,'cfg','motorValidation','validationSavedAt');
            testCase.assertTrue(saved.motorValidation.Passed,'A recorded passed validation is required.');
            testCase.assertTrue(ismember('FirmwareIdentity',fieldnames(saved.motorValidation)), ...
                'Fresh hardware validation with a verified firmware identity is required.');
            evidence = require_plant_validation(saved.cfg,path,"motorValidation", ...
                factories{index});
            testCase.verifyEqual(evidence.SavedAt,saved.validationSavedAt);
            testCase.verifyEqual(evidence.Path,string(path));
        end
        end

        function changedConfigurationStopsIdentificationWithoutOverwritingEvidence(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        plant = 'dc_motor_velocity';
        source = hardware_fixture(fullfile(root,'sys_id','plants',plant,'data',[plant '_validation.mat']));
        saved = load(source,'cfg','motorValidation');
        testCase.assertTrue(saved.motorValidation.Passed,'A recorded passed validation is required.');
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        cfg = saved.cfg;
        copyfile(source,fullfile(folder,string(cfg.mcu.plantIdentity)+"_validation.mat"));
        identificationPath = fullfile(folder,'identification.mat');
        copyfile(hardware_fixture(fullfile(root,'sys_id','plants',plant,'data',[plant '_open_loop.mat'])),identificationPath);
        before = dir(identificationPath);
        original = load(identificationPath);
        cfg.mcu.sampleRateHz = 2*cfg.mcu.sampleRateHz;
        testCase.verifyError(@() run_identification(cfg,struct(),LinearIdentificationWorkflow([],[],"motorValidation"),identificationPath, ...
            @acquisition.RunAcquisition.acquire_raw_run,@acquisition.Firmware.read_interactive_hardware_run), ...
            'PlantValidation:ConfigurationChanged');
        after = dir(identificationPath);
        testCase.verifyEqual(after.bytes,before.bytes);
        testCase.verifyEqual(after.datenum,before.datenum);
        testCase.verifyEqual(load(identificationPath),original);
        end

        function missingValidationStopsBeforeCreatingIdentificationEvidence(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        path = fullfile(folder,'identification.mat');
        testCase.verifyError(@() run_identification(cfg,struct(),LinearIdentificationWorkflow([],[],"motorValidation"),path, ...
            @acquisition.RunAcquisition.acquire_raw_run,@acquisition.Firmware.read_interactive_hardware_run), ...
            'PlantValidation:EvidenceRequired');
        testCase.verifyFalse(isfile(path));
        end

    end

    methods (Test)
        function recordedContinuousStaircasePassesMeasuredSettling(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation.mat')),'cfg','fastValidation');
        raw=saved.fastValidation.RawRuns.OutputSanity{1};
        cfg=saved.cfg;current=find(string({cfg.outputs.name})=="currentMilliamps");
        cfg.outputs=cfg.outputs(current);raw.y=raw.y(:,current);
        protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        visibility=get(groot,'DefaultFigureVisible');figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        analysis=OutputRangeAnalysis(OutputRangePolicy(),cfg,protocol,saved.fastValidation.SystemDynamics, ...
            saved.fastValidation.NoiseProfile,saved.fastValidation.OutputSanity);
        result=analysis.analyze(raw);
        testCase.verifyTrue(all(result.SettlingChecks.Passed));
        testCase.verifyEqual(result.RawRun,raw);
        for index=1:numel(result.DiscoveredInputs)
            selected=result.SteadySampleBounds(index,1):result.SteadySampleBounds(index,2);
            testCase.verifyEqual(numel(selected),OutputRangeAnalysis.SettledWindowCount*result.WindowSampleCount);
            testCase.verifyEqual(double(raw.u(selected)),repmat(result.DiscoveredInputs(index),numel(selected),1));
            testCase.verifyEqual(result.DiscoveredOutputs(index),median(double(raw.y(selected))));
        end
        end

        function recordedStartupWaitsForMeasuredSettling(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation.mat')),'cfg','fastValidation');
        cfg=saved.cfg;current=find(string({cfg.outputs.name})=="currentMilliamps");
        cfg.outputs=cfg.outputs(current);
        protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        analysis=OutputRangeAnalysis(OutputRangePolicy(),cfg,protocol,saved.fastValidation.SystemDynamics, ...
            saved.fastValidation.NoiseProfile,saved.fastValidation.OutputSanity);
        plan=analysis.plan();
        raw=saved.fastValidation.RawRuns.OutputRange{1};
        [levels,starts,ends]=signals.StaircaseInput.observed(raw.u,1);
        startup=find(levels==1085,1);
        testCase.assertNotEmpty(startup,'Recorded startup hold is required.');
        last=min(ends(startup),starts(startup)+plan.MinimumHoldSampleCount-1);
        early=double(raw.y(starts(startup):last,current));
        pending=analysis.assess_hold(early);
        testCase.verifyFalse(pending.Passed);
        testCase.verifyFalse(pending.TimedOut);
        raw=saved.fastValidation.RawRuns.OutputSanity{1};
        [levels,starts,ends]=signals.StaircaseInput.observed(raw.u,1);
        startup=find(levels==1085,1);
        settled=analysis.assess_hold(double(raw.y(starts(startup):ends(startup),current)));
        testCase.verifyTrue(settled.Passed);
        testCase.verifyFalse(settled.TimedOut);
        testCase.verifyEqual(plan.MaximumHoldSampleCount, ...
            max([max(saved.fastValidation.OutputSanity.PlateauEnds-saved.fastValidation.OutputSanity.PlateauStarts+1), ...
                plan.MinimumHoldSampleCount]));
        end

    end

    methods (Test, TestTags = {'DCMotor'})
        function selectedAuxiliaryResponseKeepsItsRoleAndRejectsRawDiagnostics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat')),'motorValidation');
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        raw=saved.motorValidation.RawRuns.OutputSanity{1};
        cfg.outputs(1).signalRole=config.OutputSignalRole.Auxiliary;
        acquisition.RunValidator.validate_output_sanity(raw,'recorded auxiliary response',cfg,1);
        testCase.verifyEqual(cfg.outputs(1).signalRole,config.OutputSignalRole.Auxiliary);
        testCase.verifyError(@() acquisition.RunValidator.validate_output_sanity( ...
            raw,'recorded raw diagnostic',cfg,2),'SYSID:DiagnosticResponse');
        end

        function recordedMotorValidationReplaysCurrentCapturesThroughCoverage(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        evidence = load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity', ...
            'data','dc_motor_velocity_validation.mat')));
        recorded = evidence.motorValidation;
        testCase.assertTrue(recorded.Passed,'Completed real motor validation is required.');
        runs = cell(0,1);
        for stage = {'OutputSanity','SystemDynamics','NoiseProfile','FilterDesign','Repeatability'}
            runs = [runs;recorded.RawRuns.(stage{1})(:)]; %#ok<AGROW>
        end
        rangeRun = recorded.RawRuns.OutputRange{1};
        connection = RecordedFirmwareConnection(rangeRun.Transport,evidence.cfg.mcu.timeoutSeconds);
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        path = string(fullfile(folder,'recorded_firmware.log'));
        visibility = get(groot,'DefaultFigureVisible');
        figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        acquired = 0; streams = 0;
        options = struct('ActuatorIndices',recorded.ActuatorIndices,'Label',recorded.Label,'ThrowOnFailure',false);
        workflow = ChannelValidationWorkflow(DcMotorVelocityIdentificationPolicy.validation_policy());
        result = run_plant_validation(evidence.cfg,recorded.ValidatedOutputIndices,workflow, ...
            @read_recorded_run,@read_recorded_stream,options);
        testCase.verifyTrue(result.Passed,result.Failure.Message);
        testCase.verifyEqual(result.NoiseProfile.Checks,recorded.NoiseProfile.Checks);
        testCase.verifyEqual(result.Repeatability.Qualification,recorded.Repeatability.Qualification);
        testCase.verifyEqual(result.OutputRange.DiscoveredOutputs,recorded.OutputRange.DiscoveredOutputs);
        testCase.verifyEqual(acquired,numel(runs));
        testCase.verifyEqual(streams,1);
        connection.assert_consumed();
            function raw = read_recorded_run(~,~,commands,~)
                acquired = acquired+1;
                testCase.assertLessThanOrEqual(acquired,numel(runs));
                raw = runs{acquired};
                testCase.assertEqual(double(commands),double(raw.u));
            end
            function raw = read_recorded_stream(mcu,protocol,initial,maximum,lead,provide,stop,recover,name,progress,optionName,closeOnStop)
                streams = streams+1;
                testCase.assertEqual(string(optionName),"CloseOnStop");
                testCase.assertEqual(protocol,recorded.Protocol);
                raw = acquisition.Firmware.read_interactive_session(connection,path,rangeRun.Transport.ExpectedFirmware, ...
                    mcu,protocol,initial,maximum,lead,provide,stop,recover,name,progress,closeOnStop);
            end
        end
    end
end
