classdef MotorValidationWorkflowTest < matlab.unittest.TestCase
    methods (Test)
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

        function recordedContinuousStaircasePassesMeasuredSettling(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        saved=load(hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation_single_supply.mat')),'cfg','fastValidation');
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
        saved=load(hardware_fixture(fullfile(root,'sys_id','plants','thrust_stand','data','thrust_stand_validation_single_supply.mat')),'cfg','fastValidation');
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
            max(saved.fastValidation.OutputSanity.PlateauEnds-saved.fastValidation.OutputSanity.PlateauStarts+1));
        end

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

        function recordedMotorStagesRequireNewMotorOffNoiseCapture(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_validation.mat')), ...
            'cfg','motorValidation');
        recorded=evidence.motorValidation;
        testCase.assertTrue(ismember('FirmwareIdentity',fieldnames(recorded)), ...
            'Fresh hardware validation with a verified firmware identity is required for acquisition replay.');
        stages={'OutputSanity','SystemDynamics','NoiseProfile','Repeatability'};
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
        current=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        testCase.assertEqual(string({cfg.outputs.name}),string({current.outputs.name}));
        for index=1:numel(current.outputs)
            cfg.outputs(index).signalType=current.outputs(index).signalType;
            cfg.outputs(index).signalRole=current.outputs(index).signalRole;
        end
        policies=struct('OutputSanity',OutputSanityAnalysis.validation_policy(@OutputSanityAnalysis.assess_deltas), ...
            'SamplingReferences',@SampleRateAudit.settling_references, ...
            'RepeatabilityTiming',@RepeatabilityAnalysis.settling_timing, ...
    'SystemDynamicsInput',@(cfg,protocol) DcMotorVelocitySystemDynamicsInputPolicy().plan(cfg,protocol), ...
            'Fitter',@(~,dataset) FopdtStepResponseFitter().run(dataset),'NoiseProfile',NoiseProfileAnalysis.validation_policy(NoiseProfilePolicy()), ...
            'RepeatabilityRequired',@(~) true, ...
            'PoweredRepeatability',@(~,~,~) [], ...
            'Repeatability',@(~,~,~) TwoToneRepeatabilityPolicy([],0,[]),'OutputRange',OutputRangeAnalysis.validation_policy(OutputRangePolicy()), ...
            'ValidateCapture',@(~,~,~) []);
        options=struct('ActuatorIndices',recorded.ActuatorIndices,'Label',"",'ThrowOnFailure',false);
        result=run_plant_validation(cfg,recorded.ValidatedOutputIndices,ChannelValidationWorkflow(policies),@replay,@replay_interactive,options);
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Stage,"NoiseProfile");
        testCase.verifyEqual(result.Failure.Identifier,"SYSID:MotorOffNoiseCaptureRequired");
        testCase.verifyEqual(calls,3);
        testCase.verifyNotEmpty(result.RawRuns.SystemDynamics);
        testCase.verifyEqual(result.OutputSanity.Checks,recorded.OutputSanity.Checks);
            function raw=replay(cfg,protocol,commands,name)
                calls=calls+1;
                testCase.assertLessThanOrEqual(calls,numel(runs));
                raw=runs{calls};
                if calls==3
                    error('SYSID:MotorOffNoiseCaptureRequired', ...
                        'The historical noise capture lacks the explicit motor-off hold; record the current noise profile.');
                end
                testCase.assertEqual(double(commands),double(raw.u));
                acquisition.RunValidator.validate_acquisition(raw,commands,protocol,cfg.mcu.sampleRateHz,name);
            end
            function raw=replay_interactive(~,~,~,~,~,~,~,~,~,~,~,~) %#ok<STOUT> Always throws; replay must never access hardware.
                error('SYSID:UnexpectedRangeAcquisition', ...
                    'Missing required motor-off noise evidence must stop validation before range acquisition.');
            end
        end
    end
end
