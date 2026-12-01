classdef DcMotorPositionValidationReplayTest < matlab.unittest.TestCase
    methods (Test)
        function recordedSearchesAndFinalSweepsDetermineConservativeFloors(testCase)
        saved = load(hardware_fixture('interactive/dc_motor_position_friction_comparison.mat'));
        policy = DcMotorPositionPolicy(saved.systemDynamics).deadzone_policy();
        calls = 0;
        visibility = get(groot,'DefaultFigureVisible'); figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        result = DeadzoneDiscovery(policy,saved.cfg,saved.protocol,saved.systemDynamics,@replay).run();
        testCase.verifyEqual(calls,numel(saved.discovery.RawRuns));
        testCase.verifyEqual(result.Summary,saved.comparison.Calibration.Summary);
        starts = [result.ResultTable;result.SearchResultTable];
        for direction = [-1,1]
            rows = starts.CommandDirection==direction;
            measuredStart = max(abs(starts.UpBreakawayCommand(rows)),[],'omitnan');
            finalRows = result.ResultTable.CommandDirection==direction;
            measuredHold = max(abs(result.ResultTable.DownHoldCommand(finalRows)),[],'omitnan');
            if direction>0
                testCase.verifyEqual(result.Summary.ForwardBreakawayCommand,measuredStart);
                testCase.verifyEqual(result.Summary.ForwardHoldCommand,measuredHold);
            else
                testCase.verifyEqual(result.Summary.ReverseBreakawayCommand,measuredStart);
                testCase.verifyEqual(result.Summary.ReverseHoldCommand,measuredHold);
            end
        end
        report = policy.verify_implementation(saved.cfg,result);
        testCase.verifyTrue(report.Passed);
            function raw = replay(~,~,commands,~)
                calls = calls+1;
                raw = saved.discovery.RawRuns{calls};
                testCase.assertEqual(commands,raw.u);
            end
        end

        function recordedConditionedPwmMatchesProductionKernel(testCase)
        saved = load(hardware_fixture('interactive/dc_motor_position_friction_comparison.mat'));
        comparison = saved.comparison; cfg = comparison.Config;
        policy = DcMotorPositionPolicy(saved.systemDynamics).deadzone_policy();
        root = fileparts(which('setup_sys_id_paths'));
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        source = fullfile(root,'sys_id','plants','dc_motor_velocity','open_loop','classes','MotorFrictionReplay.cpp');
        include = fullfile(root,'firmware','plants','dc_motor_velocity','dc_motor_velocity_common','src');
        mex('-R2018a','-silent',['-I' include],'-DPOSITION_CONTROL=1', ...
            sprintf('-DMOTION_WINDOW_SAMPLES=%d',comparison.Calibration.Timing.MeasureSampleCount), ...
            source,'-outdir',folder,'-output','friction_hardware_replay');
        addpath(folder); testCase.addTeardown(@() rmpath(folder));
        testCase.addTeardown(@() eval('clear friction_hardware_replay'));
        parameters = policy.friction_parameters(cfg,comparison.Calibration);
        appliedIndex = find(string({cfg.outputs.name})=="appliedPwm");
        testCase.assertTrue(isscalar(appliedIndex));
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        exercised = false;
        for index = 1:numel(comparison.ConditionedRuns)
            raw = comparison.RawRuns{index}; conditioned = comparison.ConditionedRuns{index};
            testCase.verifyEqual(raw.u,conditioned.u);
            testCase.verifyEqual(double(raw.y(:,appliedIndex)),double(raw.u));
            measured = single(signals.RunData.primary_output(conditioned));
            effort = single(conditioned.u); nextEffort = [effort(2:end);effort(end)];
            [~,~,expected] = friction_hardware_replay(measured,measured,nextEffort, ...
                parameters,uint32(mod(conditioned.t,2^32)));
            actual = conditioned.y(:,appliedIndex);
            % Logged PWM drove the interval ending at this measurement.
            expected = sign(expected).*floor(abs(expected));
            testCase.verifyEqual(double(actual(2:end)),double(expected(1:end-1)));
            testCase.verifyTrue(all(actual(effort==0)==0));
            testCase.verifyEqual(double(sign(actual)),double(sign(effort)));
            testCase.verifyTrue(all(isfinite(actual) & actual>=limits(1) & actual<=limits(2)));
            exercised = exercised || any(actual~=effort);
        end
        testCase.verifyTrue(exercised);
        testCase.verifyFalse(comparison.RawResult.Qualification.Passed);
        testCase.verifyFalse(comparison.ConditionedResult.Qualification.Passed);
        end

        function recordedMotionRepeatsDespiteAccumulatedAngleDrift(testCase)
        saved = load(hardware_fixture('interactive/dc_motor_position_friction_comparison.mat'));
        cfg = config.ProjectConfig.build_cfg(fullfile(fileparts(which('setup_sys_id_paths')),'sys_id','plants','dc_motor_position','config.json'));
        policy = DcMotorPositionPolicy(saved.systemDynamics);
        for report = [saved.comparison.RawResult,saved.comparison.ConditionedResult]
            outputs = report.OutputMatrix;
            qualification = policy.qualify_repeatability(cfg,report);
            lag = ceil(saved.systemDynamics.Tau*cfg.mcu.sampleRateHz);
            increments = outputs(lag+1:end,:)-outputs(1:end-lag,:);
            expected = zeros(size(outputs,2),1);
            for run = 1:size(outputs,2)
                reference = mean(increments(:,setdiff(1:size(outputs,2),run)),2);
                expected(run) = 100*(1-goodnessOfFit(reference,increments(:,run),'NRMSE'));
            end
            testCase.verifyEqual(qualification.FitPercentByExperiment,expected,'AbsTol',1e-10);
            testCase.verifyEqual(qualification.IncrementLagSamples,lag);
            testCase.verifyEqual(qualification.IncrementIntervalSeconds,lag/cfg.mcu.sampleRateHz);
            testCase.verifyEqual(qualification.RequiredFitPercent,80);
            testCase.verifyTrue(qualification.Passed);
            diagnostic = policy.repeatability_diagnostics(cfg,report);
            testCase.verifyLessThan(diagnostic.WholeAngleQualification.MinimumFitPercent,80);
            testCase.verifyNotEqual(qualification.MinimumFitPercent,diagnostic.WholeAngleQualification.MinimumFitPercent);
            testCase.verifyEqual(report.OutputMatrix,outputs,'Recorded angle trajectories must remain unchanged.');
        end
        exactFit = cfg;
        exactFit.identification.modelSelection.minimumValidationFitPercent = 100;
        rejected = policy.qualify_repeatability(exactFit,saved.comparison.RawResult);
        testCase.verifyFalse(rejected.Passed,'The configured fit requirement must still reject insufficiently matching real motion.');
        testCase.verifyEqual(rejected.RequiredFitPercent,100);
        end

        function recordedDirectionalReportAccountsForNetTravelWithoutChangingAcceptance(testCase)
        saved = load(hardware_fixture('interactive/dc_motor_position_repeatability_rejection.mat'));
        recorded = saved.recorded.Repeatability;
        metrics = recorded.Metrics; qualification = recorded.Qualification;
        policy = DcMotorPositionPolicy(saved.recorded.SystemDynamics);
        report = policy.repeatability_diagnostics(saved.cfg,recorded);
        testCase.verifyEqual(recorded.Metrics,metrics);
        testCase.verifyEqual(recorded.Qualification,qualification);
        testCase.verifyEqual(height(report.RunSummary),numel(recorded.RawRuns));
        for run = 1:numel(recorded.RawRuns)
            raw = recorded.RawRuns{run};
            y = double(signals.RunData.primary_output(raw));
            t = signals.RunData.elapsed_time_seconds(raw.t);
            command = double(raw.u(2:end));
            expectedImpulse = command.'*diff(t);
            tolerance = eps(max(abs(y)))*numel(y);
            summary = report.RunSummary(run,:);
            testCase.verifyEqual(summary.NetTravelRadians,y(end)-y(1));
            testCase.verifyEqual(summary.CommandImpulseBalancePwmSeconds,expectedImpulse,'AbsTol',tolerance);
            testCase.verifyEqual(summary.ForwardTravelRadians-summary.ReverseTravelRadians+ ...
                summary.MotorOffTravelRadians,summary.NetTravelRadians,'AbsTol',tolerance);
            phases = report.ByPhase(report.ByPhase.Run==run,:);
            testCase.verifyEqual(sum(phases.NetTravelRadians),summary.NetTravelRadians,'AbsTol',tolerance);
            testCase.verifyEqual(sum(phases.IntervalCount),numel(y)-1);
            testCase.verifyEqual(sum(phases.ObservationSeconds),t(end),'AbsTol',tolerance);
            off = command==0;
            travel = diff(y);
            testCase.verifyEqual(summary.MotorOffTravelRadians,sum(travel(off)));
        end
        pairs = report.MatchedCommands;
        testCase.verifyEqual(pairs.MatchedSamples,min(pairs.ForwardAvailableSamples,pairs.ReverseAvailableSamples));
        usable = pairs.MatchedSamples>0;
        testCase.assertTrue(any(usable),'Recorded data must contain matched directional observations.');
        testCase.verifyGreaterThan(pairs.ForwardObservationSeconds(usable),0);
        testCase.verifyGreaterThan(pairs.ReverseObservationSeconds(usable),0);
        testCase.verifyEqual(pairs.ForwardRateRadPerSec(usable), ...
            pairs.ForwardTravelRadians(usable)./pairs.ForwardObservationSeconds(usable));
        testCase.verifyTrue(all(isnan(pairs.ForwardRateRadPerSec(~usable))));
        testCase.verifyTrue(all(isnan(pairs.ReverseRateRadPerSec(~usable))));
        testCase.verifyNotEmpty(report.MatchedCommandSummary);
        testCase.verifyEqual(report.ReversalRecoverySeconds,recorded.Settings.ResetDurationSeconds);
        end

        function identificationLengthReplayQualifiesMeasuredMotionBeforeFitting(testCase)
        saved = load(hardware_fixture('interactive/dc_motor_position_rejected_identification.mat'));
        policy = DcMotorPositionPolicy(saved.systemDynamics);
        cfg = saved.cfg;
        protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        analysis = RepeatabilityAnalysis(policy,cfg,protocol, ...
            DcMotorPositionPolicy.validation_timing(saved.systemDynamics),@replay);
        profile = policy.plan(cfg,protocol,saved.systemDynamics);
        plan = analysis.plan();
        testCase.verifyEqual(double(plan.InputVector),double(profile.DataSets(2).InputCommands{1}), ...
            'Validation must exercise the exact identification chirp, duration, bounds and recovery.');
        captured = []; calls = 0;
        visibility = get(groot,'DefaultFigureVisible'); figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        result = analysis.run(ResultObserver=@retain);
        testCase.verifyTrue(result.Qualification.Passed);
        testCase.verifyEqual(calls,numel(saved.identification.Validation.OutputData));
        testCase.assertNotEmpty(captured,'Qualification must retain real captures and metrics.');
        testCase.verifyTrue(captured.Qualification.Passed);
        testCase.verifyEqual(captured.Qualification.Method,"MotionIncrementRepeatability");
        testCase.verifyGreaterThanOrEqual(captured.Qualification.MinimumFitPercent, ...
            cfg.identification.modelSelection.minimumValidationFitPercent);
        testCase.verifyGreaterThan(captured.Settings.ActiveDurationSeconds,5);
        testCase.verifyNumElements(captured.Qualification.FitPercentByExperiment,calls);
            function raw = replay(~,~,commands,~)
                calls = calls+1;
                raw = saved.RawRuns.Identification{numel(saved.identification.Training.OutputData)+calls};
                testCase.assertEqual(double(commands),double(raw.u));
            end
            function retain(result)
                captured = result;
            end
        end

        function olderShortValidationCannotAuthorizeIdentification(testCase)
        path = hardware_fixture(fullfile('sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat'));
        saved = load(path,'cfg');
        testCase.verifyError(@() require_plant_validation(saved.cfg,path,"motorValidation", ...
            @(~,result) DcMotorPositionPolicy(result.SystemDynamics)), ...
            'PlantValidation:RepeatabilityQualificationRequired');
        end

        function recordedMultiRunPositionMotionHasItsOwnAcceptanceGate(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_open_loop.mat'));
        testCase.assertTrue(isfile(path),'A real position identification capture is required.');
        saved = load(path,'systemDynamics','identification');
        policy = DcMotorPositionPolicy(saved.systemDynamics);
        model = saved.systemDynamics.Model;
        data = saved.identification.Validation;
        model.InputName = data.InputName;
        model.OutputName = data.OutputName;
        cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_position','config.json'));
        report = policy.assess_candidate(model,data,cfg.identification.modelSelection.minimumValidationFitPercent);
        angle = model_fitting.ModelFitMetrics.evaluate_dataset(data,model,compareOptions('InitialCondition','z'));
        testCase.verifyTrue(angle.Available);
        testCase.verifyNotEqual(angle.MinimumFitPercent,min(report.MotionIncrementFitPercentByExperiment));
        testCase.verifyFalse(report.Passed,'The saved probe does not resolve motion across the recorded identification trajectories.');
        testCase.verifyNumElements(report.MotionIncrementFitPercentByExperiment,numel(data.ExperimentName));
        end

        function recordedProbeDrivesSharedDiscoveryAndNoisePlans(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        saved = load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat')));
        cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_position','config.json'));
        probe = DcMotorPositionPolicy.probe_plan(cfg,[]);
        dataset = probe.Candidates(1);
        testCase.assertNotEmpty(saved.motorValidation.RawRuns.SystemDynamics);
        dataset.RawRun = saved.motorValidation.RawRuns.SystemDynamics{1};
        dynamics = DcMotorPositionPolicy.fit_probe(cfg,dataset);
        policy = DcMotorPositionPolicy(dynamics);
        protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        discovery = DeadzonePlanner(policy.deadzone_policy(),cfg,dynamics).run();
        testCase.verifyGreaterThanOrEqual(discovery.Timing.SettleSampleCount/cfg.mcu.sampleRateHz, ...
            dynamics.TransientDecaySeconds);
        motion = policy.deadzone_policy().motion_output(dataset.RawRun,discovery.Timing.MeasureSampleCount);
        testCase.verifyTrue(any(motion>0) && any(motion<0));
        testCase.verifyEqual(discovery.Sweeps(1).OneStepOutput, ...
            abs(dynamics.VelocityGain)*discovery.Sweeps(1).InputIncrement);
        noise = NoiseProfileAnalysis(policy,cfg,protocol,dynamics).plan();
        testCase.verifyTrue(any(noise.InputVector==0) && any(noise.InputVector>0) && any(noise.InputVector<0));
        profile = policy.plan(cfg,protocol,dynamics);
        testCase.verifyGreaterThan(profile.ExcitationStartSample,discovery.Timing.MeasureSampleCount+1);
        testCase.verifyGreaterThanOrEqual(dynamics.TransientDecaySeconds, ...
            dynamics.RecoveryAssessment.PoweredDecaySeconds);
        testCase.verifyEqual(dynamics.TransientDecaySeconds, ...
            dynamics.RecoveryAssessment.MotorOffRecoverySeconds);
        testCase.verifyLessThanOrEqual(dynamics.RecoveryAssessment.TerminalSpanRadians, ...
            dynamics.RecoveryAssessment.EncoderQuantumRadians);
        testCase.verifyTrue(all(profile.OperatingInputBounds(:,1)>profile.ExtrapolationInputBounds(:,1)));
        testCase.verifyTrue(all(profile.OperatingInputBounds(:,2)<profile.ExtrapolationInputBounds(:,2)));
        for group = profile.DataSets'
            for run = group.InputCommands'
                testCase.verifyEqual(sum(double(run{1})),0);
                testCase.verifyEqual(numel(run{1})*profile.SampleTimeSeconds,profile.PhaseDurationSeconds);
            end
        end
        end

        function recordedProbeResolvesStartupBeforeFullRecordValidation(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat'));
        testCase.assertTrue(isfile(path),'A real position validation capture is required.');
        saved = load(path,'cfg','motorValidation');
        plan = DcMotorPositionPolicy.probe_plan(saved.cfg,[]);
        dataset = plan.Candidates(1);
        testCase.assertNotEmpty(saved.motorValidation.RawRuns.SystemDynamics, ...
            'A retained real position probe is required.');
        dataset.RawRun = saved.motorValidation.RawRuns.SystemDynamics{1};
        result = DcMotorPositionPolicy.fit_probe(saved.cfg,dataset);
        testCase.verifyGreaterThan(result.Tau,3*dataset.SampleTimeSeconds);
        testCase.verifyGreaterThanOrEqual(result.FitQuality.MinimumFitPercent, ...
            saved.cfg.identification.modelSelection.minimumValidationFitPercent);
        testCase.verifyEqual(numel(result.FittedOutput),numel(dataset.RawRun.t));
        testCase.verifyEqual(result.Output,signals.RunData.primary_output(dataset.RawRun));
        assessment = model_fitting.ModelFitMetrics.assess_integrator_structure(result.Model,1);
        testCase.verifyTrue(assessment.Passed);
        end

        function recordedPositionStagesRetainTheirPhysicalMeaning(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        path = hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_position','data','dc_motor_position_validation.mat'));
        testCase.assertTrue(isfile(path), ...
            'A real position validation capture is required. Run run_dc_motor_position_validation; velocity captures cannot substitute.');
        saved = load(path,'cfg','motorValidation');
        result = saved.motorValidation;
        testCase.assertTrue(result.Passed,result.Failure.Message);
        testCase.verifyFalse(ismember('SettlingTime',fieldnames(result.SystemDynamics)));
        testCase.verifyEqual(result.OutputRange.Mode,"UnrestrictedRotation");
        raw = result.RawRuns.OutputSanity{1};
        cfg = saved.cfg;
        cfg.outputs = cfg.outputs(result.ValidatedOutputIndices);
        sanity = DcMotorPositionPolicy.analyze_sanity(cfg,raw);
        testCase.verifyTrue(sanity.Passed);
        for index = 1:numel(result.Repeatability.RawRuns)
            recorded = result.Repeatability.AnalysisRuns{index};
            measured = signals.RunData.primary_output(recorded);
            testCase.verifyEqual(result.Repeatability.OutputMatrix(:,index),measured-measured(1));
        end
        rangeOutput = signals.RunData.primary_output(result.OutputRange.RawRun);
        testCase.verifyEqual(result.OutputRange.MeasuredExcursionRadians,[min(rangeOutput),max(rangeOutput)]);
        testCase.verifyTrue(result.NoiseProfile.SignalIsClean);
        end
    end
end
