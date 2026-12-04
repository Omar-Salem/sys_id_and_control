classdef (TestTags = {'DCMotor'}) DcMotorVelocityReplayTest < matlab.unittest.TestCase
    properties (Access = private)
        Replay
    end

    methods (TestClassSetup)
        function loadSavedAcquisition(testCase)
        repositoryRoot = fileparts(fileparts(fileparts(fileparts(fileparts(mfilename('fullpath'))))));
        evidencePath = hardware_fixture(fullfile(repositoryRoot, 'sys_id', 'plants', 'dc_motor_velocity', 'data', 'dc_motor_velocity_open_loop.mat'));
        testCase.assertTrue(isfile(evidencePath), ...
            'Recorded DC motor velocity open-loop evidence is required.');
        testCase.Replay = load(evidencePath);
        end
    end

    methods (Test)
        function recordedRunsPreserveBaselineVelocityEstimator(testCase)
        for stage = ["validation","open_loop"]
            saved = load(hardware_fixture(fullfile('sys_id','plants','dc_motor_velocity','data', ...
                "dc_motor_velocity_"+stage+".mat")));
            if stage=="validation"
                identity = saved.motorValidation.FirmwareIdentity;
            else
                identity = saved.FirmwareIdentity;
            end
            testCase.verifyEqual(string(identity.Environment),"t_method", ...
                'The passing velocity baseline uses T-method firmware. Estimator changes require explicit scope and new hardware validation.');
        end
        end

        function recordedIdentificationTimestampsPreserveElapsedTimeAndPlots(testCase)
        saved = testCase.Replay;
        rawRuns = saved.RawRuns.Identification;
        raw = rawRuns{end};
        elapsed = signals.RunData.elapsed_time_seconds(raw.t);
        expectedDuration = sum(mod(diff(double(raw.t)),2^32)) / ...
            signals.RunData.MicrosecondsPerSecond;
        testCase.verifyEqual(elapsed(1),0);
        testCase.verifyGreaterThan(diff(elapsed),0);
        testCase.verifyEqual(elapsed(end),expectedDuration,'AbsTol',1e-12);
        visibility = get(groot,'DefaultFigureVisible');
        figures = findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        calls = 0;
        acquirer = IdentificationDataAcquirer(DcMotorVelocityIdentificationPolicy(), ...
            saved.cfg,saved.protocol,saved.systemDynamics,@replay);
        result = acquirer.run();
        testCase.verifyEqual(calls,numel(rawRuns));
        testCase.verifyEqual(result.DataSets(end).TimeSeconds{end},elapsed);
            function run = replay(~,~,commands,~)
                calls = calls+1;
                run = rawRuns{calls};
                testCase.assertEqual(double(commands),double(run.u));
            end
        end

        function repeatabilityUsesTwoToneAndKeepsFitRequirement(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        saved = load(fullfile(root,'sys_id','plants','dc_motor_velocity','data', ...
            'dc_motor_velocity_validation.mat'));
        cfg = saved.cfg;
        validation = saved.motorValidation;
        policy = DcMotorVelocityIdentificationPolicy();
        timing = RepeatabilityAnalysis.settling_timing(validation.SystemDynamics);
        analysis = RepeatabilityAnalysis(policy,cfg,validation.Protocol,timing,@deny_acquisition);
        plan = analysis.plan();
        activeTime = (0:1/cfg.mcu.sampleRateHz: ...
            (TwoToneRepeatabilityPolicy.ActiveDurationSeconds-1/cfg.mcu.sampleRateHz)).';
        expected = policy.active_input(cfg,activeTime,timing,cfg.mcu.sampleRateHz);
        testCase.verifyEqual(double(plan.ActiveInput),double(expected));
        testCase.verifyEqual(numel(plan.ActiveInput)/cfg.mcu.sampleRateHz, ...
            TwoToneRepeatabilityPolicy.ActiveDurationSeconds,'AbsTol',1/cfg.mcu.sampleRateHz);
        testCase.verifyEqual(double(plan.InputVector), ...
            double(validation.Repeatability.AppliedInput));
        testCase.verifyEqual(double(plan.ActiveInput), ...
            double(validation.Repeatability.AppliedInput(plan.AnalysisIndices)));
        measured = validation.Repeatability.OutputMatrix;
        outputs = measured;
        metrics = RepeatabilityAnalysis.calculate_metrics( ...
            (0:size(outputs,1)-1).'/cfg.mcu.sampleRateHz,outputs);
        qualification = policy.qualify_repeatability(cfg,struct('OutputMatrix',outputs,'Metrics',metrics));
        referenceFit = zeros(size(outputs,2),1);
        for run = 1:size(outputs,2)
            reference = mean(outputs(:,setdiff(1:size(outputs,2),run)),2);
            referenceFit(run) = 100*(1-goodnessOfFit(reference,outputs(:,run),'NRMSE'));
        end
        testCase.verifyEqual(qualification.FitPercentByExperiment,referenceFit,'AbsTol',1e-10);
        testCase.verifyEqual(qualification.RequiredFitPercent, ...
            cfg.identification.modelSelection.minimumValidationFitPercent);
        testCase.verifyEqual(qualification.Passed, ...
            all(isfinite(referenceFit)) && all(referenceFit>=qualification.RequiredFitPercent) && ...
            all(isfinite([metrics.RepeatabilityNoisePercent,metrics.WorstRunDeviationP95Percent])) && ...
            metrics.RepeatabilityNoisePercent<=RepeatabilityAnalysis.MaximumDeviationPercent && ...
            metrics.WorstRunDeviationP95Percent<=policy.maximum_deviation_percent());
            function raw = deny_acquisition(~,~,~,~)
                error('Tests:UnexpectedAcquisition', ...
                    'This test qualifies recorded measured outputs without acquiring hardware.');
            end
        end

        function recordedDeadzoneVerifiesNativeFirmwareCompensation(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        saved = load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_open_loop.mat')));
        cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        policy = DcMotorVelocityDeadzonePolicy();
        plan = DeadzonePlanner(policy,cfg,saved.systemDynamics).run();
        recorded = saved.deadzone;
        recorded.Timing = plan.Timing;
        report = policy.verify_implementation(cfg,recorded);
        testCase.verifyTrue(report.Passed);
        testCase.verifyGreaterThan(report.RecordedSampleCount,0);
        end

        function recordedClosedLoopRunUsesOneFigureForControlsAndMetrics(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        evidence=load(hardware_fixture(fullfile(root,'sys_id','plants','dc_motor_velocity','data','dc_motor_velocity_closed_loop.mat')), ...
            'cfg','closedLoopRun');
        run=evidence.closedLoopRun;
        run.Measurement=run.FilteredVelocityRadPerSec;
        run.Reference=run.ReferenceRadPerSec;
        run=rmfield(run,{'FilteredVelocityRadPerSec','ReferenceRadPerSec'});
        requirements=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        evidence.cfg.controller.performance=requirements.controller.performance;
        dynamics=testCase.Replay.systemDynamics;
        actuatorLimits=signals.ActuatorInput.configured_input_limits(evidence.cfg.actuators);
        referenceLimits=sort(dynamics.YInitial+dynamics.Gain*(actuatorLimits-dynamics.BaselineCommand));
        performance=DcMotorVelocityControllerPerformance.analyze(evidence.cfg,run, ...
            dynamics.SettlingTime,referenceLimits);
        figures=findall(groot,'Type','figure');
        visibility=get(groot,'DefaultFigureVisible');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        limits=referenceLimits;
        ui=DcMotorVelocityReferenceUi.make_live_telemetry_ui(limits,run.Reference(1));
        testCase.verifyNumElements(setdiff(findall(groot,'Type','figure'),figures),1);
        testCase.verifyEqual(ui.slider.Parent,ui.figure);
        ui.slider.Value=min(run.Reference);
        ui.slider.Callback(ui.slider,[]);
        testCase.verifyEqual(getappdata(ui.figure,'referenceVelocityRadPerSec'),min(run.Reference));
        testCase.verifyNumElements(findobj(ui.figure,'Style','pushbutton','String','Stop'),1);
        DcMotorVelocityReferenceUi.show_performance(ui,performance);
        testCase.verifySubstring(join(string(ui.summary.String),newline),"TRAJECTORY TRACKING");
        testCase.verifySubstring(join(string(ui.summary.String),newline),"Normalized RMS error");
        testCase.verifySubstring(join(string(ui.summary.String),newline), ...
            sprintf('for %.1f%% of the run',performance.InTolerancePercent));
        testCase.verifyEmpty(findobj(ui.figure,'Style','popupmenu'));
        testCase.verifySubstring(join(string(ui.summary.String),newline), ...
            sprintf('IAE   %.3g rad',performance.IAE));
        testCase.verifyGreaterThanOrEqual(performance.InTolerancePercent,0);
        testCase.verifyLessThanOrEqual(performance.InTolerancePercent,100);
        testCase.verifyGreaterThanOrEqual(performance.TrackingLagSeconds,0);
        testCase.verifyLessThanOrEqual(performance.TrackingLagSeconds,performance.LagSearchMaximumSeconds);
        testCase.verifyEqual(performance.SampleCount,numel(run.Measurement));
        testCase.verifyEqual(performance.AverageAbsoluteErrorRadPerSec, ...
            performance.IAE/performance.DurationSeconds);
        testCase.verifyEqual(performance.TrackingBandFraction,requirements.controller.performance.trackingBandFraction);
        end

        function probePoliciesReuseRecordedNonstepCommands(testCase)
        replay = testCase.Replay;
        data = replay.identification.Extrapolation;
        input = data.InputData{1};
        output = data.OutputData{1};
        time = replay.identification.DataSets(3).TimeSeconds{1};
        capture = struct('u', input, 'y', output, ...
            't', time * signals.RunData.MicrosecondsPerSecond);
        % This is the recorded hardware waveform, not a generated step.
        candidate = struct('Name', "recorded extrapolation", 'InputVector', input, ...
            'SampleTimeSeconds', replay.identification.Profile.SampleTimeSeconds);
        recordedPlan = struct('Candidates', candidate, 'CandidateCount', 1);
        root = fileparts(which('setup_sys_id_paths'));
        cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'dc_motor_velocity', 'config.json'));
        planner = SystemDynamicsPlanner(@(~,~) recordedPlan, cfg, replay.protocol);
        acquisition = SystemDynamicsAcquisition(cfg, replay.protocol, @(~,~,~,~) capture);
        acquired = acquisition.run_candidate(planner.run(), 1);
        testCase.verifyEqual(acquired.RawRun.y, output);
        testCase.verifyEqual(acquired.RawRun.u, input);
        end

        function probeAnalysisDoesNotRequireSettlingMetrics(testCase)
        replay = testCase.Replay;
        measured = replay.systemDynamics;
        fields = {'ModelName','Model','TimeSeconds','Output','FittedOutput','Residual','FitQuality'};
        summary = rmfield(measured, setdiff(fieldnames(measured), fields));
        dataset = struct('RawRun', measured.RawRun, 'SampleTimeSeconds', measured.SampleTimeSeconds);
        previousVisibility = get(groot, 'DefaultFigureVisible');
        existingFigures = findall(groot, 'Type', 'figure');
        testCase.addTeardown(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        testCase.addTeardown(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        analysis = SystemDynamicsAnalysis(replay.cfg, @(~) summary);
        result = analysis.run(dataset);
        testCase.verifyEqual(result.Output, measured.Output);
        testCase.verifyEqual(result.FittedOutput, measured.FittedOutput);
        testCase.verifyFalse(ismember('SettlingTime', fieldnames(result)));
        end

        function recordedStepUsesTheInjectedFitterContract(testCase)
        recorded = testCase.Replay.systemDynamics;
        dataset = struct('RawRun', recorded.RawRun, 'CommandDelta', recorded.CommandDelta, ...
            'BaselineCommand', recorded.BaselineCommand, 'StepCommand', recorded.StepCommand, ...
            'SampleTimeSeconds', recorded.SampleTimeSeconds, 'InputTiming', struct( ...
            'StepStartTimeSeconds', recorded.StepStartTime, ...
            'StepDurationSeconds', recorded.StepDuration, 'TotalDurationSeconds', recorded.TotalDuration));
        fitted = FopdtStepResponseFitter().run(dataset);
        testCase.verifyEqual(fitted.Output, recorded.Output);
        testCase.verifyEqual(fitted.StepStartTime, recorded.StepStartTime);
        testCase.verifyEqual(fitted.StepDuration, recorded.StepDuration);
        testCase.verifyEqual(fitted.ModelName, "FOPDT");
        end

        function richnessAcceptsPolicyOrderWithoutBalancedReduction(testCase)
        replay = testCase.Replay;
        root = fileparts(which('setup_sys_id_paths'));
        cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'dc_motor_velocity', 'config.json'));
        profile = DcMotorVelocityIdentificationPolicy().plan(cfg, replay.protocol, replay.systemDynamics);
        identification = replay.identification;
        identification.Profile.Design = profile.Design;
        policyOrder = rmfield(replay.richness, setdiff(fieldnames(replay.richness), {'CandidateOrders'}));
        result = DataRichnessAnalysis().run(identification, @(~) policyOrder);
        testCase.verifyEqual(result.CandidateOrders, replay.richness.CandidateOrders);
        testCase.verifyFalse(ismember('OrderReduction', fieldnames(result)));
        testCase.verifyEqual(height(result.CheckTable), numel(identification.DataSets));
        end

        function modelPolicyRequiresTheDeclaredIntegratorCount(testCase)
        model = testCase.Replay.modelFit.BestModel;
        speed = model_fitting.ModelFitMetrics.assess_integrator_structure(model, 0);
        position = model_fitting.ModelFitMetrics.assess_integrator_structure(model, 1);
        testCase.verifyTrue(speed.Passed);
        testCase.verifyFalse(position.Passed);
        end

        function policyTuningAndStructureChecksUseRecordedModels(testCase)
        replay = testCase.Replay;
        policy = DcMotorVelocityIdentificationPolicy();
        visibility = get(groot, 'DefaultFigureVisible');
        figures = findall(groot, 'Type', 'figure');
        testCase.addTeardown(@() set(groot, 'DefaultFigureVisible', visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot, 'Type', 'figure'), figures)));
        set(groot, 'DefaultFigureVisible', 'off');
        target = policy.controller_target(replay.systemDynamics, replay.cfg.controller.tuning);
        controller = controller_design.LinearControllerTuner().run(replay.modelFit, target);
        uncertainty = model_fitting.linear.LinearModelUncertaintyEstimator().run( ...
            replay.modelFit, replay.identification, replay.cfg.identification.uncertaintyShapingFilterOrder);
        checker = controller_design.robustness.LinearControllerRobustnessChecker();
        requirements = replay.cfg.controller.robustnessRequirements;
        accepted = checker.run(controller, requirements, uncertainty, @(model) policy.assess_model(model));
        testCase.verifyTrue(accepted.PlantStructureIsValid);
        testCase.verifyTrue(accepted.NominalMetrics.closedLoopStable);
        testCase.verifyTrue(accepted.ControllerIsRobust);
        rejected = checker.run(controller, requirements, uncertainty, ...
            @(model) model_fitting.ModelFitMetrics.assess_integrator_structure(model, 1));
        testCase.verifyFalse(rejected.PlantStructureIsValid);
        testCase.verifyFalse(rejected.ControllerIsRobust);
        end

        function selectionMatchesSavedDecision(testCase)
        replay = testCase.Replay;
        selector = model_fitting.linear.LinearModelSelector(@(model) DcMotorVelocityIdentificationPolicy().assess_model(model));
        selected = selector.select(replay.modelFit.Candidates, ...
            replay.modelFit.SelectionSettings, ...
            replay.cfg.controller.robustnessRequirements.directFeedthroughTolerance,@(~) []);
        testCase.verifyEqual(selected.BestCandidate.name, replay.modelFit.BestCandidate.name);
        testCase.verifyEqual([selected.FamilyFinalists.name], [replay.modelFit.FamilyFinalists.name]);
        end

        function rejectedRecordedCandidatesAreRetainedBeforeFailure(testCase)
        replay = testCase.Replay;
        retained = [];
        selector = model_fitting.linear.LinearModelSelector( ...
            @(model) model_fitting.ModelFitMetrics.assess_integrator_structure(model,1));
        testCase.verifyError(@() selector.select(replay.modelFit.Candidates, ...
            replay.modelFit.SelectionSettings, ...
            replay.cfg.controller.robustnessRequirements.directFeedthroughTolerance,@retain), ...
            'SYSID:NoLinearCandidatesPassedScreening');
        testCase.verifyEqual(numel(retained),numel(replay.modelFit.Candidates));
        testCase.verifyTrue(all([retained.screenStatus] == "REJECT"));
        testCase.verifyTrue(all(strlength([retained.rejectionReasons]) > 0));
        testCase.verifyEqual([retained.ValidationMinimumFitPercent], ...
            [replay.modelFit.Candidates.ValidationMinimumFitPercent]);
            function retain(candidates)
                retained = candidates;
            end
        end

        function measuredDelaySearchPreservesSavedValidationFit(testCase)
        replay = testCase.Replay;
        previousVisibility = get(groot, 'DefaultFigureVisible');
        restoreVisibility = onCleanup(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        existingFigures = findall(groot, 'Type', 'figure');
        cleanupFigures = onCleanup(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        workflow = LinearIdentificationWorkflow(DcMotorVelocityIdentificationPolicy.validation_policy(), ...
            @(~) DcMotorVelocityIdentificationPolicy(),"motorValidation");
        root = fileparts(which('setup_sys_id_paths'));
        cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'dc_motor_velocity', 'config.json'));
        profile = DcMotorVelocityIdentificationPolicy().plan(cfg, replay.protocol, replay.systemDynamics);
        replay.identification.Profile.Design = profile.Design;
        replay.cfg = cfg;
        io = struct('Save',@(~) []);
        evaluate = @() workflow.fit(replay,io); %#ok<NASGU> Used by evalc.
        captured = evalc('fields = evaluate(); result = fields.modelFit;');
        baseline = replay.modelFit.BestCandidate.ValidationFitPercentByExperiment;
        tolerance = sqrt(eps) * max(1, max(abs(baseline)));
        testCase.verifyGreaterThanOrEqual(result.BestCandidate.ValidationFitPercentByExperiment, baseline - tolerance);
        testCase.verifyTrue(ismember(replay.modelFit.BestCandidate.effectiveInputDelaySamples, result.InputDelayCandidates));
        testCase.verifySubstring(captured, 'Selected model');
        end

        function simulationMatchesSavedValidationScores(testCase)
        replay = testCase.Replay;
        actual = model_fitting.ModelFitMetrics.evaluate_dataset( ...
            replay.identification.Validation, replay.modelFit.BestModel, ...
            compareOptions('InitialCondition', 'z'));
        testCase.verifyTrue(actual.Available);
        testCase.verifyEqual(actual.MeanFitPercent, ...
            replay.modelFit.BestCandidate.ValidationMeanFitPercent, 'AbsTol', 1e-8);
        end
    end
end
