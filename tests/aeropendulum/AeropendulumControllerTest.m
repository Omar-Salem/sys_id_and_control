classdef AeropendulumControllerTest < matlab.unittest.TestCase
    methods (Test)
        function acceptedFrictionChangesControllerPrediction(testCase)
        [p,~,~]=fixture();
        x=zeros(4+p.DelayLength,1); x(2)=.5;
        baseline=AeropendulumController.predict(x,0,p);
        p.Coulomb=.4; p.QuadraticDrag=.2;
        enriched=AeropendulumController.predict(x,0,p);
        testCase.verifyLessThan(enriched(2),baseline(2));
        end

        function unifiedStepResetsAndReportsFaults(testCase)
        [p,spec,~]=fixture();
        [off,state,flag,reason]=AeropendulumController.step([],0,0,true,p,spec,false);
        testCase.verifyEqual(off,p.ActuatorLowerUs);
        testCase.verifyEqual([flag reason],[1 0]);
        [command,next,~,reason]=AeropendulumController.step(state,.2,NaN,false,p,spec,false);
        testCase.verifyEqual(command,p.ActuatorLowerUs);
        testCase.verifyFalse(next.Valid);
        testCase.verifyEqual(reason,1);
        [command,latched,~,reason]=AeropendulumController.step(next,.2,0,false,p,spec,false);
        testCase.verifyEqual(command,p.ActuatorLowerUs);
        testCase.verifyFalse(latched.Valid);
        testCase.verifyEqual(reason,5);
        end

        function controllerSettingsFollowMeasuredDynamics(testCase)
        [~,~,settings]=fixture();
        dynamics=struct('BandwidthHz',1,'InputDelay',.04,'SettlingTime',2, ...
            'FitQuality',struct('BaselineNoiseSigma',.003));
        measured=AeropendulumControllerTuner.measured_settings(settings,dynamics);
        testCase.verifyEqual(measured.measurementNoiseRadians,.003);
        testCase.verifyEqual(measured.predictionHorizons,[27 52]);
        testCase.verifyEqual(measured.inverseBandwidthsRadPerSecond, ...
            2*pi*[.25 .5 .75 1],'AbsTol',1e-12);
        dynamics.SettlingTime=4;
        slower=AeropendulumControllerTuner.measured_settings(settings,dynamics);
        testCase.verifyGreaterThan(slower.holdSeconds,measured.holdSeconds);
        testCase.verifyGreaterThan(slower.predictionHorizons,measured.predictionHorizons);
        dynamics.FitQuality.BaselineNoiseSigma=NaN;
        testCase.verifyError(@() AeropendulumControllerTuner.measured_settings(settings,dynamics), ...
            'MATLAB:expectedFinite');
        end

        function transportDelayIsPreserved(testCase)
        [p,~,~]=fixture();
        x=zeros(4+p.DelayLength,1);
        first=AeropendulumController.predict(x,1,p);
        second=AeropendulumController.predict(first,1,p);
        third=AeropendulumController.predict(second,1,p);
        testCase.verifyEqual(first(1:4),zeros(4,1));
        testCase.verifyEqual(second(1:4),zeros(4,1));
        testCase.verifyGreaterThan(third(1),0);
        end

        function fractionalTransportDelayIsNotRoundedAway(testCase)
        [p,~,~]=fixture();
        p.DelaySeconds=.025; p.DelayWhole=1; p.DelayFraction=.25;
        first=AeropendulumController.predict(zeros(6,1),1,p);
        second=AeropendulumController.predict(first,1,p);
        testCase.verifyEqual(first(1:4),zeros(4,1));
        testCase.verifyGreaterThan(second(1),0);
        end

        function observerReferenceAndFailureLatch(testCase)
        [p,spec,~]=fixture();
        state=AeropendulumController.initial_state(p,0);
        [u,state]=AeropendulumController.inverse_step(state,.5,0,p,spec);
        testCase.verifyGreaterThanOrEqual(u,0); testCase.verifyLessThanOrEqual(u,1);
        testCase.verifyLessThanOrEqual(abs(state.ReferenceRate),p.ReferenceRate);
        testCase.verifyLessThanOrEqual(abs(state.ReferenceAcceleration),p.ReferenceAcceleration+eps);
        [u,state]=AeropendulumController.inverse_step(state,.5,NaN,p,spec);
        testCase.verifyEqual(u,0); testCase.verifyFalse(state.Valid);
        [u,state]=AeropendulumController.inverse_step(state,.5,0,p,spec);
        testCase.verifyEqual(u,0); testCase.verifyFalse(state.Valid);
        end

        function referenceBrakesWithoutAccelerationKick(testCase)
        [p,~,~]=fixture(); angle=0; rate=0;
        for index=1:400
            [angle,rate,acceleration]=AeropendulumController.reference_step(angle,rate,pi/2,p);
            testCase.verifyLessThanOrEqual(abs(rate),p.ReferenceRate+1e-12);
            testCase.verifyLessThanOrEqual(abs(acceleration),p.ReferenceAcceleration+1e-12);
            testCase.verifyLessThanOrEqual(angle,pi/2+1e-12);
        end

        testCase.verifyEqual(angle,pi/2,'AbsTol',1e-6);
        end

        function matlabObserverPreservesCovarianceUpdate(testCase)
        [p,~,~]=fixture();
        state=AeropendulumController.initial_state(p,.1);
        state.LastInput=.3;
        state.InputHistory(:)=.2;
        predicted=AeropendulumController.predict([state.Estimate;state.InputHistory],state.LastInput,p);
        x=predicted(1:4);
        a=[0 1 0 0;-p.Gravity*cos(x(1)) -p.Damping 1 1; ...
            0 0 -1/p.ActuatorTimeConstant 0;0 0 0 0];
        f=expm(a*p.SampleTimeSeconds);
        covariance=f*state.Covariance*f'+diag(p.ProcessNoise)*p.SampleTimeSeconds;
        gain=covariance(:,1)/(covariance(1,1)+p.MeasurementVariance);
        expected=x+gain*(.12-x(1));
        j=eye(4); j(:,1)=j(:,1)-gain;
        expectedCovariance=j*covariance*j'+gain*p.MeasurementVariance*gain';
        observed=AeropendulumController.observe_reference(state,.2,.12,p);
        testCase.verifyEqual(observed.Estimate,expected,'AbsTol',1e-12);
        testCase.verifyEqual(observed.Covariance,expectedCovariance,'AbsTol',1e-12);
        testCase.verifyEqual(observed.InputHistory,predicted(5:end));
        testCase.verifyGreaterThanOrEqual(min(eig(observed.Covariance)),-1e-12);
        end

        function motorOffFaultBypassesCommandSlew(testCase)
        [p,~,~]=fixture();
        [command,u]=AeropendulumController.quantize_command(0,1,p,false);
        testCase.verifyEqual(command,p.ActuatorLowerUs);
        testCase.verifyEqual(u,0);
        end

        function actuatorInverseMatchesForwardSteadyTorque(testCase)
        [p,~,~]=fixture();
        requested=p.Gravity*.8;
        u=AeropendulumController.invert_actuator(requested,p);
        effective=u*p.ActuatorSpanUs/p.CommandSpanUs-p.NormalizedDeadband;
        actual=p.Gravity*(p.OnsetRatio+p.LinearRatio*effective+p.QuadraticRatio*effective^2);
        testCase.verifyEqual(actual,requested,'AbsTol',1e-12);
        end

        function smallPositiveTorqueCrossesQuantizedDeadzone(testCase)
        [p,~,~]=fixture();
        p.NormalizedDeadband=.103;
        for requested=[eps p.Gravity*p.OnsetRatio/2]
            u=AeropendulumController.invert_actuator(requested,p);
            pulse=round(p.ActuatorLowerUs+u*p.ActuatorSpanUs);
            threshold=p.ActuatorLowerUs+p.NormalizedDeadband*p.CommandSpanUs;
            testCase.verifyGreaterThan(pulse,threshold);
            testCase.verifyEqual(pulse,floor(threshold)+1);
        end
        testCase.verifyEqual(AeropendulumController.invert_actuator(0,p),0);
        testCase.verifyEqual(AeropendulumController.invert_actuator(-1,p),0);
        end

        function identifiedLinearBlockMatchesFullSimulation(testCase)
        model=idpoly([1 -.8],[0 -.0003],1,1,1,0,.005);
        verify_model_block(testCase,model);
        end

        function identifiedArxBlockMatchesFullSimulation(testCase)
        linear=idpoly([1 -.8],[0 -.0003],1,1,1,0,.005);
        input=sin((1:100)'*.17);
        options=nlarxOptions('Display','off'); options.SearchOptions.MaxIterations=3;
        model=nlarx(iddata(sim(linear,input),input,.005),[2 3 1],idLinear,options);
        verify_model_block(testCase,model);
        end

        function physicsRegressorBlockMatchesFullSimulation(testCase)
        linear=idpoly([1 -.8],[0 -.0003],1,1,1,0,.005);
        input=100+80*sin((1:200)'*.07);
        data=iddata(sim(linear,input),input,.005);
        options=nlarxOptions('Display','off'); options.SearchOptions.MaxIterations=3;
        model=AeropendulumPhysicsNlarx.fit(data,2,5, ...
            struct('MotorOffCommandUs',0,'CommandSpanUs',200),options,4);
        verify_model_block(testCase,model);
        end

        function identifiedHammersteinWienerBlockMatchesFullSimulation(testCase)
        linear=idpoly([1 -.8],[0 -.0003],1,1,1,0,.005);
        input=sin((1:100)'*.17);
        options=nlhwOptions('Display','off'); options.SearchOptions.MaxIterations=0;
        model=nlhw(iddata(sim(linear,input),input,.005),idnlhw(linear,idUnitGain,idUnitGain),options);
        verify_model_block(testCase,model);
        end

        function nominalSimulationUsesBoundedQuantizedCommands(testCase)
        [p,spec,settings]=fixture();
        candidate=struct('Available',true,'Failure',"",'Family',"inverse-dynamics", ...
            'Specification',spec,'MoveOptions',[]);
        world=struct('Name',"test",'Plant',p,'Model',[],'InputBias',0,'LoadAcceleration',0);
        result=run_response(candidate,p,world,settings,[0;.02;0],1);
        testCase.verifyTrue(result.Completed);
        testCase.verifyEqual(result.SimulationEngine,"Simulink");
        testCase.verifyEqual(result.CommandUs,round(result.CommandUs));
        testCase.verifyGreaterThanOrEqual(result.CommandUs,p.ActuatorLowerUs);
        testCase.verifyLessThanOrEqual(result.CommandUs,p.ActuatorLowerUs+p.ActuatorSpanUs);
        end

        function protectionRunsAtSensorRateBetweenControllerUpdates(testCase)
        [p,spec,settings]=fixture();
        candidate=struct('Available',true,'Failure',"",'Family',"inverse-dynamics",'Specification',spec);
        world=struct('Name',"Fast excursion",'Plant',p, ...
            'Model',idpoly([1 1],[0 -.2],1,1,1,0,.005),'InputBias',.8,'LoadAcceleration',0);
        result=run_response(candidate,p,world,settings,0,1);
        testCase.verifyFalse(result.Completed);
        testCase.verifyEqual(result.Failure,"Filtered angle exceeded protection bounds");
        testCase.verifyEqual(result.SensorTimeSeconds(end),p.SensorSampleTimeSeconds,'AbsTol',1e-12);
        testCase.verifyLessThan(result.SensorTimeSeconds(end),p.SampleTimeSeconds);
        testCase.verifyEqual(result.CommandUs,p.ActuatorLowerUs);
        end

        function nonlinearMpcRespectsInputAndSlewBounds(testCase)
        [p,~,~]=fixture();
        spec=struct('PredictionHorizon',6,'MaximumIterations',3, ...
            'MaximumCommandChange',.04);
        spec=AeropendulumControllerTuner.prepare_mpc(p,spec);
        state=AeropendulumController.initial_state(p,0,spec.InitialOnlineData);
        [u,state,flag]=AeropendulumController.nmpc_step(state,.1,0,p,spec);
        testCase.verifyGreaterThanOrEqual(flag,0);
        testCase.verifyTrue(state.Valid);
        testCase.verifyGreaterThan(u,0);
        testCase.verifyLessThanOrEqual(u,.04+1e-6);
        testCase.verifyGreaterThan(state.MpcData.CurrentTime,0);
        testCase.verifyGreaterThan(state.MpcData.StageParameter(end-4),state.MpcData.StageParameter(1));
        for index=1:8
            previous=state.LastInput;
            [u,state,flag]=AeropendulumController.nmpc_step(state,.1,0,p,spec);
            testCase.verifyTrue(state.Valid);
            testCase.verifyGreaterThanOrEqual(flag,0);
            testCase.verifyLessThanOrEqual(abs(u-previous),.04+1e-12);
            [~,state.LastInput]=AeropendulumController.quantize_command(u,previous,p,state.Valid);
        end
        [u,state,flag]=AeropendulumController.nmpc_step(state,.1,NaN,p,spec);
        testCase.verifyEqual(u,0);
        testCase.verifyFalse(state.Valid);
        testCase.verifyLessThan(flag,0);
        end

        function mpcAdapterPreservesFractionalDelayedDynamics(testCase)
        [p,~,~]=fixture();
        p.DelayFraction=.25; p.DelaySeconds=.045; p.DelayLength=3;
        spec=struct('PredictionHorizon',6,'MaximumIterations',3,'MaximumCommandChange',.04);
        spec=AeropendulumControllerTuner.prepare_mpc(p,spec);
        x=[.4;.2;1;.01;.2;.3;.4];
        expected=AeropendulumController.predict(x,.5,p);
        actual=x+p.SampleTimeSeconds*AeropendulumController.mpc_state_rate(x,.5,spec.InitialOnlineData.StateFcnParameter);
        testCase.verifyEqual(actual,expected,'AbsTol',1e-12);
        end

        function readinessRejectsMissingCoverageAndTargetBenchmark(testCase)
        [p,~,settings]=fixture();
        folder=tempname; mkdir(folder); cleanup=onCleanup(@() rmdir(folder,'s')); %#ok<NASGU>
        cfg=struct('controller',settings,'closedLoopMCUProject',struct('path',folder));
        cfg.controller.targetBenchmarkPath=fullfile(folder,'missing.mat');
        implementation=struct('Plant',p,'Fingerprint',"test");
        robustness=struct('ControllerIsRobust',true,'EvidenceLevel',"Empirical scenarios");
        identification=struct('EquilibriumMap',struct('Holds',table([0;30],[true;true], ...
            'VariableNames',{'AngleFromHangingDegrees','Stable'})));
        result=AeropendulumDeploymentReadinessChecker.run( ...
            cfg,implementation,robustness,identification);
        testCase.verifyFalse(result.ControllerIsDeploymentReady);
        testCase.verifyFalse(result.TargetTimingVerified);
        testCase.verifyFalse(result.Checks.Passed(result.Checks.Check=="measured equilibrium coverage"));
        end

        function targetBenchmarkMustMatchImplementation(testCase)
        [p,~,settings]=fixture();
        folder=tempname; mkdir(folder); cleanup=onCleanup(@() rmdir(folder,'s')); %#ok<NASGU>
        cfg=struct('controller',settings,'closedLoopMCUProject',struct('path',folder));
        cfg.controller.targetBenchmarkPath=fullfile(folder,'benchmark.mat');
        benchmark=struct('Fingerprint',"stale",'Target',settings.target, ...
            'MaximumUpdateSeconds',.001,'PeakMemoryBytes',1024);
        save(cfg.controller.targetBenchmarkPath,'benchmark');
        implementation=struct('Plant',p,'Fingerprint',"current");
        robustness=struct('ControllerIsRobust',true,'EvidenceLevel',"Empirical scenarios");
        identification=struct('EquilibriumMap',struct('Holds',table([0;90],[true;true], ...
            'VariableNames',{'AngleFromHangingDegrees','Stable'})));
        result=AeropendulumDeploymentReadinessChecker.run(cfg,implementation,robustness,identification);
        testCase.verifyFalse(result.TargetTimingVerified);
        benchmark.Fingerprint="current"; save(cfg.controller.targetBenchmarkPath,'benchmark');
        result=AeropendulumDeploymentReadinessChecker.run(cfg,implementation,robustness,identification);
        testCase.verifyTrue(result.TargetTimingVerified);
        end

        function codeGenerationRequiresReadiness(testCase)
        testCase.verifyError(@() AeropendulumControllerCodeGenerator.run( ...
            struct,struct,struct('ControllerIsDeploymentReady',false)), ...
            'ControllerCodegen:DeploymentReadinessChecksFailed');
        end

        function fullPipelineSavesEvidenceAndBlocksUnqualifiedGeneration(testCase)
        [~,~,settings]=fixture();
        root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
        settings.developmentAnglesDegrees=[0 1 0]; settings.validationAnglesDegrees=[0 2 0];
        settings.predictionHorizons=6; settings.maximumSolverIterations=3; settings.holdSeconds=.08;
        settings.inverseBandwidthsRadPerSecond=[.8 1.2];
        settings.maximumSettledErrorDegrees=20; settings.generateVerificationCode=false;
        settings.maximumCandidateSeconds=Inf;
        settings.inverseBandwidthFactors=[.25 .5]; settings.predictionHorizonSettlingFractions=.25;
        cfg.controller=settings;
        folder=tempname; mkdir(folder); cleanup=onCleanup(@() rmdir(folder,'s')); %#ok<NASGU>
        cfg.closedLoopMCUProject.path=folder;
        model=idnlgrey('aeropendulum_equilibrium_eom',[1 1 3],[8;1;.1;2;.2;.1;0;0],zeros(3,1),0);
        model.FileArgument={struct('CommandSpanUs',200,'MotorOffCommandUs',0, ...
            'FrictionSpeedScale',.02,'NormalizedDeadband',.1,'Direction',-1)};
        delayed=model_fitting.DelayedNonlinearModel(model,8,.005);
        modelFit=struct('FamilyFinalists',struct('Name',"ODE",'Family',"equilibrium-idnlgrey",'Model',delayed));
        identification=struct('EquilibriumMap',struct('Holds',table([0;30],[true;true], ...
            'VariableNames',{'AngleFromHangingDegrees','Stable'})));
        dynamics=struct('BandwidthHz',1,'InputDelay',.04, ...
            'SettlingTime',.08,'FitQuality',struct('BaselineNoiseSigma',0));
        result=AeropendulumControllerTuner.tune(cfg,modelFit,struct,dynamics,folder);
        testCase.verifyEmpty(result.Implementation);
        testCase.verifyTrue(isfile(fullfile(folder,'controller_design.mat')));
        result=AeropendulumControllerRobustness.evaluate_candidates(result,modelFit,folder);
        testCase.verifyTrue(isfile(fullfile(folder,'controller_scenarios.csv')));
        testCase.verifyEmpty(result.FirmwareCodegen);
        result=AeropendulumDeploymentReadinessChecker.evaluate_candidates(result,cfg,identification,folder);
        testCase.verifyEmpty(result.FirmwareCodegen);
        result=AeropendulumControllerCodeGenerator.generate_selected(result,cfg,folder);
        testCase.verifyFalse(result.ControllerIsDeploymentReady);
        testCase.verifyNotEmpty(result.SelectedController);
        testCase.verifyNumElements(result.Candidates,3);
        testCase.verifyEqual(result.Candidates(3).Failure,"");
        nonfinalist=~result.TuningRanking.FamilyFinalist;
        omitted=result.TuningRanking.CandidateIndex(nonfinalist);
        testCase.verifyTrue(all(arrayfun(@(index) isempty(result.Candidates(index).Robustness),omitted)));
        testCase.verifyTrue(isfile(fullfile(folder,'controller_design.mat')));
        testCase.verifyTrue(isfile(fullfile(folder,'controller_checkpoint.mat')));
        testCase.verifyTrue(isfile(fullfile(folder,'controller_robustness_checkpoint.mat')));
        testCase.verifyTrue(isfile(fullfile(folder,'controller_tuning.csv')));
        testCase.verifyNumElements(result.FamilyFinalists,2);
        testCase.verifyTrue(isfile(fullfile(folder,'controller_scenarios.csv')));
        testCase.verifyEmpty(result.FirmwareCodegen);
        end

        function finiteCandidateBudgetCancelsAndCheckpoints(testCase)
        testCase.assumeTrue(~isempty(ver('parallel')) && license('test','Distrib_Computing_Toolbox'));
        [p,~,settings]=fixture();
        settings.holdSeconds=20; settings.maximumCandidateSeconds=.01;
        candidates=AeropendulumControllerTuner.candidates(p,settings);
        folder=tempname; mkdir(folder); cleanup=onCleanup(@() rmdir(folder,'s')); %#ok<NASGU>
        checkpoint=execution.CandidateCheckpoint(fullfile(folder,'checkpoint.mat'),struct('Test',true),1);
        outcomes=AeropendulumControllerTuner.run(candidates(1),p,settings,checkpoint);
        testCase.verifyTrue(contains(outcomes{1}.Failure,'Exceeded'));
        testCase.verifyEmpty(outcomes{1}.Robustness);
        testCase.verifyTrue(isfile(fullfile(folder,'checkpoint.mat')));
        end

        function zeroReferenceDoesNotExciteThrustOnset(testCase)
        [p,spec,~]=fixture();
        state=AeropendulumController.initial_state(p,0);
        for index=1:100
            [u,state]=AeropendulumController.inverse_step(state,0,.001*sin(index),p,spec);
            testCase.verifyEqual(u,0);
        end
        end

        function generatedControllerMatchesMatlabWithFractionalDelayAndFaults(testCase)
        [p,spec,~]=fixture();
        p.ActuatorTimeConstant=.0054; p.DelaySeconds=.245;
        p.DelayWhole=12; p.DelayFraction=.25; p.DelayLength=13;
        p.Coulomb=.2; p.QuadraticDrag=.1;
        candidate=struct('Name',"Native inverse parity",'Family',"inverse-dynamics",'Specification',spec);
        generator=AeropendulumControllerCodeGenerator;
        implementation=generator.prepare_controller_data(candidate,p);
        folder=tempname; mkdir(folder); cleanup=onCleanup(@() rmdir(folder,'s'));
        generated=generator.build_verification(implementation,folder);
        reference=[zeros(40,1);repmat(pi/4,160,1);zeros(100,1)];
        angle=.3*sin((0:299)'/100).^2;
        angle(280)=NaN;
        result=AeropendulumControllerCodeGenerator.verify( ...
            implementation,folder,reference,angle/p.Direction);
        testCase.verifyTrue(result.Passed);
        testCase.verifyEqual(result.Samples,300);
        testCase.verifyEqual(result.MaximumCommandErrorUs,0);
        testCase.verifyEqual(generated.Backend,"matlab-coder");
        runtime=fileread(fullfile(folder,'aeropendulum_runtime_config.h'));
        testCase.verifyTrue(contains(runtime,'AEROPENDULUM_GENERATED_DEPLOYMENT_QUALIFIED 0'));
        end

        function simulationReportsReferenceProtectionFailure(testCase)
        [p,spec,settings]=fixture();
        candidate=struct('Available',true,'Failure',"",'Family',"inverse-dynamics",'Specification',spec);
        world=struct('Name',"test",'Plant',p,'Model',[],'InputBias',0,'LoadAcceleration',0);
        result=run_response( ...
            candidate,p,world,settings,p.MaximumAngle+.1,1);
        testCase.verifyFalse(result.Completed);
        testCase.verifyEqual(result.Failure,"Reference outside configured angle range");
        testCase.verifyEqual(result.CommandUs,p.ActuatorLowerUs);
        end

        function scenarioReportRetainsFiniteEvidenceAndTimeoutReasons(testCase)
        run=struct('Completed',true,'WorstSettledErrorRadians',.02, ...
            'MinimumAngleRadians',0,'MaximumAngleRadians',.5,'SolverFailures',0);
        stopped=run; stopped.Completed=false; stopped.WorstSettledErrorRadians=Inf;
        stopped.Failure="Filtered angle exceeded protection bounds";
        robustness=struct('Runs',{{run;stopped}},'ScenarioNames',["Nominal";"Other model"], ...
            'ScenarioPassed',[true;false],'Failures',["";""]);
        first=struct('Candidate',struct('Name',"Inverse"),'Robustness',robustness,'Failure',"");
        timeout=struct('Candidate',struct('Name',"MPC"),'Robustness',[],'Failure',"Exceeded 600 seconds.");
        report=AeropendulumControllerRobustness.report([first timeout]);
        testCase.verifyEqual(report.WorstSettledErrorDegrees(1),rad2deg(.02));
        testCase.verifyEqual(report.Passed,[true;false;false]);
        testCase.verifyEqual(report.Failure(2),stopped.Failure);
        testCase.verifyEqual(report.Failure(3),timeout.Failure);
        end

        function candidateVectorsAcceptJsonColumnOrientation(testCase)
        [p,~,settings]=fixture();
        settings.inverseBandwidthsRadPerSecond=[.8 1.2];
        settings.predictionHorizons=[30 50];
        expected=AeropendulumControllerTuner.candidates(p,settings);
        settings.inverseBandwidthsRadPerSecond=settings.inverseBandwidthsRadPerSecond.';
        settings.predictionHorizons=settings.predictionHorizons.';
        actual=AeropendulumControllerTuner.candidates(p,settings);
        testCase.verifyEqual(actual,expected);
        testCase.verifyNumElements(actual,4);
        inverse=[actual(1:2).Specification];
        testCase.verifyEqual([inverse.Bandwidth],[.8 1.2]);
        mpc=[actual(3:4).Specification];
        testCase.verifyEqual([mpc.PredictionHorizon],[30 50]);
        end

        function inverseTuningGridCoversBandwidthAndIntegralFactor(testCase)
        [p,~,settings]=fixture();
        settings.inverseBandwidthsRadPerSecond=[.8;1.2;2;3];
        settings.inverseIntegralGainFactors=[.15;.5;1];
        candidates=AeropendulumControllerTuner.candidates(p,settings);
        testCase.verifyNumElements(candidates,12);
        specifications=[candidates.Specification];
        testCase.verifyEqual([specifications.Bandwidth],repelem([.8 1.2 2 3],3));
        testCase.verifyEqual([specifications.IntegralGain],repelem([.8 1.2 2 3].^3,3).*repmat([.15 .5 1],1,4));
        end

        function familyTuningSelectionUsesDevelopmentNotValidation(testCase)
        tuning=struct('Completed',true,'WorstSettledErrorRadians',.1,'MeanShapedTrackingErrorRadians',.05);
        first=struct('Candidate',struct('Name',"slower",'Family',"inverse-dynamics"), ...
            'Tuning',tuning,'Robustness',struct('ControllerIsRobust',true));
        second=first; second.Candidate.Name="better development";
        second.Tuning.WorstSettledErrorRadians=.02;
        second.Robustness.ControllerIsRobust=false;
        failed=first; failed.Candidate.Name="failed development"; failed.Tuning.Completed=false;
        failed.Tuning.WorstSettledErrorRadians=0;
        mpc=first; mpc.Candidate.Name="MPC"; mpc.Candidate.Family="nmpc";
        [ranking,finalists]=AeropendulumControllerTuner.select([first second failed mpc]);
        testCase.verifyEqual(sort(finalists),[2;4]);
        testCase.verifyEqual(ranking.Candidate(1),"better development");
        testCase.verifyFalse(ranking.FamilyFinalist(ranking.CandidateIndex==3));
        end

        function controllerFamiliesAreBothReported(testCase)
        [p,~,settings]=fixture();
        settings.predictionHorizons=5;
        candidates=AeropendulumControllerTuner.candidates(p,settings);
        testCase.verifyTrue(any(string({candidates.Family})=="inverse-dynamics"));
        testCase.verifyTrue(any(string({candidates.Family})=="nmpc"));
        testCase.verifyTrue(candidates(1).Available);
        end
    end
end

function [p,spec,s] = fixture()
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
s=cfg.controller;
s.holdSeconds=.2; s.measurementNoiseRadians=0; s.predictionHorizons=[];
s.inverseBandwidthsRadPerSecond=.8; s.inverseIntegralGainFactors=.15;
p=struct('Coulomb',0,'QuadraticDrag',0,'FrictionSpeedScale',.02,'Gravity',8,'Damping',1,'OnsetRatio',.1,'LinearRatio',2,'QuadraticRatio',.2, ...
    'ActuatorTimeConstant',.1,'NormalizedDeadband',.1,'CommandSpanUs',200, ...
    'Direction',-1,'ActuatorLowerUs',1000,'ActuatorSpanUs',200, ...
    'SampleTimeSeconds',.02,'SensorSampleTimeSeconds',.005, ...
    'DelaySeconds',.04,'DelayWhole',2,'DelayFraction',0,'DelayLength',2, ...
    'MaximumCommandChange',.04,'MaximumAngle',pi/2,'MaximumOvershoot',deg2rad(5),'ReferenceRate',deg2rad(25), ...
    'ReferenceAcceleration',deg2rad(60),'MeasurementVariance',.002^2, ...
    'ProcessNoise',[1e-8;1e-5;1e-3;1e-4]);
spec=struct('Bandwidth',.8,'DampingRatio',1,'IntegralGain',.15*.8^3, ...
    'MaximumIntegral',1,'LagCompensation',.5);
end

function verify_model_block(testCase,model)
[p,spec,settings]=fixture();
candidate=struct('Available',true,'Failure',"",'Family',"inverse-dynamics",'Specification',spec);
world=struct('Name',"identified model",'Plant',p,'Model',model,'InputBias',0,'LoadAcceleration',0);
result=run_response(candidate,p,world,settings,[0;.1;0],1);
commands=repelem(result.CommandUs-p.ActuatorLowerUs,4);
expected=sim(model,commands,simOptions('InitialCondition','z'));
testCase.verifyEqual(result.FilteredAngleRadians,p.Direction*expected(1:4:end),'AbsTol',1e-9);
end

function result = run_response(candidate,p,world,settings,targets,seed)
[simulation,readResponse,cleanup]=AeropendulumModelBuilder.build_model( ...
    candidate,p,world,settings,targets,seed);
result=readResponse(sim(simulation));
end
